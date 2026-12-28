#!/usr/bin/env python3
"""Byte-preserving loopback transport for the study's approved RD pipe."""
import argparse
import base64
from collections import defaultdict, deque
import json
import os
from pathlib import Path
import selectors
import socket
import time
import uuid

BLOCK = 3072


class Spool:
    def __init__(self, root, *, port, endpoint):
        self.root = root
        self.root.mkdir(mode=0o700)
        self.inbox = root / "in"
        self.inbox.mkdir(mode=0o700)
        self.out = (root / "out.jsonl").open("x", buffering=1)
        self.endpoint = endpoint
        self.selector = selectors.DefaultSelector()
        self.clients = {}
        self.waiting = defaultdict(deque)
        self.bundles = set()
        self.next_offset = 1
        self.out_offset = 0
        self.listener = None
        if port:
            self.listener = socket.socket()
            self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.listener.bind(("127.0.0.1", port))
            self.listener.listen(12)
            self.listener.setblocking(False)
            self.selector.register(self.listener, selectors.EVENT_READ, None)

    def emit(self, connection, kind, chunk=b""):
        self.out_offset += 1
        self.out.write(json.dumps({"offset": self.out_offset, "id": connection, "kind": kind,
                                   "data": base64.b64encode(chunk).decode("ascii")}) + "\n")

    def register(self, key, sock):
        self.clients[key] = sock
        sock.setblocking(False)
        self.selector.register(sock, selectors.EVENT_READ, key)

    def open_upstream(self, key):
        endpoint = self.endpoint
        directory = os.open(endpoint.parent, os.O_PATH | os.O_DIRECTORY)
        sock = socket.socket(socket.AF_UNIX)
        sock.settimeout(8)
        try:
            sock.connect(f"/proc/self/fd/{directory}/{endpoint.name}")
            self.register(key, sock)
        except OSError:
            sock.close()
            self.emit(key, "eof")
        finally:
            os.close(directory)

    def close(self, key, *, notify=False):
        sock = self.clients.pop(key, None)
        self.waiting.pop(key, None)
        if sock is not None:
            self.selector.unregister(sock)
            sock.close()
        if notify:
            self.emit(key, "eof")

    def apply(self, record):
        key = record["id"]
        kind = record["kind"]
        if kind == "open" and key not in self.clients and self.endpoint:
            self.open_upstream(key)
        elif kind == "data" and key in self.clients:
            self.waiting[key].append(memoryview(base64.b64decode(record["data"], validate=True)))
            self.selector.modify(self.clients[key], selectors.EVENT_READ | selectors.EVENT_WRITE, key)
        elif kind == "eof" and key in self.clients:
            self.waiting[key].append(None)
            self.selector.modify(self.clients[key], selectors.EVENT_READ | selectors.EVENT_WRITE, key)

    def load_incoming(self):
        for path in sorted(self.inbox.glob("*.json")):
            if path.name in self.bundles:
                continue
            first = int(path.stem.split("-", 1)[0])
            if first > self.next_offset:
                break
            for entry in json.loads(path.read_text()):
                if entry["offset"] < self.next_offset:
                    continue
                if entry["offset"] != self.next_offset:
                    raise RuntimeError("gap in the paired RD byte stream")
                self.apply(entry)
                self.next_offset += 1
            self.bundles.add(path.name)
            (self.root / "cursor.tmp").write_text(str(self.next_offset) + "\n")
            (self.root / "cursor.tmp").replace(self.root / "cursor")

    def drain(self, key):
        data = self.waiting[key]
        sock = self.clients[key]
        while data:
            item = data[0]
            if item is None:
                self.close(key)
                return
            sent = sock.send(item)
            if sent < len(item):
                data[0] = item[sent:]
                return
            data.popleft()
        self.selector.modify(sock, selectors.EVENT_READ, key)

    def serve(self):
        while not (self.root / "stop").exists():
            self.load_incoming()
            for event, mask in self.selector.select(.1):
                key = event.data
                try:
                    if key is None:
                        connection, _ = self.listener.accept()
                        key = uuid.uuid4().hex
                        self.register(key, connection)
                        self.emit(key, "open")
                        continue
                    if mask & selectors.EVENT_READ:
                        chunk = event.fileobj.recv(BLOCK)
                        if chunk:
                            self.emit(key, "data", chunk)
                        else:
                            self.close(key, notify=True)
                            continue
                    if mask & selectors.EVENT_WRITE:
                        self.drain(key)
                except BlockingIOError:
                    continue
                except OSError:
                    if key is not None:
                        self.close(key, notify=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("spool", type=Path)
    side = parser.add_mutually_exclusive_group(required=True)
    side.add_argument("--lihe-port", type=int)
    side.add_argument("--sysu-socket", type=Path)
    args = parser.parse_args()
    server = Spool(args.spool, port=args.lihe_port, endpoint=args.sysu_socket)
    server.serve()


if __name__ == "__main__":
    main()
