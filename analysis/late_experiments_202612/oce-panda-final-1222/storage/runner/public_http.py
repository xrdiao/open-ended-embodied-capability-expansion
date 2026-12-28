"""Public HTTP transport for an otherwise private online device namespace."""
import ipaddress
from pathlib import Path
import select
import socket
import socketserver
import sys
from urllib.parse import urlsplit

HEADER_LIMIT = 65536
IDLE_SECONDS = 60

def pump(left, right):
    active = {left: right, right: left}
    for sock in active:
        sock.settimeout(IDLE_SECONDS)
    while active:
        ready, _, _ = select.select(list(active), [], [], IDLE_SECONDS)
        if not ready:
            break
        for source in ready:
            target = active[source]
            data = source.recv(65536)
            if data:
                target.sendall(data)
            else:
                del active[source]
                target.shutdown(socket.SHUT_WR)

def public_socket(host, port):
    addresses = socket.getaddrinfo(host, port, type=socket.SOCK_STREAM)
    allowed = [item for item in addresses if ipaddress.ip_address(item[4][0]).is_global]
    if not allowed:
        raise ValueError("destination is outside public Internet")
    for family, kind, protocol, _, address in allowed:
        remote = socket.socket(family, kind, protocol)
        remote.settimeout(8)
        try:
            remote.connect(address)
            return remote
        except OSError:
            remote.close()
    raise OSError("public destination unavailable")

class PublicHTTP(socketserver.BaseRequestHandler):
    def handle(self):
        stream = self.request
        stream.settimeout(15)
        header = b""
        try:
            while b"\r\n\r\n" not in header:
                chunk = stream.recv(8192)
                if not chunk:
                    return
                header += chunk
                if len(header) > HEADER_LIMIT:
                    raise ValueError("request header too large")
            header, _, body = header.partition(b"\r\n\r\n")
            request, _, rest = header.partition(b"\r\n")
            method, address, version = request.decode("ascii").split(" ")
            tunnel = method == "CONNECT"
            target = urlsplit("//" + address if tunnel else address)
            if target.username or target.password or not target.hostname:
                raise ValueError("invalid public destination")
            if tunnel:
                if target.path or target.query:
                    raise ValueError("invalid CONNECT authority")
            elif target.scheme != "http":
                raise ValueError("use an absolute HTTP URL")
            port = target.port or (443 if tunnel else 80)
            with public_socket(target.hostname, port) as remote:
                print(f"{method} {target.hostname} {port}", flush=True)
                if tunnel:
                    stream.sendall(b"HTTP/1.1 200 Connection Established\r\n\r\n")
                else:
                    uri = (target.path or "/") + ("?" + target.query if target.query else "")
                    filtered = [line for line in rest.split(b"\r\n") if line and
                        line.split(b":", 1)[0].lower() not in (b"proxy-connection", b"proxy-authorization", b"connection")]
                    remote.sendall(f"{method} {uri} {version}\r\n".encode("ascii") +
                                   b"\r\n".join(filtered + [b"Connection: close", b"", b""]))
                remote.sendall(body)
                pump(stream, remote)
        except (OSError, ValueError) as error:
            print(f"proxy_error {type(error).__name__}: {error}", flush=True)
            try:
                stream.sendall(b"HTTP/1.1 502 Bad Gateway\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
            except OSError:
                pass

class Bridge(socketserver.BaseRequestHandler):
    def handle(self):
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as peer:
                peer.connect(self.server.path)
                pump(self.request, peer)
        except OSError:
            pass

class UnixServer(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    daemon_threads = True

if __name__ == "__main__":
    mode, path = sys.argv[1:]
    if mode == "public":
        with UnixServer(path, PublicHTTP) as server:
            Path(path).chmod(0o600)
            server.serve_forever()
    elif mode == "bridge":
        with socketserver.ThreadingTCPServer(("127.0.0.1", 18756), Bridge) as server:
            server.daemon_threads = True
            server.path = path
            print("PUBLIC_PROXY_READY", flush=True)
            server.serve_forever()
