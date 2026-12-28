"""An HTTP(S) transport from the public sandbox to external web hosts."""
from http.server import BaseHTTPRequestHandler
from ipaddress import ip_address
from selectors import DefaultSelector, EVENT_READ
import socket
import socketserver
from urllib.parse import urlsplit


def relay(left, right):
    with DefaultSelector() as selector:
        selector.register(left, EVENT_READ, right)
        selector.register(right, EVENT_READ, left)
        while events := selector.select(75):
            for event, _ in events:
                chunk = event.fileobj.recv(65536)
                if not chunk:
                    return
                event.data.sendall(chunk)


def connect_public(host, port):
    if port not in (80, 443) or not host:
        raise ValueError("public HTTP or HTTPS required")
    errors = []
    for family, kind, proto, _, address in socket.getaddrinfo(host, port, type=socket.SOCK_STREAM):
        if not ip_address(address[0]).is_global:
            continue
        try:
            sock = socket.socket(family, kind, proto)
            sock.settimeout(12)
            sock.connect(address)
            sock.settimeout(75)
            return sock
        except OSError as err:
            errors.append(err)
            sock.close()
    raise OSError(str(errors[-1]) if errors else "external public address unavailable")


class WebHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def address_string(self):
        return "workbench"

    def do_CONNECT(self):
        try:
            target = urlsplit(f"//{self.path}")
            upstream = connect_public(target.hostname, target.port)
        except (OSError, ValueError):
            self.send_error(502, "Public HTTPS host unavailable")
            return
        with upstream:
            self.send_response_only(200, "Connection established")
            self.end_headers()
            relay(self.connection, upstream)
        self.close_connection = True

    def plain_http(self):
        try:
            url = urlsplit(self.path)
            if url.scheme != "http" or url.username or url.password:
                raise ValueError("Expected a public HTTP URL")
            upstream = connect_public(url.hostname, url.port or 80)
        except (OSError, ValueError):
            self.send_error(502, "Public HTTP host unavailable")
            return
        route = url.path or "/"
        if url.query:
            route += "?" + url.query
        headers = [f"{self.command} {route} HTTP/1.1", f"Host: {url.netloc}", "Connection: close"]
        headers.extend(f"{key}: {value}" for key, value in self.headers.items()
                       if key.lower() not in {"host", "connection", "proxy-connection", "proxy-authorization"})
        with upstream:
            upstream.sendall(("\r\n".join(headers) + "\r\n\r\n").encode("latin1"))
            relay(self.connection, upstream)
        self.close_connection = True

    do_GET = plain_http
    do_HEAD = plain_http


class ExternalWeb(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True


class LocalHandler(socketserver.BaseRequestHandler):
    def handle(self):
        with socket.socket(socket.AF_UNIX) as upstream:
            upstream.connect("/run/net/web.sock")
            relay(self.request, upstream)


def run_local(port):
    with socketserver.ThreadingTCPServer(("127.0.0.1", port), LocalHandler) as server:
        server.serve_forever()
