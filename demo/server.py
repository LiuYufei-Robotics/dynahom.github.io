"""Serve the homepage and proxy the local Isaac Lab demo through one origin."""
from __future__ import annotations

import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, backend, **kwargs):
        self.backend = backend.rstrip("/")
        super().__init__(*args, **kwargs)

    def proxy(self):
        path = self.path.split("?", 1)[0]
        if path not in ("/api/state", "/api/frame", "/api/command"):
            self.send_error(404)
            return
        if self.command == "POST":
            origin = self.headers.get("Origin")
            if origin and origin != f"http://{self.headers.get('Host')}":
                self.send_error(403, "Use controls on the local demo page")
                return
        try:
            size = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            self.send_error(400)
            return
        if not 0 <= size <= 1024:
            self.send_error(413)
            return
        data = self.rfile.read(size) if self.command == "POST" else None
        request = Request(self.backend + path, data=data, method=self.command,
                          headers={"Content-Type": "application/json"})
        try:
            with urlopen(request, timeout=3) as response:
                self.reply(response.status, response.read(), response.headers.get_content_type())
        except HTTPError as exc:
            self.reply(exc.code, exc.read(), "application/json")
        except (URLError, TimeoutError, OSError):
            self.reply(503, b'{"error":"Simulator is starting or unavailable"}', "application/json")

    def reply(self, code, body, content_type):
        try:
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            # A reload or closed tab can cancel an in-flight frame.
            return

    def do_GET(self):
        if self.path.startswith("/api/"):
            self.proxy()
        else:
            super().do_GET()

    def do_POST(self):
        if self.path == "/api/command":
            self.proxy()
        else:
            self.send_error(404)

    def log_message(self, fmt, *args):
        if not self.path.startswith("/api/"):
            super().log_message(fmt, *args)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--backend", default="http://127.0.0.1:8766")
    args = parser.parse_args()
    handler = partial(Handler, directory=str(Path(__file__).resolve().parents[1]), backend=args.backend)
    with ThreadingHTTPServer((args.host, args.port), handler) as server:
        print(f"DynaHOM: http://{args.host}:{args.port}/#interactive", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
