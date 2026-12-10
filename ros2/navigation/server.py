"""Loopback HTTP server shared by the map editor and driving controls."""

import binascii
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path


WEB = Path(__file__).with_name("web")


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, content, mime="application/json"):
        self.send_response(status)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(content)

    def json_reply(self, status, obj):
        self.reply(status, json.dumps(obj, ensure_ascii=False).encode())

    def local_host(self):
        return self.headers.get("Host") in self.server.local_hosts

    def do_GET(self):
        if not self.local_host():
            return self.json_reply(403, {"error": "ローカル接続を使ってください"})
        app = self.server.app
        if self.path == "/api/map":
            with app.lock:
                return self.json_reply(200, app.store.snapshot())
        if self.path == "/api/status" and self.server.status is not None:
            return self.json_reply(200, self.server.status(self.headers.get("X-Navigation-Operator") == "1"))
        if self.path == "/api/scan" and self.server.scan is not None:
            return self.json_reply(200, self.server.scan())
        if self.path in self.server.files:
            name, mime = self.server.files[self.path]
            return self.reply(200, (WEB / name).read_bytes(), mime)
        return self.json_reply(404, {"error": "ページが見つかりません"})

    def do_POST(self):
        host = self.headers.get("Host")
        if not self.local_host() or self.headers.get("Origin") != f"http://{host}":
            return self.json_reply(403, {"error": "この操作は起動した画面から行ってください"})
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if self.headers.get_content_type() != "application/json" or not 0 < size < 3_000_000:
                raise ValueError("リクエストの形式または大きさが不正です")
            payload = self.rfile.read(size)
            if self.path not in self.server.actions:
                return self.json_reply(404, {"error": "操作が見つかりません"})
            data = json.loads(payload)
            if not isinstance(data, dict):
                raise ValueError("リクエストの形式が不正です")
            self.server.app.change(self.path, data)
            return self.json_reply(200, {"ok": True})
        except (ValueError, KeyError, TypeError, binascii.Error) as error:
            return self.json_reply(409, {"error": str(error)})
        except OSError as error:
            return self.json_reply(500, {"error": f"ファイル操作に失敗しました ({error.strerror})"})

    def log_message(self, *_):
        pass


def make_server(app, port, page, status=None, scan=None):
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    actual_port = server.server_port
    server.local_hosts = {f"127.0.0.1:{actual_port}", f"localhost:{actual_port}"}
    server.app = app
    server.actions = app.actions
    server.status = status
    server.scan = scan
    server.files = {"/": (f"{page}.html", "text/html"),
                    f"/{page}.js": (f"{page}.js", "text/javascript"),
                    "/map.js": ("map.js", "text/javascript"),
                    "/styles.css": ("styles.css", "text/css")}
    return server


if __name__ == "__main__":
    raise SystemExit("地図編集は edit_map.py、地点指定走行は drive.py を起動してください。")
