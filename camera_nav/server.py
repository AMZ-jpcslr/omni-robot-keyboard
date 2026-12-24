"""操作画面。このPCのブラウザーからだけ使える。"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json

import cv2

from . import markers
from .sources import STATIC

BRUSH = {"block": True, "free": False, "auto": None}


def make_server(app, port):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *args):
            pass

        def _reply(self, code, body, kind="application/json"):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _local(self):
            """ほかのサイトのページから操作されないよう、宛先と送信元を確かめる。"""
            host = self.headers.get("Host", "")
            allowed = {f"{name}:{self.server.server_address[1]}" for name in ("127.0.0.1", "localhost")}
            origin = self.headers.get("Origin")
            return host in allowed and (origin is None or origin == f"http://{host}")

        def do_GET(self):
            if not self._local():
                return self._reply(403, {"error": "このPCからだけ使えます"})
            path = self.path.split("?")[0]
            if path == "/":
                self._reply(200, (STATIC / "index.html").read_bytes(), "text/html; charset=utf-8")
            elif path == "/state":
                try:
                    self._reply(200, app.snapshot())
                except (TypeError, ValueError) as error:
                    self._reply(500, {"error": f"{type(error).__name__}: {error}"})
            elif path == "/frame.jpg":
                picture = app.picture()
                self._reply(200, picture, "image/jpeg") if picture else self._reply(404, {"error": "映像がありません"})
            elif path == "/qr.png" and hasattr(app.source, "qr"):
                self._reply(200, cv2.imencode(".png", app.source.qr())[1].tobytes(), "image/png")
            elif path == "/markers":
                self._reply(200, markers.page(app.settings.marker_size).encode(), "text/html; charset=utf-8")
            else:
                self._reply(404, {"error": "ありません"})

        def do_POST(self):
            length = self.headers.get("Content-Length", "")
            if not length.isdigit() or int(length) > 1_000_000:
                self.close_connection = True
                return self._reply(413, {"error": "内容が大きすぎます"})
            data = self.rfile.read(int(length))
            if not self._local() or self.headers.get("Content-Type") != "application/json":
                return self._reply(403, {"error": "このPCからだけ使えます"})
            try:
                body = json.loads(data)
                self._reply(200, self._act(self.path, body) or {})
            except (ValueError, KeyError, TypeError) as error:
                message = str(error) if type(error) is not KeyError else f"項目がありません: {error}"
                self._reply(400, {"error": message})
            except Exception as error:
                self._reply(500, {"error": f"{type(error).__name__}: {error}"})

        def _act(self, path, body):
            if path == "/api/calibrate":
                result = app.calibrate(body["points"], body["width"], body["depth"])
                app.settings.save()
                return result
            if path == "/api/scan":
                return app.scan()
            if path == "/api/paint":
                return app.paint(body["strokes"], BRUSH[body["mode"]])
            if path == "/api/settings":
                app.configure(body)
                return app.settings.save()
            if path == "/api/target":
                if body["id"] is not None and type(body["id"]) is not int:
                    raise ValueError("人の番号が正しくありません")
                return app.choose(body["id"])
            if path == "/api/start":
                return app.start(body.get("control"))
            if path == "/api/heartbeat":
                return app.keep_alive(body.get("control"))
            if path == "/api/jog":
                return app.jog(body["direction"], body["control"])
            if path == "/api/stop":
                return app.stop()
            raise ValueError("その操作はありません")

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    return server
