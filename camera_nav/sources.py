"""映像の入口。スマホのブラウザーから届く画像、またはIPカメラ・動画・USBカメラ。"""

import datetime
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
from pathlib import Path
import secrets
import socket
import ssl
import threading
import time

import cv2
import numpy as np

from .settings import LOCAL

STATIC = Path(__file__).parent / "static"
MAX_FRAME = 4 * 1024 * 1024


class Source:
    """最新の1枚だけを持つ。処理が遅れても古い映像をためない。"""

    def __init__(self):
        self._lock = threading.Condition()
        self._frame, self._time, self._seq = None, 0.0, 0

    def put(self, frame, when=None):
        with self._lock:
            self._frame, self._time = frame, time.monotonic() if when is None else when
            self._seq += 1
            self._lock.notify_all()

    def next(self, after, timeout=0.5):
        """after より新しい (番号, 時刻, 画像)。来なければ None。"""
        with self._lock:
            if not self._lock.wait_for(lambda: self._seq > after, timeout):
                return None
            return self._seq, self._time, self._frame

    def info(self):
        return {}

    def close(self):
        pass


class CaptureSource(Source):
    """OpenCV で開ける映像。番号ならUSBカメラ、URLならIPカメラ。"""

    def __init__(self, address):
        super().__init__()
        self.address = int(address) if str(address).isdigit() else address
        self.is_file = isinstance(self.address, str) and Path(self.address).is_file()
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            capture = cv2.VideoCapture(self.address)
            pause = 1 / (capture.get(cv2.CAP_PROP_FPS) or 30) if self.is_file else 0
            while self.running:
                ok, frame = capture.read()
                if not ok:
                    break
                self.put(frame)
                if pause:
                    time.sleep(pause)
            capture.release()
            time.sleep(0.5)

    def info(self):
        return {"kind": "capture"}

    def close(self):
        self.running = False
        self.thread.join(2)


def local_address():
    """スマホから見えるこのPCのアドレス。UDPの接続先設定だけで、通信は発生しない。"""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return s.getsockname()[0]
        except OSError:
            return socket.gethostbyname(socket.gethostname())


def certificate(address):
    """ブラウザーのカメラには HTTPS が必要なため、このPC専用の証明書を作る。"""
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

    LOCAL.mkdir(exist_ok=True)
    path = LOCAL / f"phone-{address.replace(':', '_')}.pem"
    now = datetime.datetime.now(datetime.timezone.utc)
    if path.exists():
        old = x509.load_pem_x509_certificate(path.read_bytes())
        if old.not_valid_after_utc > now + datetime.timedelta(days=1):
            return path
    key = ec.generate_private_key(ec.SECP256R1())
    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "camera-nav")])
    cert = (x509.CertificateBuilder().subject_name(name).issuer_name(name)
            .public_key(key.public_key()).serial_number(x509.random_serial_number())
            .not_valid_before(now - datetime.timedelta(days=1))
            .not_valid_after(now + datetime.timedelta(days=90))
            .add_extension(x509.SubjectAlternativeName([x509.IPAddress(ipaddress.ip_address(address))]), False)
            .add_extension(x509.BasicConstraints(ca=False, path_length=None), True)
            .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), False)
            .sign(key, hashes.SHA256()))
    path.write_bytes(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                       serialization.NoEncryption())
                     + cert.public_bytes(serialization.Encoding.PEM))
    return path


class PhoneSource(Source):
    """同じWi-Fiのスマホが、ブラウザーで撮った画像を送ってくる。

    URLには起動ごとに変わる合言葉を含め、知らない端末からの画像を受け取らない。
    """

    def __init__(self, port=8443, address=None):
        super().__init__()
        self.address = address or local_address()
        self.token = secrets.token_urlsafe(12)
        source = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"
            timeout = 10

            def log_message(self, *args):
                pass

            def _reply(self, code, body=b"", kind="text/plain; charset=utf-8"):
                self.send_response(code)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("Referrer-Policy", "no-referrer")
                if code >= 400:
                    self.send_header("Connection", "close")
                    self.close_connection = True
                self.end_headers()
                self.wfile.write(body)

            def _path(self):
                parts = self.path.split("?")[0].split("/")
                if len(parts) == 3 and hmac.compare_digest(parts[1].encode(), source.token.encode()):
                    return parts[2]
                return None

            def do_GET(self):
                if self._path() == "":
                    self._reply(200, (STATIC / "phone.html").read_bytes(), "text/html; charset=utf-8")
                else:
                    self._reply(404)

            def do_POST(self):
                received = time.monotonic()
                if self._path() != "frame":
                    return self._reply(404)
                try:
                    length = int(self.headers.get("Content-Length", ""))
                except ValueError:
                    return self._reply(411)
                if not 0 < length <= MAX_FRAME:
                    return self._reply(413)
                data = self.rfile.read(length)
                frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR) if len(data) == length else None
                if frame is None or max(frame.shape) > 4096:
                    return self._reply(400)
                source.put(frame, received)
                self._reply(204)

        class Server(ThreadingHTTPServer):
            daemon_threads = True
            allow_reuse_address = False

            def handle_error(self, request, client_address):
                pass  # 画面を閉じた、証明書の確認待ちなどの切断

        self.server = Server((self.address, port), Handler)
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(certificate(self.address))
        # 握手は接続ごとのスレッドで行い、応答しない端末で受付を止めない
        self.server.socket = context.wrap_socket(self.server.socket, server_side=True,
                                                 do_handshake_on_connect=False)
        self.url = f"https://{self.address}:{self.server.server_address[1]}/{self.token}/"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def info(self):
        return {"kind": "phone", "url": self.url}

    def qr(self):
        code = cv2.QRCodeEncoder.create().encode(self.url)
        code = cv2.copyMakeBorder(code, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        return cv2.resize(code, None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)

    def close(self):
        self.server.shutdown()
        self.server.server_close()
