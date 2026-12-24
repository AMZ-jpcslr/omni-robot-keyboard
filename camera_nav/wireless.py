"""2輪車専用の同期UDPリンク。未確認の走行指令は再送しない。"""

import socket
import time

from wireless.pico.protocol import EMPTY, MAX_MS, MAX_PWM, PORT, pack, unpack
from .link import RobotLink

CODES = {"stop": b"S", "forward": b"F", "backward": b"B",
         "turn_left": b"L", "turn_right": b"R"}


class PicoLink(RobotLink):
    physical = True
    ACK_TIMEOUT = 0.115

    def __init__(self, host, key, speed=90, port=PORT):
        if len(key) != 32 or not 1 <= speed <= MAX_PWM:
            raise ValueError("通信鍵またはPWM設定が不正です")
        self.key, self.speed = key, speed
        self.ticket = EMPTY
        self.last_ack = -float("inf")
        self.status = "停止応答待ち"
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect((host, port))

    @property
    def connected(self):
        return time.monotonic() - self.last_ack < 0.18

    @property
    def name(self):
        return "Pico＋UNO ・ " + (self.status if self.connected else "未接続／応答なし")

    def _request(self, command, code):
        speed = 0 if code == b"S" else self.speed
        session = bytes.fromhex(command.session)
        expected = (b"A", session, command.seq, command.valid_ms, code, speed)
        packet = pack(self.key, b"C", *expected[1:], self.ticket)
        end = time.monotonic() + self.ACK_TIMEOUT
        self.sock.send(packet)
        while True:
            left = end - time.monotonic()
            if left <= 0:
                raise TimeoutError
            self.sock.settimeout(left)
            reply = unpack(self.key, self.sock.recv(256))
            if reply and reply[:-1] == expected and time.monotonic() < end:
                self.ticket = reply[-1]
                self.last_ack = time.monotonic()
                self.status = f"UNO受理 #{command.seq} {code.decode()} PWM {speed}"
                return

    def send(self, command):
        code = CODES.get(command.direction)
        if code is None or not 40 < command.valid_ms <= MAX_MS or (code != b"S" and not self.connected):
            self._fail(command)
            return False
        try:
            self._request(command, code)
            return True
        except OSError:
            self._fail(command)
            return False

    def _fail(self, command):
        self.last_ack = -float("inf")
        self.ticket = EMPTY
        # 応答が落ちた場合でも直ちに停止を試す。次の周期も停止から始める。
        try:
            self.sock.send(pack(self.key, b"C", bytes.fromhex(command.session),
                                command.seq, MAX_MS, b"S", 0, EMPTY))
        except OSError:
            pass  # 車載側の独立タイマーで停止

    def close(self):
        self.sock.close()
