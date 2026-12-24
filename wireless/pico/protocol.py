"""PCとPico共用。標準ライブラリのみで動作する固定長フレーム。"""

import hashlib
import struct

PORT = 4210
FORMAT = ">1s4sIH1sB8s"  # 種別、セッション、連番、期限ms、方向、PWM、次の指令用の使い捨て値
SIZE = struct.calcsize(FORMAT)
EMPTY = bytes(8)
MAX_PWM = 160
MAX_MS = 250
DIRECTIONS = (b"S", b"F", b"B", b"L", b"R")


def mac(key, data):
    # MicroPythonにhmacがない場合もPCのHMAC-SHA256と同じ形式を使う。
    if len(key) != 32:
        raise ValueError("32-byte key required")
    block = key + bytes(32)
    inner = bytes([b ^ 0x36 for b in block])
    outer = bytes([b ^ 0x5c for b in block])
    return hashlib.sha256(outer + hashlib.sha256(inner + data).digest()).digest()


def pack(key, kind, session, seq, valid, direction, speed, ticket):
    body = struct.pack(FORMAT, kind, session, seq, valid, direction, speed, ticket)
    return body + mac(key, body)


def unpack(key, packet):
    if len(packet) != SIZE + 32:
        return None
    body = packet[:SIZE]
    mismatch = 0
    for a, b in zip(mac(key, body), packet[SIZE:]):
        mismatch |= a ^ b
    if mismatch:
        return None
    return struct.unpack(FORMAT, body)


def serial_frame(tag, seq, direction, speed):
    data = bytes((tag, (seq >> 8) & 255, seq & 255, direction[0], speed))
    check = 0
    for value in data:
        check ^= value
    return data + bytes((check,))


class Bridge:
    """停止で接続を開始。直前のUNO応答に対応する指令だけを転送する。"""

    def __init__(self, key, exchange, random_bytes, clock, diff):
        self.key, self.exchange, self.random = key, exchange, random_bytes
        self.clock, self.diff = clock, diff
        self.session = None
        self.ticket = EMPTY
        self.issued = self.clock()
        self.seq = 0
        self.last_rx = None

    def halt(self):
        self.session, self.ticket, self.last_rx = None, EMPTY, None
        self.exchange(0, b"S", 0)

    def poll(self):
        if self.last_rx is not None and self.diff(self.clock(), self.last_rx) >= 200:
            self.halt()

    def handle(self, data):
        self.poll()
        msg = unpack(self.key, data)
        if msg is None:
            return None
        kind, session, seq, valid, direction, speed, ticket = msg
        if kind != b"C":
            return None
        now = self.clock()
        if direction != b"S":
            age = self.diff(now, self.issued)
            # 発行時刻はPCが指令を作るより前。両者の時計合わせは不要。
            if (session != self.session or seq <= self.seq or ticket != self.ticket
                    or not 0 <= age < min(valid, MAX_MS) - 40
                    or direction not in DIRECTIONS or not 1 <= speed <= MAX_PWM):
                return None
        else:
            speed = 0
        self.session, self.ticket = None, EMPTY
        if not self.exchange(seq, direction, speed):
            self.halt()
            return None
        self.session, self.seq, self.last_rx = session, seq, now
        self.ticket = self.random(8)
        self.issued = self.clock()
        return pack(self.key, b"A", session, seq, valid, direction, speed, self.ticket)
