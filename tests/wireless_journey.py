"""任意の結合試験。実際の人物検出とUDPを使い、カメラ、時刻、車体は模擬する。"""

from collections import Counter
import os
import socket
import threading
from unittest.mock import patch

from test_camera_nav import Bench
from camera_nav.navigator import Navigator
from camera_nav.people import PersonDetector
from camera_nav.wireless import PicoLink
from wireless.pico.protocol import Bridge


def main():
    bench = Bench()
    app = bench.app
    app.detector = PersonDetector()
    bench.prepare()
    key = os.urandom(32)
    counts = Counter()

    class Clock:
        def monotonic(self):
            return bench.now

    def exchange(seq, code, speed):
        counts[code] += 1
        bench.world.direction = {b"S": "stop", b"L": "turn_left", b"R": "turn_right", b"F": "forward"}[code]
        bench.world.until = bench.now + 0.2
        return True

    bridge = Bridge(key, exchange, os.urandom, lambda: int(1000 * bench.now), lambda x, y: x - y)
    done = threading.Event()

    def serve():
        while not done.is_set():
            try:
                data, addr = server.recvfrom(128)
            except TimeoutError:
                continue
            response = bridge.handle(data)
            if response:
                server.sendto(response, addr)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
        server.bind(("127.0.0.1", 0))
        server.settimeout(0.1)
        worker = threading.Thread(target=serve, daemon=True)
        worker.start()
        app.link = PicoLink("127.0.0.1", key, port=server.getsockname()[1])
        app.navigator = Navigator(bench.settings, two_wheel=True)
        try:
            with patch("camera_nav.app.time", Clock()), patch("camera_nav.wireless.time", Clock()):
                app.drive_once()
                app.start(app.snapshot()["control"])
                for _ in range(300):
                    app.keep_alive(app.control)
                    app.drive_once()
                    bench.world.step(0.1, bench.now)
                    bench.closest = min(bench.closest, bench.world.clearance())
                    if not app.navigator.running:
                        break
                    bench.see()
                print(app.navigator.state, app.navigator.message, counts, app.link.status)
                if (app.navigator.state != "arrived" or bench.world.direction != "stop"
                        or not counts[b"F"] or not app.link.connected
                        or bench.closest <= bench.settings.robot_radius):
                    raise RuntimeError("誘導から停止応答までの試験に失敗しました")
        finally:
            done.set()
            worker.join(1)
            app.link.close()


if __name__ == "__main__":
    main()
