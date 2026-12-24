"""実機への送信なしで、実際のUDPリンク、車載中継、カメラ誘導を検査する。"""

import hashlib
import hmac
import http.client
import json
import math
import os
import socket
import threading
import time
import unittest
from types import SimpleNamespace

from test_camera_nav import Bench, FakeSpace
from camera_nav.app import App
from camera_nav.link import Command, RobotLink
from camera_nav.navigator import Navigator, View
from camera_nav.people import Person
from camera_nav.robot_tracker import Pose
from camera_nav.server import make_server
from camera_nav.settings import Settings
from camera_nav.sources import Source
from camera_nav.wireless import PicoLink
from wireless.pico.protocol import Bridge, EMPTY, mac, pack, serial_frame, unpack

KEY = bytes(range(32))
SESSION = b"test"


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.uart = []
        self.ok = True

        def exchange(seq, code, pwm):
            self.uart.append((seq, code, pwm))
            return self.ok

        self.bridge = Bridge(KEY, exchange, os.urandom, lambda: self.now, lambda x, y: x - y)

    def packet(self, seq, code=b"F", session=SESSION, valid=250, speed=90):
        return pack(KEY, b"C", session, seq, valid, code, speed, self.bridge.ticket)

    def test_standard_mac_and_serial(self):
        self.assertEqual(mac(KEY, b"abc"), hmac.digest(KEY, b"abc", hashlib.sha256))
        self.assertEqual(serial_frame(0xA5, 0x10002, b"F", 90), bytes.fromhex("a50002465abb"))

    def test_stop_first_ack_and_replay(self):
        self.assertIsNone(self.bridge.handle(self.packet(1)))
        reply = self.bridge.handle(self.packet(2, b"S"))
        self.assertEqual(unpack(KEY, reply)[1:6], (SESSION, 2, 250, b"S", 0))
        forward = self.packet(3)
        self.assertTrue(self.bridge.handle(forward))
        for bad in (forward, self.packet(2), self.packet(4, session=b"else"),
                    self.packet(5, b"X"), self.packet(6, speed=161), self.packet(7)[:-1],
                    self.packet(8)[:-1] + b"XX", self.packet(9, valid=0)):
            self.assertIsNone(self.bridge.handle(bad))
        self.assertEqual(self.uart, [(2, b"S", 0), (3, b"F", 90)])
        self.assertTrue(self.bridge.handle(self.packet(4, b"S")))
        self.assertEqual(self.uart[-1], (4, b"S", 0))

    def test_delayed_command_and_disconnection(self):
        self.bridge.handle(self.packet(1, b"S"))
        self.now = 80
        self.bridge.handle(self.packet(2))
        self.now = 180
        self.assertIsNone(self.bridge.handle(self.packet(3, valid=100)))
        old = self.packet(4)
        self.now = 280
        self.bridge.poll()
        self.assertEqual(self.uart[-1], (0, b"S", 0))
        self.assertIsNone(self.bridge.handle(old))
        self.bridge.handle(self.packet(5, b"S"))
        self.assertIsNone(self.bridge.handle(old))
        self.assertEqual(sum(cmd == b"F" for _, cmd, _ in self.uart), 1)

    def test_wrong_key_and_failed_uno_ack(self):
        self.assertIsNone(self.bridge.handle(pack(bytes(32), b"C", SESSION, 1, 250, b"S", 0, EMPTY)))
        self.assertFalse(self.uart)
        self.bridge.handle(self.packet(1, b"S"))
        self.ok = False
        self.assertIsNone(self.bridge.handle(self.packet(2)))
        self.assertEqual(self.uart[-1][1], b"S")
        self.assertIsNone(self.bridge.session)


class LoopbackTest(unittest.TestCase):
    def test_actual_udp_with_uno_ack_loss(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
            server.bind(("127.0.0.1", 0))
            server.settimeout(0.02)
            calls = []
            done = threading.Event()

            def exchange(seq, code, speed):
                calls.append((seq, code, speed))
                return code != b"L"

            bridge = Bridge(KEY, exchange, os.urandom, lambda: int(time.monotonic()*1000), lambda x,y: x-y)

            def serve():
                while not done.is_set():
                    try:
                        packet, addr = server.recvfrom(256)
                    except TimeoutError:
                        bridge.poll()
                        continue
                    reply = bridge.handle(packet)
                    if reply:
                        server.sendto(reply, addr)

            thread = threading.Thread(target=serve, daemon=True)
            thread.start()
            link = PicoLink("127.0.0.1", KEY, port=server.getsockname()[1])
            try:
                for seq, direction, ok in [(1, "stop", True), (2, "forward", True),
                                           (3, "turn_left", False), (4, "forward", False),
                                           (5, "stop", True), (6, "turn_right", True),
                                           (7, "stop", True)]:
                    self.assertEqual(link.send(Command(SESSION.hex(), seq, direction)), ok, direction)
                    self.assertEqual(link.connected, ok)
                self.assertIn((2, b"F", 90), calls)
                self.assertNotIn((4, b"F", 90), calls)
                self.assertEqual(calls[-1], (7, b"S", 0))
            finally:
                done.set()
                thread.join(1)
                link.close()


class RecordingLink(RobotLink):
    connected = physical = True

    def __init__(self):
        self.calls = []
        self.ok = True

    def send(self, command):
        self.calls.append(command.direction)
        return self.ok


class DriveTest(unittest.TestCase):
    def setUp(self):
        self.link = RecordingLink()
        self.app = App(Source(), None, Settings(), self.link)
        self.app.watch = SimpleNamespace(usable=True)
        now = time.monotonic()
        self.app.view = View(now, Pose(500, 1500, 0), now,
                             (Person(1, (0, 0, 1, 1), 2500, 1500, now),), FakeSpace(["."*30]*30))

    def test_no_auto_resume(self):
        for failure in ("image", "operator", "ack", "link", "person"):
            with self.subTest(failure=failure):
                self.setUp()
                self.app.start(self.app.snapshot()["control"])
                self.app.drive_once()
                self.assertEqual(self.link.calls[-1], "forward")
                if failure == "image":
                    self.app.view.time -= 1
                elif failure == "operator":
                    self.app.heartbeat -= 1
                elif failure == "person":
                    self.app.view.people[0].seen -= 1
                elif failure == "link":
                    self.link.connected = False
                else:
                    self.link.ok = False
                self.app.drive_once()
                self.assertEqual(self.app.navigator.state, "stopped")
                self.link.ok = self.link.connected = True
                self.app.view.time = self.app.view.people[0].seen = time.monotonic()
                self.app.drive_once()
                self.assertEqual(self.link.calls[-1], "stop")

    def test_referer_does_not_override_stop_and_old_start_is_invalid(self):
        app = self.app
        server = make_server(app, 0)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        client = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=3)
        self.addCleanup(client.close)

        def post(path, token):
            client.request("POST", "/api/"+path, json.dumps({"control":token}),
                           {"Content-Type":"application/json", "Referer":"http://localhost/?cmd=F"})
            reply = client.getresponse()
            reply.read()
            return reply.status

        old = app.snapshot()["control"]
        self.assertEqual(post("start", old), 200)
        app.drive_once()
        self.assertEqual(post("stop", old), 200)
        self.assertEqual(self.link.calls, ["forward", "stop"])
        self.assertEqual(post("start", old), 400)
        self.assertRaises(ValueError, app.jog, "forward", app.snapshot()["control"])

    def test_wheel_test_excludes_autonomy_and_stops_after_pulse(self):
        self.app.wheel_test = True
        token = self.app.snapshot()["control"]
        self.assertRaises(ValueError, self.app.jog, "forward", self.app.control + ".0")
        self.assertRaises(ValueError, self.app.start, token)
        self.app.jog("backward", token)
        self.app.drive_once()
        self.assertEqual(self.link.calls, ["backward", "stop"])
        self.assertRaises(ValueError, self.app.jog, "backward", token)

    def test_near_edge_prevents_motion(self):
        self.app.view.pose = Pose(90, 1500, 0)
        self.app.start(self.app.snapshot()["control"])
        self.app.drive_once()
        self.assertEqual(self.link.calls, ["stop"])

    def test_target_keeps_half_cell_allowance_for_steering(self):
        view = self.app.view
        view.people[0].x = 3400
        self.app.start(self.app.snapshot()["control"])
        self.app.drive_once()
        goal = self.app.navigator.plan.path[-1]
        self.assertGreaterEqual(3000 - goal[0], 250 + view.space.cell/2)
        self.assertEqual(self.link.calls, ["forward"])

    def test_rotation_does_not_hide_failure_to_advance(self):
        nav = self.app.navigator
        view = self.app.view
        self.assertEqual(nav.start(view, view.time), "")
        for t in range(15):
            view.pose = Pose(500, 1500, 1.0 + 0.5 * (t % 2))
            view.time = view.pose_time = view.people[0].seen = t
            nav.tick(view, t)
        self.assertEqual(nav.state, "stopped")
        self.assertIn("前進できません", nav.message)
        self.assertEqual(nav.command, "stop")


class CameraJourneyTest(unittest.TestCase):
    def test_two_wheel_image_guidance_around_obstacles(self):
        bench = Bench().prepare()
        bench.app.navigator = Navigator(bench.settings, two_wheel=True)
        self.assertEqual(bench.start(), "")
        actions = set()
        nav = bench.run(45, lambda k: actions.add(bench.app.navigator.command))
        self.assertEqual(nav.state, "arrived", nav.message)
        self.assertTrue(actions <= {"stop", "forward", "turn_left", "turn_right"})
        self.assertIn("forward", actions)
        self.assertGreater(bench.closest, bench.settings.robot_radius)
        x, y, angle = bench.world.robot
        bearing = math.atan2(bench.world.person[1]-y, bench.world.person[0]-x)
        self.assertGreater(math.cos(bearing-angle), math.cos(math.radians(15)))
