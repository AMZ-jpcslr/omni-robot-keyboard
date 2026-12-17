"""python -m unittest discover -s tests で実行する。カメラ、ロボット、人検出モデルは不要。"""

import http.client
import json
import math
from pathlib import Path
import ssl
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock
import urllib.parse

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))

from camera_nav import sources
from camera_nav.app import App
from camera_nav.geometry import CalibrationError, FloorCamera, wrap
from camera_nav.navigator import COMMANDS, Navigator, View
from camera_nav.people import PeopleTracker, Person
from camera_nav.planner import Planner
from camera_nav.robot_tracker import Pose, RobotTracker
from camera_nav.server import make_server
from camera_nav.settings import Settings
from camera_nav.simulator import SimulatedLink, World
from camera_nav.sources import PhoneSource, Source
from camera_nav.space_map import FREE, NEW_OBSTACLE, OBSTACLE, CameraWatch, SpaceMap


def corners_of(world):
    w, d = world.settings.floor_width, world.settings.floor_depth
    return world.camera.project([[0, 0, 0], [w, 0, 0], [w, d, 0], [0, d, 0]])


class Bench:
    """時計を進めながら、描いた映像で認識から走行までを回す。"""

    def __init__(self, **world):
        self.settings = Settings()
        self.world = World(self.settings, **world)
        self.person_visible = True
        self.app = App(Source(), self.detect, self.settings, SimulatedLink(self.world))
        self.now = time.monotonic()
        self.closest = math.inf

    def detect(self, frame):
        return [(*self.world.person_box(), 0.9)] if self.person_visible else []

    def see(self, count=1):
        for _ in range(count):
            self.now += 0.1
            self.app.process(self.world.render(), self.now)

    def prepare(self):
        self.see()
        self.app.calibrate(corners_of(self.world).tolist(), self.settings.floor_width, self.settings.floor_depth)
        self.see(8)
        self.app.scan()
        self.see()
        return self

    def start(self):
        return self.app.navigator.start(self.app.view, self.now)

    def run(self, seconds=60, each=None):
        nav = self.app.navigator
        for k in range(int(seconds * 10)):
            if each:
                each(k)
            command = nav.tick(self.app.view, self.now)
            self.world.direction, self.world.until = command, math.inf
            self.world.step(0.1, self.now)
            self.closest = min(self.closest, self.world.clearance())
            self.see()
            if not nav.running:
                break
        return nav


class GeometryTest(unittest.TestCase):
    def setUp(self):
        self.world = World(Settings())

    def test_recovers_camera_from_rough_corners(self):
        clicked = corners_of(self.world) + np.random.default_rng(1).normal(0, 1.5, (4, 2))
        camera = FloorCamera.from_floor(clicked, 2400, 1800, (1280, 720))
        for x, y, z in ((300, 300, 0), (2000, 1500, 0), (1200, 900, 160)):
            pixel = self.world.camera.project([[x, y, z]])
            self.assertLess(math.dist(camera.at_height(pixel, z)[0], (x, y)), 25)

    def test_rejects_wrong_order_and_horizon(self):
        with self.assertRaises(CalibrationError):
            FloorCamera.from_floor(corners_of(self.world)[::-1], 2400, 1800, (1280, 720))
        self.assertTrue(np.isnan(self.world.camera.at_height([[640, -5000]])).all())

    def test_robot_pose_at_every_heading(self):
        tracker, gray = RobotTracker(), lambda: cv2.cvtColor(self.world.render(), cv2.COLOR_BGR2GRAY)
        for degrees in range(-180, 180, 30):
            self.world.robot[:] = [700, 500, math.radians(degrees)]
            pose = tracker.locate(gray(), self.world.camera, self.world.settings)
            self.assertIsNotNone(pose, degrees)
            self.assertLess(math.dist((pose.x, pose.y), (700, 500)), 20, degrees)
            self.assertLess(abs(wrap(pose.heading - math.radians(degrees))), math.radians(6), degrees)

    def test_person_position_allows_for_leaning_at_the_edge(self):
        for place in ((2448, 1116), (100, 1500), (1200, 2100)):
            self.world.person[:] = place
            tracker = PeopleTracker()
            for t in range(4):
                people = tracker.update([(*self.world.person_box(), 0.9)], self.world.camera, t / 10)
            self.assertLess(math.dist((people[0].x, people[0].y), place), 160, place)


class SpaceMapTest(unittest.TestCase):
    def setUp(self):
        self.world = World(Settings())
        self.hull = self.world.camera.silhouette(*self.world.robot[:2], 200, 210)
        self.space = SpaceMap(self.world.camera, self.world.settings).scan([self.world.render()], [self.hull])

    def test_scan_finds_boxes_and_open_floor(self):
        for bx, by, bw, bd, *_ in self.world.boxes:
            self.assertEqual(self.space.state[self.space.index(bx + bw / 2, by + bd / 2)], OBSTACLE)
        for x, y in ((1200, 200), (1900, 600), (500, 1500)):
            self.assertEqual(self.space.state[self.space.index(x, y)], FREE)

    def test_new_object_appears_and_disappears(self):
        self.world.boxes.append((1700, 300, 200, 200, 150, (40, 150, 40)))
        for _ in range(8):
            self.space.update(self.world.render(), [self.hull])
        spot = self.space.index(1800, 400)
        self.assertEqual(self.space.merged()[spot], NEW_OBSTACLE)
        self.space.paint(1800, 400, 300, False)
        self.assertEqual(self.space.merged()[spot], NEW_OBSTACLE)  # 手直しでは新しい物を消せない
        self.world.boxes.pop()
        for _ in range(16):
            self.space.update(self.world.render(), [self.hull])
        self.assertEqual(self.space.merged()[spot], FREE)

    def test_exposure_change_is_not_an_obstacle(self):
        before = self.space.merged()
        for _ in range(10):
            self.space.update((self.world.render() * 0.8).astype(np.uint8), [self.hull])
        self.assertLess(np.mean(before != self.space.merged()), 0.01)

    def test_paint_and_undo(self):
        spot = self.space.index(1200, 200)
        self.space.paint(1200, 200, 60, True)
        self.assertEqual(self.space.merged()[spot], OBSTACLE)
        self.space.paint(1200, 200, 60, None)
        self.assertEqual(self.space.merged()[spot], FREE)

    def test_camera_watch(self):
        frame = self.world.render()
        watch = CameraWatch(frame, [self.hull])
        self.assertTrue(watch.usable)
        self.world.robot[0] += 900
        for _ in range(5):
            self.assertFalse(watch.moved(self.world.render()))
        shifted = np.roll(self.world.render(), 14, axis=1)
        self.assertTrue([watch.moved(shifted) for _ in range(3)][-1])


class FakeSpace:
    """塗った通りの地図。"""

    def __init__(self, rows, cell=100):
        self.grid = np.array([[c == "#" for c in row] for row in rows])
        self.ny, self.nx = self.grid.shape
        self.cell = cell

    index = SpaceMap.index

    def blocked(self):
        return self.grid


class PlannerTest(unittest.TestCase):
    WALL = ["..........", "..........", "..........", "#######...", "..........", "..........", ".........."]

    def test_goes_round_a_wall_and_keeps_clearance(self):
        planner = Planner(FakeSpace(self.WALL), (150, 150), 80, 20)
        plan = planner.to_person((150, 1200), 500)
        self.assertGreater(max(x for x, _ in plan.path), 750)
        for x, y in plan.path[1:]:
            self.assertGreaterEqual(planner.clearance[planner.space.index(x, y)], 100)

    def test_closed_wall_stays_on_this_side(self):
        rows = [r if "#" not in r else "#" * 10 for r in self.WALL]
        plan = Planner(FakeSpace(rows), (150, 150), 80, 20).to_person((150, 1200), 500)
        self.assertTrue(plan.limited)
        self.assertLess(plan.path[-1][1], 300)

    def test_gap_narrower_than_robot_is_not_used(self):
        rows = [r if "#" not in r else "####.#####" for r in self.WALL]
        plan = Planner(FakeSpace(rows), (450, 150), 80, 20).to_person((450, 1200), 500)
        self.assertLess(plan.path[-1][1], 300)

    def test_outside_or_on_obstacle_has_no_path(self):
        self.assertIsNone(Planner(FakeSpace(self.WALL), (-50, 100), 80, 20).to_person((500, 600), 300))
        self.assertIsNone(Planner(FakeSpace(self.WALL), (150, 350), 80, 20).to_person((500, 600), 300))

    def test_too_close_to_edge_only_moves_away(self):
        planner = Planner(FakeSpace(["." * 20] * 20), (150, 1000), 200, 50)
        self.assertTrue(planner.escaping)
        self.assertTrue(planner.can_step(150, 0))
        self.assertFalse(planner.can_step(-100, 0))
        self.assertFalse(planner.can_step(0, 150))


class NavigatorTest(unittest.TestCase):
    def setUp(self):
        self.settings = Settings(robot_radius=100, margin=50)
        self.nav = Navigator(self.settings)
        self.space = FakeSpace(["." * 30] * 30)
        self.person = Person(1, (0, 0, 1, 1), 2500, 1500, 0)

    def view(self, t, x=500, y=1500, heading=0.0, people=None, **more):
        return View(t, Pose(x, y, heading), t, (self.person,) if people is None else people, self.space, **more)

    def test_direction_is_relative_to_the_robot(self):
        for heading, expected in ((0, "forward"), (90, "right"), (180, "backward"), (-90, "left"), (45, "front_right")):
            self.nav = Navigator(self.settings)
            self.assertEqual(self.nav.start(self.view(0, heading=math.radians(heading)), 0), "")
            self.assertEqual(self.nav.tick(self.view(0, heading=math.radians(heading)), 0), expected)

    def test_does_not_start_without_inputs(self):
        self.assertIn("映像", self.nav.start(None, 0))
        self.assertIn("映像", self.nav.start(self.view(0), 5))
        self.assertIn("人", self.nav.start(self.view(0, people=()), 0))
        self.assertIn("ずれ", self.nav.start(self.view(0, fault="ずれ"), 0))
        blind = self.view(1)
        blind.pose_time = 0
        self.assertIn("目印", self.nav.start(blind, 1))
        self.assertEqual(self.nav.tick(self.view(1), 1), "stop")

    def test_short_loss_resumes_but_long_loss_needs_restart(self):
        self.nav.start(self.view(0), 0)
        self.assertEqual(self.nav.tick(self.view(0), 0), "forward")
        self.assertEqual(self.nav.tick(self.view(0.5, people=()), 0.5), "stop")
        self.assertEqual(self.nav.tick(self.view(1), 1), "forward")
        self.assertEqual(self.nav.tick(self.view(1), 2), "stop")   # 映像が古い
        self.assertEqual(self.nav.tick(self.view(1), 4.1), "stop")
        self.assertEqual(self.nav.state, "stopped")
        self.assertEqual(self.nav.tick(self.view(5), 5), "stop")  # 映像が戻っても自動では動かない

    def test_keeps_to_the_same_person(self):
        self.nav.start(self.view(0), 0)
        self.nav.tick(self.view(0), 0)
        nearer = Person(2, (0, 0, 1, 1), 500, 2400, 0)
        self.assertEqual(self.nav.tick(self.view(0.1, people=(nearer, self.person)), 0.1), "forward")
        self.assertEqual(self.nav.tick(self.view(0.2, people=(nearer,)), 0.2), "stop")

    def test_arrival_turns_then_holds(self):
        self.nav.start(self.view(0), 0)
        self.assertEqual(self.nav.tick(self.view(0, x=1990, heading=1.0), 0), "turn_right")
        self.assertEqual(self.nav.tick(self.view(0.1, x=1990, heading=0.05), 0.1), "stop")
        self.assertEqual(self.nav.state, "arrived")
        self.assertEqual(self.nav.tick(self.view(0.2, x=1500), 0.2), "stop")

    def test_gives_up_when_the_robot_does_not_move(self):
        self.nav.start(self.view(0), 0)
        for k in range(100):
            self.nav.tick(self.view(k / 10), k / 10)
        self.assertEqual(self.nav.state, "stopped")

    def test_commands_match_the_existing_controller(self):
        try:
            from keyboard_drive import V3_FRAMES
        except ImportError as error:
            self.skipTest(error)
        self.assertLessEqual(set(COMMANDS), set(V3_FRAMES))


class JourneyTest(unittest.TestCase):
    def check_arrival(self, bench):
        nav, world = bench.app.navigator, bench.world
        self.assertEqual(nav.state, "arrived", nav.message)
        self.assertGreater(bench.closest, bench.settings.robot_radius + 30)
        x, y, heading = world.robot
        bearing = math.atan2(world.person[1] - y, world.person[0] - x)
        self.assertLess(abs(wrap(bearing - heading)), math.radians(15))

    def test_reaches_person_from_several_starts(self):
        for robot, person in (((340, 540, 1.57), (2448, 1116)), ((2000, 400, 3.0), (-100, 1300)),
                              ((400, 1400, -0.8), (2300, 300))):
            with self.subTest(robot=robot):
                bench = Bench(robot=robot, person=person).prepare()
                self.assertEqual(bench.start(), "")
                bench.run()
                self.check_arrival(bench)

    def test_avoids_object_placed_during_the_run(self):
        bench = Bench(boxes=[], robot=(340, 900, 0), person=(2500, 900)).prepare()
        self.assertEqual(bench.start(), "")

        def drop(k):
            if k == 10:
                bench.world.boxes.append((1250, 780, 200, 240, 150, (60, 60, 190)))
        bench.run(each=drop)
        self.check_arrival(bench)

    def test_follows_person_who_moves(self):
        bench = Bench(boxes=[], robot=(340, 400, 0), person=(2500, 500)).prepare()
        self.assertEqual(bench.start(), "")

        def walk(k):
            if k < 40:
                bench.world.person[1] += 20
        bench.run(each=walk)
        self.check_arrival(bench)

    def test_stops_when_person_leaves_or_camera_moves(self):
        bench = Bench().prepare()
        bench.start()
        bench.run(1)
        bench.person_visible = False
        self.assertEqual(bench.run(5).state, "stopped")

        bench = Bench().prepare()
        bench.start()
        bench.run(1)
        render = bench.world.render
        bench.world.render = lambda: np.roll(render(), 30, axis=1)
        self.assertEqual(bench.run(5).state, "stopped")
        self.assertIn("カメラ", bench.app.navigator.message)
        self.assertIsNone(bench.app.camera)


class ServerTest(unittest.TestCase):
    def test_control_page_is_local_only(self):
        app = App(Source(), lambda frame: [], Settings())
        server = make_server(app, 0)
        port = server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)

        def call(method, path, headers=None, body=None):
            c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            c.request(method, path, body, headers or {})
            r = c.getresponse()
            data = r.read()
            c.close()
            return r.status, data

        self.assertEqual(call("GET", "/")[0], 200)
        self.assertEqual(json.loads(call("GET", "/state")[1])["state"], "idle")
        self.assertIn(b"<svg", call("GET", "/markers")[1])
        self.assertEqual(call("GET", "/state", {"Host": "evil.example"})[0], 403)
        kind = {"Content-Type": "application/json"}
        self.assertEqual(call("POST", "/api/stop", kind, "{}")[0], 200)
        self.assertEqual(call("POST", "/api/start", {**kind, "Origin": "https://evil.example"}, "{}")[0], 403)
        self.assertEqual(call("POST", "/api/start", {"Content-Type": "text/plain"}, "{}")[0], 403)
        self.assertEqual(call("POST", "/api/start", kind, "{}")[0], 400)
        self.assertEqual(call("POST", "/api/settings", kind, '{"robot_radius": -1}')[0], 400)

    def test_phone_needs_the_token(self):
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(sources, "LOCAL", Path(folder)):
            phone = PhoneSource(0, "127.0.0.1")
        self.addCleanup(phone.close)
        url = urllib.parse.urlsplit(phone.url)
        context = ssl._create_unverified_context()

        def call(method, path, body=None):
            c = http.client.HTTPSConnection("127.0.0.1", url.port, timeout=5, context=context)
            c.request(method, path, body)
            status = c.getresponse().status
            c.close()
            return status

        image = cv2.imencode(".jpg", np.full((72, 128, 3), 90, np.uint8))[1].tobytes()
        self.assertEqual(call("GET", "/"), 404)
        self.assertEqual(call("POST", "/wrong/frame", image), 404)
        self.assertIsNone(phone.next(0, 0.05))
        self.assertEqual(call("GET", url.path), 200)
        self.assertEqual(call("POST", url.path + "frame", b"not an image"), 400)
        self.assertEqual(call("POST", url.path + "frame", image), 204)
        self.assertEqual(phone.next(0, 1)[2].shape, (72, 128, 3))
        text = cv2.QRCodeDetector().detectAndDecode(phone.qr())[0]
        self.assertEqual(text, phone.url)


if __name__ == "__main__":
    unittest.main()
