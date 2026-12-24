"""映像の認識、行動判断、指令の送信をつなぐ。"""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import math
import secrets
import threading
import time

import cv2
import numpy as np

from .geometry import FloorCamera, CalibrationError
from .link import Command, RobotLink
from .navigator import Navigator, View
from .people import PeopleTracker
from .robot_tracker import RobotTracker
from .space_map import CameraWatch, SpaceMap

TINT = np.array([[0, 0, 0], [40, 60, 235], [120, 120, 120], [0, 140, 255]], np.uint8)  # BGR


class App:
    SEND_EVERY = 0.08  # 秒。既存のPC操作と同じ再送間隔

    def __init__(self, source, detector, settings, link=None, *, two_wheel=False, wheel_test=False):
        self.source, self.detector, self.settings = source, detector, settings
        self.link = link or RobotLink()
        self.lock = threading.RLock()
        self.camera = self.space = self.watch = None
        self.corners = None
        self.tracker, self.people = RobotTracker(), PeopleTracker()
        self.navigator = Navigator(settings, two_wheel or self.link.physical)
        self.wheel_test = wheel_test
        self.control = secrets.token_hex(8)
        self.heartbeat = -math.inf
        self.view = None
        self.boxes = []
        self.worker = self.job = None   # 人検出を別スレッドで行うときだけ使う
        self.pose, self.pose_time = None, -math.inf
        self.frame = None
        self.frame_seq = 0
        self.recent = deque(maxlen=8)   # (画像, 隠れている範囲)
        self.fault = ""
        self.error = ""
        self.rate = 0.0
        self.delay = 0.0
        self.session, self.seq = secrets.token_hex(4), 0
        self.sent = "stop"
        self.running = True
        self.threads = [threading.Thread(target=self._guard, args=(f,), daemon=True)
                        for f in (self._see, self._drive)]

    def start_threads(self):
        self.worker = ThreadPoolExecutor(1, "detector")
        for thread in self.threads:
            thread.start()

    def close(self):
        self.running = False
        self.stop()
        for thread in self.threads:
            if thread.is_alive():
                thread.join(3)
        if self.worker:
            self.worker.shutdown(cancel_futures=True)
        self.link.close()
        self.source.close()

    def _guard(self, loop):
        while self.running:
            try:
                loop()
            except Exception as error:  # 処理が失敗したら必ず停止側に倒す
                with self.lock:
                    self.error = f"{type(error).__name__}: {error}"
                    if self.navigator.running:
                        self.navigator.stop("処理中のエラーで停止しました")
                time.sleep(0.2)

    # --- 認識 ---------------------------------------------------------------

    def _see(self):
        seq = 0
        while self.running:
            item = self.source.next(seq)
            if item is None:
                continue
            seq, when, frame = item
            self.process(frame, when)

    def process(self, frame, when):
        """1枚を認識し、判断に使う View を更新する。"""
        size = frame.shape[1], frame.shape[0]
        with self.lock:
            if self.camera is not None and self.camera.size != size:
                self._forget("映像の大きさか向きが変わりました。四隅を指定し直してください")
            camera, space, watch = self.camera, self.space, self.watch
        pose, people = None, []
        detected = self._detect(frame, when)
        boxes = self.boxes
        if camera is not None:
            pose = self.tracker.locate(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), camera, self.settings)
        with self.lock:
            if camera is not self.camera or space is not self.space:
                return  # 処理中に校正や読み取りがやり直された
            if camera is not None:
                people = (self.people.known(when) if detected is None
                          else self.people.update(boxes, camera, detected))
                if pose is not None:
                    self.pose, self.pose_time = pose, when
                hulls = self._hulls(camera, boxes)
                self.recent.append((frame, hulls))
                if space is not None:
                    # 車体の場所が分からない間は、車体を新しい障害物と取り違えるので更新しない
                    if pose is not None:
                        space.update(frame, hulls)
                    if watch.moved(frame):
                        self._forget("カメラが動いたか、照明が大きく変わりました。四隅から設定し直してください")
                        space = None
            self.view = View(when, self.pose, self.pose_time, tuple(people), self.space, self.fault)
            if self.frame_seq:
                self.rate += 0.1 * (1 / max(1e-3, when - self.frame_time) - self.rate)
            self.frame, self.frame_time = frame, when
            self.delay += 0.2 * (time.monotonic() - when - self.delay)
            self.frame_seq += 1
            self.error = ""

    def _detect(self, frame, when):
        """人の枠を更新し、その映像の時刻を返す。新しい結果がなければ None。

        人検出は車体の位置計算より重いので、並行して進めて車体の更新を待たせない。
        """
        if self.worker is None:
            self.boxes = self.detector(frame)
            return when
        finished = None
        if self.job is not None and self.job[0].done():
            (job, finished), self.job = self.job, None
            self.boxes = job.result()
        if self.job is None:
            self.job = self.worker.submit(self.detector, frame), when
        return finished

    def _hulls(self, camera, boxes):
        hulls = []
        if self.pose is not None:
            s = self.settings
            hulls.append(camera.silhouette(self.pose.x, self.pose.y, s.robot_radius * 1.15, s.robot_height * 1.15))
        for l, t, r, b, *_ in boxes:
            m = 0.08 * (r - l) + 4
            hulls.append(np.array([[l - m, t - m], [r + m, t - m], [r + m, b + m], [l - m, b + m]]).astype(np.int32))
        return hulls

    def _forget(self, reason):
        self.view = None
        self.camera = self.space = self.watch = None
        self.pose, self.pose_time = None, -math.inf
        self.people = PeopleTracker()
        self.recent.clear()
        self.fault = reason
        if self.navigator.running:
            self.navigator.stop(reason)

    # --- 操作 ---------------------------------------------------------------

    def _require_idle(self):
        if self.navigator.running:
            raise ValueError("走行中は変更できません。先に停止してください")

    def calibrate(self, points, width, depth):
        with self.lock:
            self._require_idle()
            if self.frame is None:
                raise ValueError("カメラの映像が届いていません")
            points = np.array(points, float)
            if points.shape != (4, 2) or not np.isfinite(points).all():
                raise ValueError("四隅を4点指定してください")
            size = self.frame.shape[1], self.frame.shape[0]
            camera = FloorCamera.from_floor(points, width, depth, size)
            self.settings.update({"floor_width": width, "floor_depth": depth})
            self._forget("")
            self.camera, self.corners = camera, points.tolist()
            return {"error_px": round(camera.error, 1), "camera_height": round(camera.position[2])}

    def scan(self):
        with self.lock:
            self._require_idle()
            if self.camera is None:
                raise ValueError("先に四隅を指定してください")
            if len(self.recent) < 3:
                raise ValueError("映像を待っています。少し待ってから読み取ってください")
            frames = [f for f, _ in self.recent]
            hulls = [h for _, group in self.recent for h in group]
            space = SpaceMap(self.camera, self.settings).scan(frames, hulls)
            if self.pose is not None:  # 車体が今いる場所は通れる
                # 車体の輪郭として隠した足元の円（_hulls の半径）まで含める
                space.reveal(self.pose.x, self.pose.y, self.settings.robot_radius * 1.15 + 1.5 * space.cell)
            self.space, self.watch = space, CameraWatch(frames[-1], hulls)
            self.view = None
            self.fault = ""

    def paint(self, strokes, blocked):
        with self.lock:
            self._require_idle()
            if self.space is None:
                raise ValueError("先に空間を読み取ってください")
            for x, y, radius in strokes:
                if not all(map(math.isfinite, (x, y, radius))):
                    raise ValueError("座標が正しくありません")
                self.space.paint(x, y, radius, blocked)

    def configure(self, values):
        with self.lock:
            self._require_idle()
            self.settings.update(values)

    def _ready(self, now):
        if self.wheel_test:
            return "車輪テスト中です。車輪を浮かせてください"
        if self.link.physical:
            if not self.link.connected:
                return "PicoとUNOの停止応答を待っています"
            if self.settings.margin <= 0:
                return "実測に基づいた余裕を設定してください"
            if self.watch is None or not self.watch.usable:
                return "カメラのずれを監視できる背景で読み取り直してください"
        return self.navigator.ready(self.view, now)

    def _valid_control(self, token):
        # 停止以前のクリックや遅れて届いた操作を受け付けない。
        if not isinstance(token, str):
            return False
        generation, _, stamp = token.partition(".")
        return (generation == self.control and stamp.isdecimal() and len(stamp) < 18
                and 0 <= int(time.monotonic() * 1000) - int(stamp) < 1000)

    def start(self, control=None):
        with self.lock:
            self._require_idle()
            if self.link.physical and not self._valid_control(control):
                raise ValueError("古い開始操作です")
            now = time.monotonic()
            reason = self._ready(now) or self.navigator.start(self.view, now)
            if reason:
                raise ValueError(reason)
            self.control = secrets.token_hex(8)
            self.heartbeat = now

    def keep_alive(self, control):
        with self.lock:
            if control == self.control and self.navigator.running:
                self.heartbeat = time.monotonic()

    def jog(self, direction, control):
        with self.lock:
            if (not self.wheel_test or not self.link.connected or not self._valid_control(control)
                    or direction not in ("forward", "backward", "turn_left", "turn_right")):
                raise ValueError("車輪テストを実行できません")
            self.control = secrets.token_hex(8)
            self._send(direction)  # 次の定期送信では必ず停止

    def stop(self):
        with self.lock:
            self.control = secrets.token_hex(8)
            self.navigator.stop()
            self._send("stop")

    def choose(self, person_id):
        with self.lock:
            self._require_idle()
            self.navigator.target_id = person_id

    # --- 指令 ---------------------------------------------------------------

    def _send(self, direction):
        with self.lock:
            self.seq += 1
            self.sent = direction
            if self.link.send(Command(self.session, self.seq, direction)) is False:
                self.sent = "stop"
                self.control = secrets.token_hex(8)
                if self.navigator.running or self.navigator.state == "arrived" or direction != "stop":
                    self.navigator.stop("車体の受理応答がありません。接続を確認してください")

    def drive_once(self):
        with self.lock:
            nav = self.navigator
            now = time.monotonic()
            if self.link.physical and nav.running:
                if not self.link.connected:
                    nav.stop("無線応答が途絶えました")
                elif now - self.heartbeat > 0.6:
                    nav.stop("操作画面の更新が止まりました")
            direction = nav.tick(self.view, now, self.link.connected)
            if self.link.physical and direction != "stop":
                # 経路計算が長引いた場合も、古い位置から新しい指令を作らない。
                now = time.monotonic()
                if (not self.running or not self.link.connected or nav.ready(self.view, now)
                        or now - self.heartbeat > 0.6):
                    nav.stop("位置・映像または通信の更新が途絶えました")
                    direction = "stop"
            self._send(direction)

    def _drive(self):
        following = time.monotonic()
        while self.running:
            self.drive_once()
            following = max(following + self.SEND_EVERY, time.monotonic())
            time.sleep(max(0, following - time.monotonic()))

    # --- 表示 ---------------------------------------------------------------

    def picture(self):
        """障害物を重ねた現在の映像（JPEG）。"""
        with self.lock:
            if self.frame is None:
                return None
            frame, camera, space = self.frame, self.camera, self.space
            state = None if space is None else space.merged()
        if camera is not None and state is not None:
            frame = frame.copy()
            c = space.cell
            world = [[0, 0, 0], [space.nx * c, 0, 0], [space.nx * c, space.ny * c, 0], [0, space.ny * c, 0]]
            corners = camera.project(world)
            if np.isfinite(corners).all():
                # マスの中心が整数の座標になるので、角は半マス外側
                a, b, d = -0.5, space.nx - 0.5, space.ny - 0.5
                H = cv2.getPerspectiveTransform(np.float32([[a, a], [b, a], [b, d], [a, d]]), np.float32(corners))
                label = cv2.warpPerspective(state, H, camera.size, flags=cv2.INTER_NEAREST)
                where = label > 0
                frame[where] = (0.55 * frame[where] + 0.45 * TINT[label[where]]).astype(np.uint8)
        return cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()

    def snapshot(self):
        """画面用の状態。"""
        with self.lock:
            now, view, nav = time.monotonic(), self.view, self.navigator
            control = self.control if nav.running else f"{self.control}.{int(now * 1000)}"
            live = view is not None and now - view.time < 1
            result = {
                "seq": self.frame_seq, "live": live,
                "size": None if self.frame is None else [self.frame.shape[1], self.frame.shape[0]],
                "rate": round(self.rate, 1) if live else 0, "delay_ms": round(self.delay * 1000),
                "source": self.source.info(), "link": self.link.name, "link_connected": self.link.connected,
                "corners": self.corners, "calibrated": self.camera is not None,
                "camera_height": None if self.camera is None else round(self.camera.position[2]),
                "scanned": self.space is not None,
                "camera_watch": self.watch is None or self.watch.usable, "fault": self.fault, "error": self.error,
                "state": nav.state, "message": nav.message, "command": self.sent,
                "control": control, "physical": self.link.physical, "wheel_test": self.wheel_test,
                "ready": "" if nav.running else self._ready(now),
                "target": nav.target_id, "active": nav.active_id if nav.running else None,
                "settings": asdict(self.settings), "robot": None, "people": [], "path": None, "map": None}
            camera, space = self.camera, self.space
            if camera is None:
                return result
            px = lambda points: [[round(float(v), 1) if math.isfinite(v) else None for v in p]
                                 for p in camera.project(points)]
            if self.pose is not None and now - self.pose_time < 1:
                p, r = self.pose, self.settings.robot_radius
                tip = [p.x + r * 1.5 * math.cos(p.heading), p.y + r * 1.5 * math.sin(p.heading)]
                ring = [[p.x + r * math.cos(a), p.y + r * math.sin(a), 0] for a in np.linspace(0, 2 * math.pi, 25)]
                result["robot"] = {"x": round(p.x), "y": round(p.y), "heading": round(math.degrees(p.heading), 1),
                                   "fresh": now - self.pose_time < nav.FRESH, "ring": px(ring),
                                   "arrow": px([[p.x, p.y, 0], [*tip, 0]])}
            if live:
                result["people"] = [{"id": p.id, "x": round(p.x), "y": round(p.y), "cut_off": p.cut_off,
                                     "box": [round(float(v)) for v in p.box]} for p in view.people]
            if nav.plan is not None and nav.state != "stopped":
                result["path"] = {"points": [[round(x), round(y)] for x, y in nav.plan.path],
                                  "pixels": px([[x, y, 0] for x, y in nav.plan.path])}
            if space is not None:
                result["map"] = {"nx": space.nx, "ny": space.ny, "cell": space.cell,
                                 "cells": "".join(map(str, space.merged().ravel()))}
            return result
