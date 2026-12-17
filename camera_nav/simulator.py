"""カメラとロボットがなくても試せる模擬空間。

床・箱・車体・人を横からのカメラで描く。目印の検出、障害物の読み取り、経路計算、
行動判断は実際の映像と同じ処理を通る。人も絵で描き、同じ検出モデルで見つける。
"""

import math
import threading
import time

import cv2
import numpy as np

from .geometry import FloorCamera
from .link import RobotLink
from .navigator import DIRECTIONS
from .robot_tracker import DICTIONARY, TOP, marker_corners, place
from .sources import Source

SPEED = 180.0                 # mm/秒
TURN = math.radians(50)       # rad/秒
SIZE = (1280, 720)


def look_at(position, target, focal, size=SIZE):
    position, target = np.array(position, float), np.array(target, float)
    z = target - position
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1])
    x /= np.linalg.norm(x)
    R = np.stack([x, np.cross(z, x), z])
    K = [[focal, 0, size[0] / 2], [0, focal, size[1] / 2], [0, 0, 1]]
    return FloorCamera(K, cv2.Rodrigues(R)[0], -R @ position, size)


def draw_person():
    """人の絵と、その不透明な部分。高さ1000画素が身長にあたる。"""
    image, scale, middle = np.zeros((1000, 360, 3), np.uint8), 1000 / 172, 180
    skin, shirt, dark = (140, 170, 215), (120, 60, 40), (60, 45, 40)
    at = lambda a, b: (round(middle + a * scale), round(999 - b * scale))
    size = lambda v: round(v * scale)
    for q in (-1, 1):
        cv2.line(image, at(q * 8, 85), at(q * 10, 8), dark, size(15))
        cv2.ellipse(image, at(q * 13, 4), (size(11), size(4)), 0, 0, 360, (30, 30, 30), -1)
        cv2.line(image, at(q * 20, 135), at(q * 25, 108), shirt, size(10))
        cv2.line(image, at(q * 25, 108), at(q * 24, 82), skin, size(7))
    cv2.fillPoly(image, [np.array([at(-24, 142), at(24, 142), at(18, 82), at(-18, 82)])], shirt)
    cv2.line(image, at(0, 140), at(0, 150), skin, size(10))
    cv2.ellipse(image, at(0, 158), (size(9), size(12)), 0, 0, 360, skin, -1)
    cv2.ellipse(image, at(0, 163), (size(10), size(8)), 0, 180, 360, (25, 25, 30), -1)
    return image, np.where(image.any(axis=2), 255, 0).astype(np.uint8)


class World:
    def __init__(self, settings, boxes=None, robot=None, person=None):
        self.settings = settings
        w, d = settings.floor_width, settings.floor_depth
        self.camera = look_at((w * 0.45, -1.35 * d, 1900), (w * 0.52, d * 0.5, 700), 900)
        # x, y, 幅, 奥行, 高さ, 色(BGR)
        self.boxes = boxes if boxes is not None else [
            (w * 0.40, d * 0.30, 260, 220, 200, (60, 60, 190)),
            (w * 0.60, d * 0.66, 220, 200, 170, (150, 90, 40))]
        self.robot = list(robot or (w * 0.14, d * 0.3, math.radians(90)))
        self.person = list(person or (w * 1.02, d * 0.62))
        self.direction, self.until = "stop", 0.0
        self.background = self._floor()
        self.figure = draw_person()
        self.textures = {m: cv2.copyMakeBorder(cv2.aruco.generateImageMarker(DICTIONARY, m, 240),
                                               30, 30, 30, 30, cv2.BORDER_CONSTANT, value=255)
                         for m in range(5)}

    def _floor(self):
        w, d = int(self.settings.floor_width), int(self.settings.floor_depth)
        rng = np.random.default_rng(3)
        small = np.full((d // 10, w // 10, 3), (165, 190, 208), np.float32)
        small += rng.normal(0, 3, (d // 10, 1, 1)) + rng.normal(0, 1.5, (d // 10, w // 10, 1))
        small *= np.linspace(0.88, 1.06, w // 10)[None, :, None]  # 照明のむら
        texture = np.clip(small, 0, 255).astype(np.uint8)
        image = np.full((SIZE[1], SIZE[0], 3), (178, 184, 186), np.uint8)
        # 走行範囲の外は壁と灰色の床。境目はカメラのずれを調べる手がかりになる
        wall = self.camera.project([[-3000, d + 700, 0], [w + 3000, d + 700, 0]]).round().astype(int)
        cv2.fillPoly(image, [np.array([wall[0], wall[1], [SIZE[0] * 2, SIZE[1]], [-SIZE[0], SIZE[1]]])], (128, 132, 130))
        for x in np.arange(-2400, w + 2400, 800):
            a, b = self.camera.project([[x, d + 700, 0], [x, d + 700, 2400]]).round().astype(int)
            cv2.line(image, a.tolist(), b.tolist(), (160, 166, 168), 2, cv2.LINE_AA)
        corners = self.camera.project([[0, 0, 0], [w, 0, 0], [w, d, 0], [0, d, 0]])
        h, v = texture.shape[:2]
        H = cv2.getPerspectiveTransform(np.float32([[0, 0], [v, 0], [v, h], [0, h]]), np.float32(corners))
        warped = cv2.warpPerspective(texture, H, SIZE, flags=cv2.INTER_LINEAR)
        mask = cv2.warpPerspective(np.full((h, v), 255, np.uint8), H, SIZE)
        image[mask > 127] = warped[mask > 127]
        return image

    def step(self, dt, now):
        if now > self.until:
            self.direction = "stop"
        x, y, heading = self.robot
        if self.direction in DIRECTIONS:
            a = heading + DIRECTIONS[self.direction]
            self.robot[0] += SPEED * dt * math.cos(a)
            self.robot[1] += SPEED * dt * math.sin(a)
        elif self.direction == "turn_left":
            self.robot[2] += TURN * dt
        elif self.direction == "turn_right":
            self.robot[2] -= TURN * dt

    def clearance(self):
        """車体中心から最も近い箱または床の端までの距離。"""
        x, y, _ = self.robot
        gaps = [x, y, self.settings.floor_width - x, self.settings.floor_depth - y]
        for bx, by, bw, bd, *_ in self.boxes:
            gaps.append(math.hypot(max(bx - x, 0, x - bx - bw), max(by - y, 0, y - by - bd)))
        return min(gaps)

    def _faces(self):
        """(奥行き, 画素の四角形, 色またはテクスチャ)"""
        eye = self.camera.position
        solids = [(bx, by, bw, bd, bh, color, None) for bx, by, bw, bd, bh, color in self.boxes]
        for bx, by, bw, bd, bh, color, _ in solids:
            base = np.array([[bx, by], [bx + bw, by], [bx + bw, by + bd], [bx, by + bd]], float)
            yield from self._prism(base, 0, bh, color, eye)
        s, (x, y, heading) = self.settings, self.robot
        half = s.marker_side_offset - 1
        square = np.array([[half, half, 0], [-half, half, 0], [-half, -half, 0], [half, -half, 0]], float)
        body = place(square, x, y, heading)[:, :2]
        wide = place(square * 1.6, x, y, heading)[:, :2]
        yield from self._prism(wide, 0, 50, (70, 130, 60), eye)
        yield from self._prism(body, 50, s.marker_top_height - 1, (215, 215, 215), eye)
        for marker, quad in marker_corners(s).items():
            center = quad.mean(0)
            quad = center + (quad - center) * 300 / 240  # 白い余白の分
            quad = place(quad, x, y, heading)
            normal = np.cross(quad[3] - quad[0], quad[1] - quad[0])
            if normal @ (eye - quad.mean(0)) > 0:
                yield np.linalg.norm(eye - quad.mean(0)) - 60, self.camera.project(quad), self.textures[marker]

    def _prism(self, base, low, high, color, eye):
        n = len(base)
        bottom = np.hstack([base, np.full((n, 1), low)])
        top = np.hstack([base, np.full((n, 1), high)])
        depth = np.linalg.norm(eye - np.vstack([bottom, top]).mean(0))
        faces = [np.array([bottom[i], bottom[(i + 1) % n], top[(i + 1) % n], top[i]]) for i in range(n)]
        for k, face in enumerate([*faces, top]):
            normal = np.cross(face[1] - face[0], face[2] - face[0])
            if normal @ (eye - face.mean(0)) > 0:
                shade = (0.72, 0.85, 0.72, 0.85, 1.0)[k]
                yield depth, self.camera.project(face), tuple(int(c * shade) for c in color)

    def person_quad(self):
        """カメラの方を向いて立つ人の板（左上、右上、右下、左下の画素）。"""
        x, y = self.person
        eye = self.camera.position[:2]
        side = np.array([y - eye[1], eye[0] - x])
        side = side / np.linalg.norm(side) * 306  # 絵の幅360/1000 × 身長1700 の半分
        return self.camera.project([[x - side[0], y - side[1], 1700], [x + side[0], y + side[1], 1700],
                                    [x + side[0], y + side[1], 0], [x - side[0], y - side[1], 0]])

    def person_box(self):
        """検出モデルを使わない試験用の、人を囲む枠。"""
        H = cv2.getPerspectiveTransform(np.float32([[0, 0], [360, 0], [360, 1000], [0, 1000]]),
                                        np.float32(self.person_quad()))
        ys, xs = np.nonzero(self.figure[1][::10, ::10])
        p = cv2.perspectiveTransform(np.float32(np.stack([xs, ys], 1)[None] * 10), H)[0]
        (l, t), (r, b) = p.min(0), p.max(0)
        return (float(max(0, l)), float(max(0, t)), float(min(SIZE[0], r)), float(min(SIZE[1], b)))

    def render(self):
        image = self.background.copy()
        items = [(depth, "face", quad, paint) for depth, quad, paint in self._faces()]
        distance = np.linalg.norm(self.camera.position - np.array([*self.person, 600]))
        items.append((distance, "person", None, None))
        for _, kind, quad, paint in sorted(items, key=lambda item: -item[0]):
            if kind == "person":
                H = cv2.getPerspectiveTransform(np.float32([[0, 0], [360, 0], [360, 1000], [0, 1000]]),
                                                np.float32(self.person_quad()))
                figure, mask = (cv2.warpPerspective(part, H, SIZE) for part in self.figure)
                image[mask > 127] = figure[mask > 127]
            elif isinstance(paint, tuple):
                if np.isfinite(quad).all():
                    cv2.fillConvexPoly(image, np.round(quad * 8).astype(np.int32), paint, cv2.LINE_AA, 3)
            else:
                side = paint.shape[0]
                H = cv2.getPerspectiveTransform(np.float32([[0, 0], [side, 0], [side, side], [0, side]]),
                                                np.float32(quad))
                warped = cv2.warpPerspective(paint, H, SIZE, flags=cv2.INTER_AREA)
                mask = cv2.warpPerspective(np.full_like(paint, 255), H, SIZE)
                image[mask > 127] = warped[mask > 127][:, None]
        noise = np.random.default_rng(int(time.monotonic() * 1000)).normal(0, 2, (SIZE[1] // 2, SIZE[0] // 2, 1))
        noise = cv2.resize(noise.astype(np.float32), SIZE)[..., None]
        return np.clip(image + noise, 0, 255).astype(np.uint8)


class SimulatedSource(Source):
    def __init__(self, world):
        super().__init__()
        self.world = world
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        last = time.monotonic()
        while self.running:
            now = time.monotonic()
            self.world.step(now - last, now)
            last = now
            self.put(self.world.render(), now)
            time.sleep(max(0.0, 0.066 - (time.monotonic() - now)))

    def info(self):
        return {"kind": "simulation"}

    def close(self):
        self.running = False
        self.thread.join(2)


class SimulatedLink(RobotLink):
    connected = True
    name = "模擬ロボット"

    def __init__(self, world):
        self.world = world

    def send(self, command):
        self.world.direction = command.direction
        self.world.until = time.monotonic() + command.valid_ms / 1000
