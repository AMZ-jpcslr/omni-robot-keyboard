"""車体に貼った ArUco マーカーから、床の上の位置と向きを求める。"""

from dataclasses import dataclass
import math

import cv2
import numpy as np

DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
FRONT, LEFT, BACK, RIGHT, TOP = range(5)
MAX_ERROR_PX = 5.0


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    heading: float  # rad。0 が床の x 方向、反時計回りが正
    error: float = 0.0  # 再投影誤差（画素）
    markers: tuple = ()


def marker_corners(settings):
    """マーカーの四隅（左上、右上、右下、左下）を車体座標で返す。前が x、左が y。"""
    s = settings.marker_size / 2
    corners = {}
    for marker, angle in ((FRONT, 0), (LEFT, 90), (BACK, 180), (RIGHT, 270)):
        a = math.radians(angle)
        normal = np.array([math.cos(a), math.sin(a), 0])
        right = np.array([-math.sin(a), math.cos(a), 0])  # 正面から見た人にとっての右
        up = np.array([0, 0, 1])
        center = normal * settings.marker_side_offset + up * settings.marker_center_height
        corners[marker] = np.array([center - s * right + s * up, center + s * right + s * up,
                                    center + s * right - s * up, center - s * right - s * up])
    h = settings.marker_top_height
    corners[TOP] = np.array([[s, s, h], [s, -s, h], [-s, -s, h], [-s, s, h]], float)
    return corners


def place(body, x, y, heading):
    c, s = math.cos(heading), math.sin(heading)
    return np.stack([x + c * body[:, 0] - s * body[:, 1],
                     y + s * body[:, 0] + c * body[:, 1], body[:, 2]], axis=1)


class RobotTracker:
    def __init__(self):
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        parameters.minMarkerPerimeterRate = 0.02
        self.detector = cv2.aruco.ArucoDetector(DICTIONARY, parameters)

    def detect(self, gray):
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return {}
        found = {}
        for quad, marker in zip(corners, np.asarray(ids).ravel()):
            found.setdefault(int(marker), []).append(np.asarray(quad).reshape(4, 2))
        # 同じ番号が2つ見えたら、どちらが車体か決められないので使わない
        return {m: quads[0].astype(float) for m, quads in found.items() if m <= TOP and len(quads) == 1}

    def locate(self, gray, camera, settings):
        found = self.detect(gray)
        if not found:
            return None
        model = marker_corners(settings)
        body = np.vstack([model[m] for m in found])
        pixels = np.vstack([found[m] for m in found])
        # 各角を、その角の高さの水平面に当てて初期値を作る
        world = camera.at_height(pixels, body[:, 2])
        valid = np.isfinite(world).all(axis=1)
        if valid.sum() < 3:
            return None
        a, b = body[valid, :2], world[valid]
        a0, b0 = a - a.mean(0), b - b.mean(0)
        heading = math.atan2(np.sum(a0[:, 0] * b0[:, 1] - a0[:, 1] * b0[:, 0]), np.sum(a0 * b0))
        c, s = math.cos(heading), math.sin(heading)
        x, y = b.mean(0) - np.array([[c, -s], [s, c]]) @ a.mean(0)
        state = np.array([x, y, heading])

        def residual(v):
            return (camera.project(place(body, *v)) - pixels).ravel()

        r = residual(state)
        if not np.isfinite(r).all():
            return None
        for _ in range(8):
            J = np.stack([(residual(state + d) - r) / d.sum() for d in np.diag([1.0, 1.0, 1e-3])], axis=1)
            if not np.isfinite(J).all():
                return None
            step = np.linalg.lstsq(J, -r, rcond=None)[0]
            candidate = residual(state + step)
            if not np.isfinite(candidate).all() or candidate @ candidate >= r @ r:
                break
            state, r = state + step, candidate
        error = math.sqrt(np.mean(r ** 2) * 2)
        if error > MAX_ERROR_PX:
            return None
        return Pose(float(state[0]), float(state[1]),
                    float((state[2] + math.pi) % (2 * math.pi) - math.pi), error, tuple(sorted(found)))
