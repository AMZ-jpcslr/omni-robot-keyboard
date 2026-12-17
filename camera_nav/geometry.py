"""カメラ画像と床の座標の変換。

床の座標は手前左の角が原点で、x が右、y が奥、z が上（mm）。
床の4点から焦点距離とカメラの位置まで求めるので、床から浮いた車体の目印も
高さを考慮して位置を計算できる。レンズの歪みは扱わない。
"""

import math

import cv2
import numpy as np


class CalibrationError(ValueError):
    pass


class FloorCamera:
    def __init__(self, K, rvec, tvec, size, error=0.0):
        self.K = np.asarray(K, float)
        self.rvec = np.asarray(rvec, float).reshape(3, 1)
        self.tvec = np.asarray(tvec, float).reshape(3, 1)
        self.size = tuple(size)
        self.error = float(error)
        self.R = cv2.Rodrigues(self.rvec)[0]
        self.P = self.K @ np.hstack([self.R, self.tvec])
        self.position = (-self.R.T @ self.tvec).ravel()
        self._rays = self.R.T @ np.linalg.inv(self.K)

    @classmethod
    def from_floor(cls, image_points, width, depth, size):
        """画像上の4点（手前左、手前右、奥右、奥左の順）から求める。"""
        image = np.asarray(image_points, float).reshape(4, 2)
        signs = [np.cross(np.append(image[(i + 1) % 4] - image[i], 0),
                          np.append(image[(i + 2) % 4] - image[(i + 1) % 4], 0))[2] for i in range(4)]
        if not (all(s < -1 for s in signs)):
            raise CalibrationError("四隅は、手前左 → 手前右 → 奥右 → 奥左 の順に指定してください")
        world = np.array([[0, 0, 0], [width, 0, 0], [width, depth, 0], [0, depth, 0]], float)
        longest = max(size)
        typical = 0.8 * longest  # スマホの標準カメラで動画を撮るときの目安
        best = None
        for ratio in np.geomspace(0.45, 2.2, 90):
            focal = ratio * typical
            K = np.array([[focal, 0, size[0] / 2], [0, focal, size[1] / 2], [0, 0, 1]], float)
            try:
                _, rvecs, tvecs, _ = cv2.solvePnPGeneric(world, image, K, None, flags=cv2.SOLVEPNP_IPPE)
            except cv2.error:
                continue
            for rvec, tvec in zip(rvecs, tvecs):
                rvec, tvec = cv2.solvePnPRefineLM(world, image, K, None, rvec, tvec)
                camera = cls(K, rvec, tvec, size)
                if camera.position[2] <= 0 or np.any((camera.R @ world.T + camera.tvec)[2] <= 0):
                    continue
                rms = math.sqrt(np.mean(np.sum((camera.project(world) - image) ** 2, axis=1)))
                # 指定のずれを2画素程度と見込み、極端な焦点距離を避ける
                cost = (rms / 2) ** 2 + (math.log(ratio) / 0.35) ** 2
                if best is None or cost < best[0]:
                    camera.error = rms
                    best = cost, camera
        if best is None:
            raise CalibrationError("四隅の位置からカメラの向きを計算できません")
        if best[1].error > 0.015 * longest:
            raise CalibrationError("四隅の位置と縦横の長さが合いません。実測値と指定した点を確認してください")
        return best[1]

    def project(self, points):
        """床座標 (N,3) → 画素 (N,2)。カメラの後ろ側は nan。"""
        points = np.asarray(points, float).reshape(-1, 3)
        p = self.P @ np.hstack([points, np.ones((len(points), 1))]).T
        z = np.where(p[2] > 1e-6, p[2], np.nan)
        return (p[:2] / z).T

    def at_height(self, pixels, height=0.0):
        """画素 (N,2) を高さ height の水平面に当てた床座標 (N,2)。当たらなければ nan。"""
        pixels = np.asarray(pixels, float).reshape(-1, 2)
        rays = self._rays @ np.hstack([pixels, np.ones((len(pixels), 1))]).T
        heights = np.broadcast_to(np.asarray(height, float), (len(pixels),))
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (heights - self.position[2]) / rays[2]
        t = np.where((t > 0) & np.isfinite(t), t, np.nan)
        return (self.position[:2, None] + t * rays[:2]).T

    def silhouette(self, x, y, radius, height):
        """床に立つ円柱が画像で占める範囲（凸多角形）。"""
        a = np.linspace(0, 2 * math.pi, 16, endpoint=False)
        ring = np.stack([x + radius * np.cos(a), y + radius * np.sin(a)], axis=1)
        points = np.vstack([np.hstack([ring, np.full((16, 1), z)]) for z in (0, height)])
        pixels = self.project(points)
        pixels = pixels[np.isfinite(pixels).all(axis=1)]
        if len(pixels) < 3:
            return None
        limit = 4 * max(self.size)
        return cv2.convexHull(np.clip(pixels, -limit, limit).astype(np.float32)).astype(np.int32)


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi
