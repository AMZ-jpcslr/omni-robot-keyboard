"""走行範囲を格子に分け、通れる場所と障害物を記録する。

事前の読み取りでは、走行範囲の多くを占める色を床とみなし、床が見えない場所を
障害物にする。物の陰も床が見えないので通れない場所になる。陰では車体の目印も
見失うため、安全側の扱いとしてそのまま使う。
走行中は、読み取ったときの映像から変わり、床の色でもない場所を障害物に加える。
"""

import math

import cv2
import numpy as np

FREE, OBSTACLE, UNKNOWN, NEW_OBSTACLE = range(4)
CELLS = 80  # 長辺の分割数の上限
SUB = 4     # 1マスを縦横に何点ずつ調べるか
CONFIRM = 5  # 何回続けて見えたら判定を変えるか


# 影で変わりやすい明るさは弱めに、色味は強めに比べる
WEIGHT = np.array([0.35, 1.0, 1.0], np.float32)


class SpaceMap:
    def __init__(self, camera, settings):
        self.camera = camera
        self.width, self.depth = settings.floor_width, settings.floor_depth
        self.tolerance = settings.floor_tolerance
        self.cell = max(15.0, math.ceil(max(self.width, self.depth) / CELLS))
        self.nx = max(1, int(self.width // self.cell))
        self.ny = max(1, int(self.depth // self.cell))
        step = self.cell / SUB
        xs = (np.arange(self.nx * SUB) + 0.5) * step
        ys = (np.arange(self.ny * SUB) + 0.5) * step
        gx, gy = np.meshgrid(xs, ys)
        pixels = camera.project(np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], axis=1))
        pixels = np.nan_to_num(pixels, nan=-1).reshape(self.ny * SUB, self.nx * SUB, 2).astype(np.float32)
        self.map_x, self.map_y = pixels[..., 0], pixels[..., 1]
        w, h = camera.size
        inside = (self.map_x >= 0) & (self.map_x <= w - 1) & (self.map_y >= 0) & (self.map_y <= h - 1)
        self.visible = self._cells(inside) > 0.9
        self.state = np.full((self.ny, self.nx), UNKNOWN, np.uint8)
        self.manual = np.full((self.ny, self.nx), -1, np.int8)  # 手直し。-1 は指定なし
        self.votes = np.zeros((self.ny, self.nx), np.int8)
        self.palette = None
        self.background = None  # 床を真上から見た向きに直した Lab 画像
        self.background_ok = None

    def _cells(self, values):
        return values.reshape(self.ny, SUB, self.nx, SUB).mean(axis=(1, 3))

    def _floor_view(self, image, interpolation=cv2.INTER_LINEAR):
        return cv2.remap(image, self.map_x, self.map_y, interpolation, borderMode=cv2.BORDER_REPLICATE)

    def _floor_lab(self, frame):
        """床の部分だけを取り出してから色を変換する（全画面の変換は重い）。"""
        view = self._floor_view(cv2.GaussianBlur(frame, (5, 5), 0))
        return cv2.cvtColor(view.astype(np.float32) / 255, cv2.COLOR_BGR2LAB)

    def index(self, x, y):
        i, j = int(x // self.cell), int(y // self.cell)
        return (j, i) if 0 <= i < self.nx and 0 <= j < self.ny else None

    def _masked(self, hulls):
        """車体や人に隠れている場所。"""
        mask = np.zeros((self.camera.size[1], self.camera.size[0]), np.uint8)
        for hull in hulls:
            if hull is not None:
                cv2.fillConvexPoly(mask, hull, 255)
        return self._floor_view(mask, cv2.INTER_NEAREST) > 0

    def _distance(self, view):
        distance = np.full(view.shape[:2], np.inf, np.float32)
        for color in self.palette:
            d = (view - color) * WEIGHT
            distance = np.minimum(distance, np.sqrt((d * d).sum(axis=2)))
        return distance

    def _learn_floor(self, view, usable):
        samples = view[usable].astype(np.float32)
        if len(samples) < 200:
            raise ValueError("床が十分に見えていません。人や物をどけてから読み取ってください")
        if len(samples) > 20000:
            samples = samples[np.random.default_rng(0).choice(len(samples), 20000, replace=False)]
        cv2.setRNGSeed(1)
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.5)
        _, labels, centers = cv2.kmeans(samples * WEIGHT, 6, None, criteria, 3, cv2.KMEANS_PP_CENTERS)
        counts = np.bincount(labels.ravel(), minlength=len(centers))
        main = centers[counts.argmax()]
        # 床の濃淡や模様として、最も多い色に近いまとまりも床に含める
        near = np.linalg.norm(centers - main, axis=1) < self.tolerance
        self.palette = centers[near] / WEIGHT

    def scan(self, frames, hulls=()):
        """複数フレームの中央値から地図を作る。hulls は車体と人の輪郭（画素）。"""
        frame = np.median(np.stack(frames), axis=0).astype(np.uint8) if len(frames) > 1 else frames[0]
        view = self._floor_lab(frame)
        hidden = self._masked(hulls)
        visible = np.repeat(np.repeat(self.visible, SUB, 0), SUB, 1)
        self._learn_floor(view, visible & ~hidden)
        blocked = self._cells(self._distance(view) > self.tolerance) > 0.35
        self.state = np.where(blocked, OBSTACLE, FREE).astype(np.uint8)
        covered = self._cells(hidden) > 0.1
        self.state[covered | ~self.visible] = UNKNOWN
        self._remove_specks()
        self.manual[:] = -1
        self.votes[:] = 0
        self.background = view
        self.background_ok = ~covered & self.visible
        return self

    def _remove_specks(self):
        """1〜2マスだけの誤検出を消す。ただし細い物を残すため3マス以上は消さない。"""
        count, labels, stats, _ = cv2.connectedComponentsWithStats((self.state == OBSTACLE).astype(np.uint8),
                                                                   connectivity=8)
        for i in range(1, count):
            if stats[i, cv2.CC_STAT_AREA] < 3:
                self.state[labels == i] = FREE

    def update(self, frame, hulls=()):
        """走行中の映像で、増えた障害物と見えるようになった床を反映する。"""
        if self.background is None:
            return
        view = self._floor_lab(frame)
        hidden = self._cells(self._masked(hulls)) > 0.02
        watch = self.visible & ~hidden
        reference = watch & self.background_ok & (self.state == FREE)
        if reference.sum() < 10:
            return
        difference = view - self.background
        # カメラの自動露出による全体の変化を差し引く
        pixels = np.repeat(np.repeat(reference, SUB, 0), SUB, 1)
        shift = np.median(difference[pixels], axis=0)
        not_floor = self._distance(view - shift) > self.tolerance
        d = (difference - shift) * WEIGHT
        changed = np.sqrt((d * d).sum(axis=2)) > 0.8 * self.tolerance
        floor = self._cells(not_floor) < 0.2
        added = (self._cells(not_floor & changed) > 0.35) & self.background_ok

        known = self.state != UNKNOWN
        vote = np.where(known, np.where(added, 1, -1), np.where(floor, -1, 1))
        self.votes = np.clip(self.votes + np.where(watch, vote, 0), -CONFIRM, CONFIRM).astype(np.int8)
        appeared = (self.state == FREE) & (self.votes >= CONFIRM)
        vanished = (self.state == NEW_OBSTACLE) & (self.votes <= -CONFIRM)
        revealed = ~known & watch & (self.votes <= -CONFIRM)
        self.state[appeared] = NEW_OBSTACLE
        self.state[vanished | revealed] = FREE
        if revealed.any():
            fine = np.repeat(np.repeat(revealed, SUB, 0), SUB, 1)
            self.background[fine] = (view - shift)[fine]
            self.background_ok |= revealed

    def paint(self, x, y, radius, blocked):
        """利用者の手直し。blocked は True（障害物）、False（通れる）、None（元に戻す）。"""
        cx = (np.arange(self.nx) + 0.5) * self.cell
        cy = (np.arange(self.ny) + 0.5) * self.cell
        near = np.hypot(cx[None] - x, cy[:, None] - y) <= max(radius, self.cell * 0.71)
        self.manual[near] = -1 if blocked is None else int(blocked)

    def reveal(self, x, y, radius):
        """車体が立っている場所のように、床だと分かっている範囲を通れる場所にする。"""
        cx = (np.arange(self.nx) + 0.5) * self.cell
        cy = (np.arange(self.ny) + 0.5) * self.cell
        near = np.hypot(cx[None] - x, cy[:, None] - y) <= radius
        self.state[near & (self.state == UNKNOWN)] = FREE

    def merged(self):
        """表示用。手直しを反映した状態。走行中に増えた障害物は手直しより優先する。"""
        state = np.where(self.manual == 1, OBSTACLE, np.where(self.manual == 0, FREE, self.state))
        return np.where(self.state == NEW_OBSTACLE, NEW_OBSTACLE, state).astype(np.uint8)

    def blocked(self):
        return self.merged() != FREE


class CameraWatch:
    """読み取り後にカメラが動いたかを、背景の特徴点の過半数がずれたかで調べる。"""

    WIDTH = 640
    SHIFT = 2.0  # 画素（幅640に縮めた画像）

    def __init__(self, frame, hulls=()):
        self.reference = self._small(frame)
        mask = np.full(frame.shape[:2], 255, np.uint8)
        for hull in hulls:  # 車体と人は動くので使わない
            if hull is not None:
                cv2.fillConvexPoly(mask, hull, 0)
        mask = cv2.resize(mask, self.reference.shape[::-1], interpolation=cv2.INTER_NEAREST)
        self.points = cv2.goodFeaturesToTrack(self.reference, 120, 0.02, 12, mask=mask)
        self.count = 0

    @property
    def usable(self):
        return self.points is not None and len(self.points) >= 8

    def _small(self, frame):
        h, w = frame.shape[:2]
        small = cv2.resize(frame, (self.WIDTH, round(h * self.WIDTH / w)), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).astype(np.float32)
        # 自動露出による全体の明るさの変化を打ち消す
        gray = (gray - gray.mean()) / max(gray.std(), 1) * 45 + 128
        return np.clip(gray, 0, 255).astype(np.uint8)

    def moved(self, frame):
        if not self.usable:
            return False
        now = self._small(frame)
        options = dict(winSize=(21, 21), maxLevel=3)
        there, ok1, _ = cv2.calcOpticalFlowPyrLK(self.reference, now, self.points, None, **options)
        back, ok2, _ = cv2.calcOpticalFlowPyrLK(now, self.reference, there, None, **options)
        # 往復して元の点に戻るものだけを信用する。人や車体に隠れた点はここで外れる
        good = ((ok1.ravel() == 1) & (ok2.ravel() == 1)
                & (np.linalg.norm((back - self.points).reshape(-1, 2), axis=1) < 1))
        shift = np.linalg.norm((there - self.points).reshape(-1, 2), axis=1)[good]
        changed = good.mean() < 0.15 or (len(shift) > 0 and np.mean(shift > self.SHIFT) > 0.5)
        self.count = self.count + 1 if changed else 0
        return self.count >= 3
