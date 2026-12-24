"""格子地図の上で、人の手前まで障害物をよける経路を求める。"""

from dataclasses import dataclass
import heapq
import math

import cv2
import numpy as np

PERSON_RADIUS = 250  # 人が床で占めるとみなす半径（mm）


@dataclass
class Plan:
    path: list          # 床座標の点の列。先頭が現在地、末尾が停止位置
    length: float       # mm
    gap: float          # 停止位置から人までの距離
    limited: bool       # 指定した距離まで近づけず、行ける範囲で最も近い場所にした


class Planner:
    """1回分の地図。robot は現在の車体中心。"""

    def __init__(self, space, robot, radius, margin, people=(), *, edge_buffer=0.0):
        self.space = space
        self.edge_buffer = edge_buffer
        cell = space.cell
        blocked = space.blocked().copy()
        cx = (np.arange(space.nx) + 0.5) * cell
        cy = (np.arange(space.ny) + 0.5) * cell
        for x, y in people:
            blocked |= np.hypot(cx[None] - x, cy[:, None] - y) <= PERSON_RADIUS
        self.solid = blocked
        # 範囲の外も障害物として扱い、机の端から離れて走る
        padded = np.pad(~blocked, 1).astype(np.uint8)
        distance = cv2.distanceTransform(padded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1]
        self.clearance = np.maximum(0, distance - 0.5) * cell
        if edge_buffer:
            # 格子上の目標点にも車体制御と同じ境界条件を使う。
            edge_x = np.minimum(cx, space.nx * cell - cx)
            edge_y = np.minimum(cy, space.ny * cell - cy)
            edge = np.minimum(edge_x[None], edge_y[:, None])
            self.clearance = np.minimum(self.clearance, edge - edge_buffer)
        self.need = radius + margin
        self.passable = self.clearance >= self.need
        # 余裕の内側から始まったときは、障害物から離れる向きだけ許す
        self.start = space.index(*robot)
        self.robot = robot
        self.escaping = self.start is not None and not self.passable[self.start]

    def center(self, j, i):
        return ((i + 0.5) * self.space.cell, (j + 0.5) * self.space.cell)

    def safe(self, x, y):
        k = self.space.index(x, y)
        return k is not None and bool(self.passable[k])

    def clear_line(self, a, b):
        n = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.space.cell / 2)))
        return all(self.safe(a[0] + (b[0] - a[0]) * t / n, a[1] + (b[1] - a[1]) * t / n)
                   for t in range(1, n + 1))

    def can_step(self, dx, dy):
        """現在地から (dx, dy) だけ動いてよいか。"""
        x, y = self.robot
        if not self.escaping:
            return self.clear_line(self.robot, (x + dx, y + dy))
        here = self.clearance[self.start]
        last = here
        for t in (0.5, 1.0):
            k = self.space.index(x + dx * t, y + dy * t)
            if k is None or self.solid[k] or self.clearance[k] < last:
                return False
            last = self.clearance[k]
        return last > here

    def _escape(self, toward=None):
        """余裕のある最寄りのマスまで、離れる向きに登る道。"""
        route, here = [self.start], self.start
        while not self.passable[here]:
            j, i = here
            options = [(self.clearance[b, a], (b, a)) for b in range(max(0, j - 1), min(self.space.ny, j + 2))
                       for a in range(max(0, i - 1), min(self.space.nx, i + 2)) if not self.solid[b, a]]
            if not options:
                return None
            # 同じだけ余裕が増える場合は目標に近い方へ抜ける。
            # 格子の境目で測位が揺れても反対向きの旋回を繰り返しにくくする。
            if toward is None:
                best, cell = max(options)
            else:
                best, cell = max(options, key=lambda item: (
                    item[0], -math.dist(self.center(*item[1]), toward)))
            if best <= self.clearance[here]:
                return None
            route.append(cell)
            here = cell
        return route

    def to_person(self, person, standoff):
        """人から standoff 離れた場所への経路。行けなければ None。"""
        if self.start is None or self.solid[self.start]:
            return None
        escape = self._escape(person if self.edge_buffer else None)
        if escape is None:
            return None
        origin = escape[-1]
        ny, nx = self.passable.shape
        cost = np.full((ny, nx), np.inf)
        parent = {}
        cost[origin] = 0
        queue = [(0.0, origin)]
        # 障害物の近くは割高にして、通れるなら広い方を選ぶ
        price = (1 + np.clip(1 - (self.clearance - self.need) / max(self.need, 1), 0, 1)).tolist()
        passable = self.passable.tolist()
        steps = [(dj, di, math.hypot(dj, di)) for dj in (-1, 0, 1) for di in (-1, 0, 1) if dj or di]
        best = cost.tolist()
        while queue:
            c, (j, i) = heapq.heappop(queue)
            if c > best[j][i]:
                continue
            for dj, di, length in steps:
                b, a = j + dj, i + di
                if not (0 <= b < ny and 0 <= a < nx) or not passable[b][a]:
                    continue
                if dj and di and not (passable[j][a] and passable[b][i]):
                    continue
                new = c + length * price[b][a]
                if new < best[b][a]:
                    best[b][a] = new
                    parent[(b, a)] = (j, i)
                    heapq.heappush(queue, (new, (b, a)))
        cost = np.array(best)
        cell = self.space.cell
        cx = (np.arange(nx) + 0.5) * cell
        cy = (np.arange(ny) + 0.5) * cell
        gap = np.hypot(cx[None] - person[0], cy[:, None] - person[1])
        # 指定距離より近い場所は避ける。1マス分遠いだけなら、距離を合わせる回り込みはしない
        score = np.where(gap >= standoff, np.maximum(0, gap - standoff - cell), 3 * (standoff - gap)) + 0.05 * cost * cell
        score[~np.isfinite(cost)] = np.inf
        goal = tuple(int(v) for v in np.unravel_index(np.argmin(score), score.shape))
        cells = [goal]
        while cells[-1] != origin:
            cells.append(parent[cells[-1]])
        cells.reverse()
        path = [self.robot] + [self.center(*k) for k in escape[1:]] + [self.center(*k) for k in cells[1:]]
        length = sum(math.dist(p, q) for p, q in zip(path, path[1:]))
        final = float(gap[goal])
        return Plan(path, length, final, final > standoff + max(2 * cell, 100))

    def aim(self, plan, ahead):
        """経路の先のうち、まっすぐ安全に向かえる最も遠い点。"""
        target, travelled = plan.path[min(1, len(plan.path) - 1)], 0.0
        if self.escaping:
            return target
        for previous, point in zip(plan.path, plan.path[1:]):
            travelled += math.dist(previous, point)
            if travelled > ahead or not self.clear_line(self.robot, point):
                break
            target = point
        return target
