"""人の検出（YOLOX-Tiny）と、フレーム間での追跡。映像はPCの外へ送らない。"""

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

MODEL = Path(__file__).parent / "models" / "yolox_tiny.onnx"


class PersonDetector:
    def __init__(self, model=MODEL, score=0.45):
        import onnxruntime
        if not Path(model).exists():
            raise FileNotFoundError("人検出モデルがありません。setup_camera_nav.ps1 を実行してください")
        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads = 4
        self.session = onnxruntime.InferenceSession(str(model), options, providers=["CPUExecutionProvider"])
        self.input = self.session.get_inputs()[0]
        self.side = self.input.shape[2]
        self.score = score
        grids, strides = [], []
        for stride in (8, 16, 32):
            n = self.side // stride
            ys, xs = np.mgrid[:n, :n]
            grids.append(np.stack([xs, ys], axis=-1).reshape(-1, 2))
            strides.append(np.full((n * n, 1), stride))
        self.grid, self.stride = np.vstack(grids), np.vstack(strides)

    def __call__(self, frame):
        """(左, 上, 右, 下, 確からしさ) の一覧を返す。"""
        h, w = frame.shape[:2]
        scale = self.side / max(h, w)
        small = cv2.resize(frame, (round(w * scale), round(h * scale)))
        canvas = np.full((self.side, self.side, 3), 114, np.uint8)
        canvas[:small.shape[0], :small.shape[1]] = small
        out = self.session.run(None, {self.input.name: canvas.transpose(2, 0, 1)[None].astype(np.float32)})[0][0]
        scores = out[:, 4] * out[:, 5]  # クラス0が人
        keep = scores >= self.score
        center = (out[keep, :2] + self.grid[keep]) * self.stride[keep]
        size = np.exp(out[keep, 2:4]) * self.stride[keep]
        boxes = np.hstack([center - size / 2, size]) / scale
        scores = scores[keep]
        if not len(boxes):
            return []
        result = []
        for i in np.asarray(cv2.dnn.NMSBoxes(boxes.tolist(), scores.tolist(), self.score, 0.45)).ravel():
            x, y, bw, bh = boxes[i]
            result.append((max(0.0, x), max(0.0, y), min(float(w), x + bw), min(float(h), y + bh), float(scores[i])))
        return result


@dataclass
class Person:
    id: int
    box: tuple
    x: float
    y: float
    seen: float
    hits: int = 1
    cut_off: bool = False  # 足元が画面の外で、位置が不確か


def overlap(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    area = lambda r: (r[2] - r[0]) * (r[3] - r[1])
    return w * h / (area(a) + area(b) - w * h)


class PeopleTracker:
    """足元の画素を床に当てて位置を求め、重なりの大きい枠を同じ人とみなす。"""

    KEEP = 1.0  # 秒。これより長く見失ったら忘れる

    def __init__(self):
        self.people = []
        self.next_id = 1

    def update(self, boxes, camera, now):
        pairs = sorted(((overlap(p.box, b), i, j) for i, p in enumerate(self.people)
                        for j, b in enumerate(boxes)), reverse=True)
        used_people, used_boxes = set(), set()
        for score, i, j in pairs:
            if score < 0.2 or i in used_people or j in used_boxes:
                continue
            used_people.add(i)
            used_boxes.add(j)
            self._observe(self.people[i], boxes[j], camera, now)
        for j, box in enumerate(boxes):
            if j not in used_boxes:
                foot = self._foot(box, camera)
                if foot is not None:
                    self.people.append(Person(self.next_id, box[:4], *foot, now,
                                              cut_off=bool(box[3] >= camera.size[1] - 3)))
                    self.next_id += 1
        return self.known(now)

    def known(self, now):
        """続けて見えている人。一瞬だけの誤検出は含めない。"""
        self.people = [p for p in self.people if now - p.seen <= self.KEEP]
        return [p for p in self.people if p.hits >= 3]

    def _foot(self, box, camera):
        """枠の下端から足元を求める。

        見下ろすカメラでは、画面の端にいる人ほど外側へ傾いて写る。枠の中央は
        足元より外側にずれるので、その場所での鉛直線の傾きから戻す。
        """
        left, top, right, bottom = box[:4]
        center = foot_x = (left + right) / 2
        for _ in range(4):
            x, y = camera.at_height([[foot_x, bottom]])[0]
            if not np.isfinite([x, y]).all():
                return None
            low, high = camera.project([[x, y, 0], [x, y, 300]])
            rise = low[1] - high[1]
            if not np.isfinite(rise) or rise < 1:
                break
            lean = (high[0] - low[0]) / rise * (bottom - top)
            limit = (right - left) / 2
            foot_x = center - min(max(lean / 2, -limit), limit)
        x, y = camera.at_height([[foot_x, bottom]])[0]
        return (float(x), float(y)) if np.isfinite([x, y]).all() else None

    def _observe(self, person, box, camera, now):
        foot = self._foot(box, camera)
        if foot is None:
            return
        person.box = box[:4]
        person.cut_off = bool(box[3] >= camera.size[1] - 3)
        person.x += 0.4 * (foot[0] - person.x)
        person.y += 0.4 * (foot[1] - person.y)
        person.seen = now
        person.hits += 1
