"""認識結果から、ロボットへの移動指令を1つずつ決める。"""

from dataclasses import dataclass
import math

from .geometry import wrap
from .planner import Planner

# 既存機の8方向。名前は keyboard_drive.py の指令と同じ。角度は車体の前が0、左が正
DIRECTIONS = {"forward": 0, "front_left": 45, "left": 90, "rear_left": 135,
              "backward": 180, "rear_right": -135, "right": -90, "front_right": -45}
DIRECTIONS = {name: math.radians(angle) for name, angle in DIRECTIONS.items()}
COMMANDS = ("stop", *DIRECTIONS, "turn_left", "turn_right")


@dataclass
class View:
    """ある時刻の認識結果。"""
    time: float
    pose: object = None
    pose_time: float = -math.inf
    people: tuple = ()
    space: object = None
    fault: str = ""


class Navigator:
    FRESH = 0.35       # 秒。これより古い映像や位置では動かさない
    GIVE_UP = 2.0      # 秒。止まる原因がこの時間続いたら、再開操作まで停止する
    REPLAN = 0.3
    STUCK = 8.0        # 秒。指令しても進まないときに打ち切る
    ARRIVE = 60.0      # mm
    FACE = math.radians(8)
    FACE_START = math.radians(12)

    def __init__(self, settings):
        self.settings = settings
        self.state = "idle"  # idle / moving / facing / arrived / stopped
        self.message = "待機中"
        self.command = "stop"
        self.target_id = None   # 利用者が選んだ人。None なら最寄りの人
        self.active_id = None
        self.plan = None
        self.planner = None
        self._reset(0)

    def _reset(self, now):
        self.planned = -math.inf
        self.trouble = None
        self.progress = None

    @property
    def running(self):
        return self.state in ("moving", "facing")

    def ready(self, view, now):
        """発進できない理由。なければ空文字。"""
        if view is None or now - view.time > self.FRESH:
            return "カメラの映像が届いていません"
        if view.fault:
            return view.fault
        if view.space is None:
            return "空間の読み取りが済んでいません"
        if view.pose is None or now - view.pose_time > self.FRESH:
            return "ロボットの目印が見えません"
        if self._choose(view) is None:
            return "選んだ人が見えません" if self.target_id is not None else "人が見つかりません"
        return ""

    def start(self, view, now):
        self.active_id = None
        reason = self.ready(view, now)
        if reason:
            return reason
        self._reset(now)
        self.state, self.message = "moving", "人へ向かっています"
        return ""

    def stop(self, message="操作で停止しました"):
        self.state, self.message, self.command = "stopped", message, "stop"
        self.plan = None

    def _choose(self, view):
        people = {p.id: p for p in view.people}
        if self.target_id is not None:
            return people.get(self.target_id)
        if self.active_id is not None:  # 走行中に行き先の人を勝手に変えない
            return people.get(self.active_id)
        if not people or view.pose is None:
            return None
        return min(people.values(), key=lambda p: math.hypot(p.x - view.pose.x, p.y - view.pose.y))

    def tick(self, view, now, link_connected=True):
        if not self.running:
            self.command = "stop"
            return self.command
        self.command = self._decide(view, now)
        if self.running:
            self._watch_progress(view, now, link_connected)
        return self.command

    def _pause(self, reason, now):
        """一時的に止める。長く続いたら再開操作を待つ。"""
        if self.trouble is None:
            self.trouble = now
        self.message = reason
        if now - self.trouble >= self.GIVE_UP:
            self.stop(reason)
        return "stop"

    def _decide(self, view, now):
        if view is not None and view.fault:
            self.stop(view.fault)
            return "stop"
        reason = self.ready(view, now)
        if reason:
            return self._pause(reason, now)
        person, pose = self._choose(view), view.pose
        self.active_id = person.id
        others = [(p.x, p.y) for p in view.people]
        # 安全の判定は毎回、重い経路計算は一定間隔で行う
        self.planner = Planner(view.space, (pose.x, pose.y), self.settings.robot_radius,
                               self.settings.margin, others)
        if self.state == "facing":
            return self._face(person, pose)
        if now - self.planned >= self.REPLAN or self.plan is None:
            self.plan = self.planner.to_person((person.x, person.y), self.settings.standoff)
            self.planned = now
        if self.plan is None:
            return self._pause("通れる道がありません", now)
        if math.dist((pose.x, pose.y), self.plan.path[-1]) <= max(self.ARRIVE, 0.75 * view.space.cell):
            self.state = "facing"
            self.trouble = None
            return self._face(person, pose)
        command = self._move(pose)
        if command is None:
            self.planned = -math.inf
            return self._pause("障害物が近く、進める向きがありません", now)
        self.trouble = None
        self.message = "人へ向かっています"
        return command

    def _move(self, pose):
        target = self.planner.aim(self.plan, 600)
        dx, dy = target[0] - pose.x, target[1] - pose.y
        bearing = wrap(math.atan2(dy, dx) - pose.heading)
        cell = self.planner.space.cell
        step = min(150.0, max(math.hypot(dx, dy), cell))

        def error(name):
            e = abs(wrap(DIRECTIONS[name] - bearing))
            # 境目で向きが細かく入れ替わらないよう、今の指令を少し優先する
            return e - math.radians(8) if name == self.command else e

        near = [n for n in sorted(DIRECTIONS, key=error)
                if abs(wrap(DIRECTIONS[n] - bearing)) <= math.radians(70)]
        # 狭い通路では8方向が経路とぴったり合わないので、短い移動に分けて確かめる
        for length in (step, max(step / 2, cell), cell):
            for name in near:
                world = DIRECTIONS[name] + pose.heading
                if self.planner.can_step(length * math.cos(world), length * math.sin(world)):
                    return name
        return None

    def _face(self, person, pose):
        error = wrap(math.atan2(person.y - pose.y, person.x - pose.x) - pose.heading)
        turning = self.command in ("turn_left", "turn_right")
        if abs(error) <= (self.FACE if turning else self.FACE_START):
            limited = self.plan is not None and self.plan.limited
            self.state = "arrived"
            self.message = "行ける範囲で最も近い場所に着きました" if limited else "人の前に着きました"
            return "stop"
        self.message = "人の方を向いています"
        return "turn_left" if error > 0 else "turn_right"

    def _watch_progress(self, view, now, link_connected):
        if self.command == "stop" or not link_connected or view.pose is None:
            self.progress = None
            return
        pose = view.pose
        if self.progress is None:
            self.progress = now, pose
            return
        since, old = self.progress
        if (math.hypot(pose.x - old.x, pose.y - old.y) > 30
                or abs(wrap(pose.heading - old.heading)) > math.radians(5)):
            self.progress = now, pose
        elif now - since > self.STUCK:
            self.stop("指令しても車体が動きません")
