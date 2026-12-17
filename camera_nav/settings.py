"""設定値。画面で変えた値は .local/settings.json に保存する。長さの単位はすべて mm。"""

from dataclasses import asdict, dataclass, fields
import json
from pathlib import Path

LOCAL = Path(__file__).parent / ".local"

# 画面から変更できる項目と許容範囲
LIMITS = {
    "floor_width": (300, 20000), "floor_depth": (300, 20000),
    "robot_radius": (30, 1000), "margin": (0, 1000), "standoff": (100, 3000),
    "marker_size": (20, 400), "marker_center_height": (10, 1500),
    "marker_side_offset": (10, 1000), "marker_top_height": (10, 2000),
    "robot_height": (20, 2000), "floor_tolerance": (3, 60),
}


@dataclass
class Settings:
    # 走行範囲（床や机の上で実測した長方形）
    floor_width: float = 2400
    floor_depth: float = 1800
    # 車体。radius は車輪・センサー・スマホ台の張り出しを含む最大半径
    robot_radius: float = 170
    robot_height: float = 180
    margin: float = 80
    # 人の中心からどれだけ手前で止まるか
    standoff: float = 500
    # 車体に貼る目印（ArUco 4x4_50 の ID 0=前 1=左 2=後ろ 3=右 4=上）
    marker_size: float = 80
    marker_center_height: float = 110
    marker_side_offset: float = 60
    marker_top_height: float = 160
    # 床の色とみなす幅。大きくすると障害物が減り、小さくすると増える
    floor_tolerance: float = 12

    def update(self, values):
        changed = {}
        for key, value in values.items():
            if key not in LIMITS:
                raise ValueError(f"変更できない項目です: {key}")
            low, high = LIMITS[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
                raise ValueError(f"{key} は {low}〜{high} の数値で指定してください")
            changed[key] = float(value)
        for key, value in changed.items():
            setattr(self, key, value)

    def save(self, path=LOCAL / "settings.json"):
        path.parent.mkdir(exist_ok=True)
        path.write_text(json.dumps(asdict(self), indent=2), encoding="utf-8")

    @classmethod
    def load(cls, path=LOCAL / "settings.json"):
        settings = cls()
        if path.exists():
            data = json.loads(path.read_text(encoding="utf-8"))
            names = {f.name for f in fields(cls)}
            settings.update({k: v for k, v in data.items() if k in names})
        return settings
