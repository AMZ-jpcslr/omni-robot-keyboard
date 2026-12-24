"""指令の出口。既定は表示のみ。実機には wireless.PicoLink を使う。"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Command:
    session: str      # 起動ごとに変わる識別子
    seq: int
    direction: str    # keyboard_drive.V3_FRAMES のキー
    valid_ms: int = 250


class RobotLink:
    physical = False
    connected = False
    name = "未接続（指令は画面に表示するだけ）"

    def send(self, command):
        pass

    def close(self):
        pass
