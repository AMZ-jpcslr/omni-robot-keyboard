"""ロボットへの指令の出口。無線通信はここに追加する。

PC からロボットへの無線は未実装。追加するときは connected を True にして
send(command) を実装した RobotLink を作り、app.App に渡す。
send は約80 msごとに呼ばれる。受け手は valid_ms を過ぎた指令で動かさず、
seq が戻った指令を捨てること（docs/tabletop-qr-requirements.md の N1、N2）。
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Command:
    session: str      # 起動ごとに変わる識別子
    seq: int
    direction: str    # keyboard_drive.V3_FRAMES のキー
    valid_ms: int = 250


class RobotLink:
    connected = False
    name = "未接続（指令は画面に表示するだけ）"

    def send(self, command):
        pass

    def close(self):
        pass
