"""PC側の通信鍵とPico用の設定をローカルにだけ生成する。"""

from getpass import getpass
from pathlib import Path
import secrets

folder = Path(__file__).resolve().parent / ".local"
folder.mkdir(exist_ok=True)
path = folder / "config.py"
if path.exists():
    raise SystemExit("設定済みです。鍵を更新する場合は既存のconfig.pyを退避してください。")
ap = input("Pico自身をアクセスポイントにしますか？ [y/N] ").lower() == "y"
ssid = input("Wi-Fi SSID: ").strip()
password = getpass("Wi-Fiパスワード（12〜63文字）: ")
if not ssid or not 12 <= len(password) <= 63:
    raise SystemExit("SSIDまたはパスワードの長さを確認してください")
key = secrets.token_hex(32)
path.write_text(f"CREATE_AP = {ap}\nSSID = {ssid!r}\nPASSWORD = {password!r}\nKEY_HEX = {key!r}\n",
                encoding="utf-8")
(folder / "key.hex").write_text(key, encoding="ascii")
print("Picoにコピーする設定ファイル:", path)
