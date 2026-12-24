"""python -m camera_nav で起動する。"""

import argparse
import ipaddress
from pathlib import Path
import webbrowser

from .app import App
from .people import PersonDetector
from .server import make_server
from .settings import Settings
from .sources import CaptureSource, PhoneSource


def main():
    parser = argparse.ArgumentParser(prog="python -m camera_nav", description="カメラ映像からロボットの行動を決める")
    parser.add_argument("--simulate", action="store_true", help="模擬空間で試す（カメラもロボットも不要）")
    parser.add_argument("--two-wheel", action="store_true", help="2輪向けの旋回と前進で誘導する")
    parser.add_argument("--pico", type=ipaddress.IPv4Address, help="実機のPicoのIPv4アドレス")
    parser.add_argument("--pwm", type=int, default=90, help="実機モーター出力（1〜160）")
    parser.add_argument("--wheel-test", action="store_true", help="車輪を浮かせた方向確認専用。自律走行不可")
    parser.add_argument("--source", help="スマホのブラウザーの代わりに使う映像。IPカメラのURL、動画ファイル、USBカメラの番号")
    parser.add_argument("--address", help="スマホから見えるこのPCのIPアドレス（自動で合わないとき）")
    parser.add_argument("--phone-port", type=int, default=8443)
    parser.add_argument("--port", type=int, default=8080, help="操作画面のポート")
    parser.add_argument("--no-browser", action="store_true", help="操作画面を自動で開かない")
    args = parser.parse_args()
    if args.simulate and args.source:
        parser.error("--simulate と --source は同時に指定できません")
    if args.wheel_test and not args.pico:
        parser.error("--wheel-test には --pico が必要です")
    if args.pico and (args.simulate or (args.source is not None and not args.source.isdecimal())):
        parser.error("実機にはスマホのライブ映像またはUSBカメラ番号を指定してください")

    settings, link = Settings.load(), None
    try:
        detector = None if args.wheel_test else PersonDetector()
        if args.pico:
            from .wireless import PicoLink
            keyfile = Path(__file__).resolve().parents[1] / "wireless/.local/key.hex"
            link = PicoLink(str(args.pico), bytes.fromhex(keyfile.read_text().strip()), args.pwm)
            if not args.address:
                args.address = link.sock.getsockname()[0]
        if args.simulate:
            from .simulator import SimulatedLink, SimulatedSource, World
            settings = Settings()
            settings.save = lambda: None  # 実際の部屋の設定を書き換えない
            world = World(settings)
            source, link = SimulatedSource(world), SimulatedLink(world)
        elif args.wheel_test:
            from .sources import Source
            source = Source()
        else:
            source = CaptureSource(args.source) if args.source else PhoneSource(args.phone_port, args.address)
        app = App(source, detector, settings, link, two_wheel=args.two_wheel, wheel_test=args.wheel_test)
        if args.simulate:
            w, d = settings.floor_width, settings.floor_depth
            app.corners = world.camera.project([[0, 0, 0], [w, 0, 0], [w, d, 0], [0, d, 0]]).tolist()
        server = make_server(app, args.port)
    except (OSError, ValueError) as error:
        if link is not None:
            link.close()
        parser.exit(1, f"起動できません: {error}\n")
    app.start_threads()
    url = f"http://127.0.0.1:{args.port}/"
    print(f"操作画面 {url}（終了は Ctrl+C）", flush=True)
    if source.info().get("url"):
        print("スマホで開くページは操作画面のQRコードから開けます", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.close()


if __name__ == "__main__":
    main()
