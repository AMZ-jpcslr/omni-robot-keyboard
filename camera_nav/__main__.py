"""python -m camera_nav で起動する。"""

import argparse
import webbrowser

from .app import App
from .people import PersonDetector
from .server import make_server
from .settings import Settings
from .sources import CaptureSource, PhoneSource


def main():
    parser = argparse.ArgumentParser(prog="python -m camera_nav", description="カメラ映像からロボットの行動を決める")
    parser.add_argument("--simulate", action="store_true", help="模擬空間で試す（カメラもロボットも不要）")
    parser.add_argument("--source", help="スマホのブラウザーの代わりに使う映像。IPカメラのURL、動画ファイル、USBカメラの番号")
    parser.add_argument("--address", help="スマホから見えるこのPCのIPアドレス（自動で合わないとき）")
    parser.add_argument("--phone-port", type=int, default=8443)
    parser.add_argument("--port", type=int, default=8080, help="操作画面のポート")
    parser.add_argument("--no-browser", action="store_true", help="操作画面を自動で開かない")
    args = parser.parse_args()
    if args.simulate and args.source:
        parser.error("--simulate と --source は同時に指定できません")

    settings, link = Settings.load(), None
    try:
        detector = PersonDetector()
        if args.simulate:
            from .simulator import SimulatedLink, SimulatedSource, World
            settings = Settings()
            settings.save = lambda: None  # 実際の部屋の設定を書き換えない
            world = World(settings)
            source, link = SimulatedSource(world), SimulatedLink(world)
        else:
            source = CaptureSource(args.source) if args.source else PhoneSource(args.phone_port, args.address)
        app = App(source, detector, settings, link)
        if args.simulate:
            w, d = settings.floor_width, settings.floor_depth
            app.corners = world.camera.project([[0, 0, 0], [w, 0, 0], [w, d, 0], [0, d, 0]]).tolist()
        server = make_server(app, args.port)
    except OSError as error:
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
