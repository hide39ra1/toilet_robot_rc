#!/usr/bin/env python3
"""Local browser controls for editing an indoor map and selecting Nav2 goals."""

import argparse
import base64
import binascii
from contextlib import ExitStack
from heapq import heappop, heappush
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import RLock

import yaml

from map_store import STATIONS, MapStore


LIDAR = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
ESP32 = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF9123336-if00"
WEB = Path(__file__).with_name("web")
FILES = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
         "/styles.css": ("styles.css", "text/css")}


def preview_route(store, start, end):
    """A grid route for checking edits in preview mode."""
    def remaining(point):
        return abs(point[0] - end[0]) + abs(point[1] - end[1])

    queue = [(remaining(start), 0, start)]
    parents, steps = {}, {start: 0}
    while queue:
        _, distance, point = heappop(queue)
        if distance != steps[point]:
            continue
        if point == end:
            route = [point]
            while point in parents:
                point = parents[point]
                route.append(point)
            return [{"column": x + 0.5, "row": y + 0.5} for x, y in reversed(route)]
        if len(steps) >= 150_000:
            raise ValueError("試作用の経路検索が上限に達しました")
        x, y = point
        for candidate in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if store.is_free(*candidate) and distance + 1 < steps.get(candidate, math.inf):
                parents[candidate] = point
                steps[candidate] = distance + 1
                heappush(queue, (remaining(candidate) + distance + 1, distance + 1, candidate))
    raise ValueError("ステーションから地点まで、通行可能な経路がありません")


class Application:
    def __init__(self, store):
        self.store = store
        self.lock = RLock()
        self.live = None
        self.live_revision = store.revision
        self.preview = {"state": "プレビュー", "detail": "", "path": [], "goal": None}

    def status(self):
        with self.lock:
            state = self.live.snapshot() if self.live else dict(self.preview)
            state["live"] = self.live is not None
            state["map_pending"] = self.live is not None and self.store.revision != self.live_revision
            if self.live:
                if state["robot"]:
                    state["robot"] = self.store.cell_pose(*state["robot"])
                state["path"] = [self.store.cell_pose(x, y, 0) for x, y in state["path"]]
            if state["map_pending"]:
                state["detail"] = "保存した地図を実機に反映するにはナビゲーションを再起動してください"
            return state

    def change(self, endpoint, data):
        with self.lock:
            if endpoint == "/api/stop":
                if self.live:
                    self.live.submit("stop")
                else:
                    self.preview = {"state": "停止", "detail": "", "path": [], "goal": None}
                return

            if endpoint in ("/api/map", "/api/station"):
                if self.live and self.live.snapshot()["busy"]:
                    raise ValueError("停止してから地図または地点を保存してください")
                if data.get("revision") != self.store.revision:
                    raise ValueError("地図が更新されています。画面を再読み込みしてください")
                if endpoint == "/api/map":
                    cells = base64.b64decode(data["cells"], validate=True)
                    self.store.save_map(cells)
                else:
                    self.store.save_goal(data["name"], data["column"], data["row"], data["heading"])
                if not self.live:
                    self.preview = {"state": "保存済み", "detail": "", "path": [], "goal": None}
                return

            name = "station" if endpoint == "/api/initial" else data["name"]
            if name not in STATIONS:
                raise ValueError("ステーション・地点A・地点Bを選んでください")
            pose = self.store.pose(name)
            if self.live:
                if self.store.revision != self.live_revision:
                    raise ValueError("編集した地図を使うためナビゲーションを再起動してください")
                self.live.submit("initial" if endpoint == "/api/initial" else "go", name, pose)
            elif endpoint == "/api/initial":
                self.preview = {"state": "プレビュー", "detail": "ステーションを出発位置に設定しました",
                                "path": [], "goal": None}
            else:
                self.store.pose("station")
                start, end = (self.store.goals[key] for key in ("station", name))
                route = preview_route(self.store, (start["column"], start["row"]), (end["column"], end["row"]))
                self.preview = {"state": "経路プレビュー", "detail": "編集済み地図に対する試験経路",
                                "path": route, "goal": name}


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, content, mime="application/json"):
        self.send_response(status)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(content)

    def json_reply(self, status, obj):
        self.reply(status, json.dumps(obj, ensure_ascii=False).encode())

    def local_host(self):
        return self.headers.get("Host") in self.server.local_hosts

    def do_GET(self):
        if not self.local_host():
            return self.json_reply(403, {"error": "ローカル接続を使ってください"})
        app = self.server.app
        if self.path == "/api/map":
            with app.lock:
                return self.json_reply(200, app.store.snapshot())
        if self.path == "/api/status":
            if app.live and self.headers.get("X-Navigation-Operator") == "1":
                app.live.browser_heartbeat()
            return self.json_reply(200, app.status())
        if self.path in FILES:
            name, mime = FILES[self.path]
            return self.reply(200, (WEB / name).read_bytes(), mime)
        return self.json_reply(404, {"error": "ページが見つかりません"})

    def do_POST(self):
        host = self.headers.get("Host")
        if not self.local_host() or self.headers.get("Origin") != f"http://{host}":
            return self.json_reply(403, {"error": "この操作は起動した画面から行ってください"})
        if self.path not in ("/api/map", "/api/station", "/api/initial", "/api/go", "/api/stop"):
            return self.json_reply(404, {"error": "操作が見つかりません"})
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if self.headers.get_content_type() != "application/json" or not 0 < size < 3_000_000:
                raise ValueError("リクエストの形式または大きさが不正です")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError("リクエストの形式が不正です")
            self.server.app.change(self.path, data)
            return self.json_reply(200, {"ok": True})
        except (ValueError, KeyError, TypeError, binascii.Error) as error:
            return self.json_reply(409, {"error": str(error)})
        except OSError as error:
            return self.json_reply(500, {"error": f"ファイル操作に失敗しました ({error.strerror})"})

    def log_message(self, *_):
        pass


def demo_map(directory):
    width, height = 140, 100
    data = bytearray([0] * (width * height))
    for row in range(8, 92):
        for col in range(8, 132):
            divider = 66 <= col <= 69 and (row < 42 or row > 62)
            box = 96 <= col <= 112 and 54 <= row <= 69
            data[row * width + col] = 0 if divider or box else 254
    (directory / "demo.pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode() + data)
    config = directory / "demo.yaml"
    config.write_text("image: demo.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n"
                      "occupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n", encoding="utf-8")
    return config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    maps = parser.add_mutually_exclusive_group(required=True)
    maps.add_argument("--map", type=Path, help="ROS map.yaml from the mapper")
    maps.add_argument("--demo", action="store_true", help="sample map for editor and buttons")
    parser.add_argument("--data", type=Path, default=Path.home() / ".toilet-robot-navigation")
    parser.add_argument("--port", type=int, default=8787)
    parser.add_argument("--live", action="store_true", help="start Nav2 and enable the ESP32 link")
    parser.add_argument("--lidar", default=LIDAR)
    parser.add_argument("--serial", default=ESP32)
    parser.add_argument("--length", type=float, help="vehicle length including protrusions (m)")
    parser.add_argument("--width", type=float, help="vehicle width including protrusions (m)")
    parser.add_argument("--max-forward", type=float, help="forward speed measured at 80%% PWM (m/s)")
    parser.add_argument("--max-sideways", type=float, help="sideways speed measured at 80%% PWM (m/s)")
    parser.add_argument("--max-turn", type=float, help="angular speed measured at 80%% PWM (rad/s)")
    parser.add_argument("--stop-margin", type=float, help="clearance beyond the footprint, including stopping distance (m)")
    parser.add_argument("--min-pwm", type=float, default=0.0, help="optional measured minimum drive PWM, 0 to 0.8")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port は1〜65535を指定してください")
    if not 0 <= args.min_pwm <= 0.80:
        parser.error("--min-pwm は0〜0.8を指定してください")
    if args.live:
        physical = (args.length, args.width, args.max_forward, args.max_sideways, args.max_turn, args.stop_margin)
        if args.demo or any(v is None or not math.isfinite(v) or v <= 0 for v in physical):
            parser.error("--live には実際の地図と --length --width --max-forward --max-sideways --max-turn --stop-margin の実測値が必要です")
        if Path(args.lidar).resolve() == Path(args.serial).resolve():
            parser.error("LiDARとESP32には別のUSBポートを指定してください")
    try:
        with ExitStack() as cleanup:
            source = args.map
            if args.demo:
                directory = Path(cleanup.enter_context(TemporaryDirectory(prefix="rover-demo-")))
                source = demo_map(directory)
            store = MapStore(source, args.data)
            if args.demo and not store.goals:
                for name, column, row in (("station", 25, 73), ("a", 38, 27), ("b", 107, 27)):
                    store.save_goal(name, column, row, 0)
            app = Application(store)
            server = cleanup.enter_context(ThreadingHTTPServer(("127.0.0.1", args.port), Handler))
            server.local_hosts = {f"127.0.0.1:{args.port}", f"localhost:{args.port}"}
            server.app = app
            if args.live:
                from live import LiveNavigation
                app.live = cleanup.enter_context(LiveNavigation(args, store.map_path))
            print(f"http://127.0.0.1:{args.port}  編集済み地図: {store.map_path}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        return 0
    except (ImportError, OSError, KeyError, ValueError, RuntimeError, yaml.YAMLError) as error:
        parser.exit(1, f"{error}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
