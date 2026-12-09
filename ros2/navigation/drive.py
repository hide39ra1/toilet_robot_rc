#!/usr/bin/env python3
"""Follow saved destinations using an edited map and a local browser."""

import argparse
from contextlib import ExitStack
from heapq import heappop, heappush
import math
from pathlib import Path
from threading import RLock

import yaml

from map_store import STATIONS, MapStore, lock_map
from server import make_server


LIDAR = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
ESP32 = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF9123336-if00"


def preview_route(store, start, end):
    """A grid route for checking the saved map in preview mode."""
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


class DriveControls:
    actions = frozenset(("/api/initial", "/api/go", "/api/stop"))

    def __init__(self, store):
        self.store = store
        self.lock = RLock()
        self.live = None
        self.preview = {"state": "プレビュー", "detail": "", "path": [], "goal": None}

    def status(self, operator=False):
        with self.lock:
            if self.live and operator:
                self.live.browser_heartbeat()
            state = self.live.snapshot() if self.live else dict(self.preview)
            state["live"] = self.live is not None
            if self.live:
                if state["robot"]:
                    state["robot"] = self.store.cell_pose(*state["robot"])
                state["path"] = [self.store.cell_pose(x, y, 0) for x, y in state["path"]]
            return state

    def change(self, endpoint, data):
        with self.lock:
            if endpoint == "/api/stop":
                if self.live:
                    self.live.submit("stop")
                else:
                    self.preview = {"state": "停止", "detail": "", "path": [], "goal": None}
                return

            name = "station" if endpoint == "/api/initial" else data["name"]
            if name not in STATIONS:
                raise ValueError("ステーション・地点A・地点Bを選んでください")
            pose = self.store.pose(name)
            if self.live:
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True, help="edited map.yaml saved by edit_map.py")
    parser.add_argument("--port", type=int, default=8788)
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
        if any(v is None or not math.isfinite(v) or v <= 0 for v in physical):
            parser.error("--live には実際の地図と --length --width --max-forward --max-sideways --max-turn --stop-margin の実測値が必要です")
        if Path(args.lidar).resolve() == Path(args.serial).resolve():
            parser.error("LiDARとESP32には別のUSBポートを指定してください")
    try:
        with ExitStack() as cleanup:
            source = args.map.resolve(strict=True)
            if args.live:
                cleanup.enter_context(lock_map(source))
            store = MapStore.open_saved(source)
            app = DriveControls(store)
            server = cleanup.enter_context(make_server(app, args.port, "drive", app.status))
            if args.live:
                from live import LiveNavigation
                app.live = cleanup.enter_context(LiveNavigation(args, store.map_path))
            print(f"地点指定走行 http://127.0.0.1:{args.port}  読み込んだ地図: {store.map_path}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        return 0
    except (ImportError, OSError, KeyError, ValueError, RuntimeError, yaml.YAMLError) as error:
        parser.exit(1, f"{error}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
