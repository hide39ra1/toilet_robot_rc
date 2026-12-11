#!/usr/bin/env python3
"""Follow saved destinations using an edited map and a local browser."""

import argparse
from contextlib import ExitStack
import math
from pathlib import Path
from threading import RLock

import yaml

from calibrate import CALIBRATION_PATH, LIDAR, SPEED_KEYS, parse_speeds, read_speeds
from map_store import STATIONS, MapStore, lock_map
from nav_config import VEHICLE_LENGTH, VEHICLE_WIDTH
from protocol import ESP32, NAV_MAX_PWM
from runtime import install_shutdown_signals, lock_robot
from scan_filter import REAR_HALF_ANGLE
from server import make_server


class DriveControls:
    actions = frozenset(("/api/initial", "/api/go", "/api/stop", "/api/retry"))

    def __init__(self, store, live):
        self.store = store
        self.live = live
        self.lock = RLock()

    def status(self, operator=False):
        with self.lock:
            if operator:
                self.live.browser_heartbeat()
            state = self.live.snapshot()
            if state["robot"]:
                state["robot"] = self.store.cell_pose(*state["robot"])
            state["path"] = [self.store.cell_pose(x, y, 0) for x, y in state["path"]]
            return state

    def scan(self):
        state = self.live.scan_snapshot()
        state["rear_half_angle"] = REAR_HALF_ANGLE
        if state["pose"] is not None:
            state["pose"] = self.store.cell_pose(*state["pose"])
        return state

    def change(self, endpoint, data):
        with self.lock:
            if endpoint in ("/api/stop", "/api/retry"):
                self.live.submit(endpoint.rsplit("/", 1)[-1])
                return

            name = "station" if endpoint == "/api/initial" else data["name"]
            if name not in STATIONS:
                raise ValueError("ステーション・地点A・地点Bを選んでください")
            pose = self.store.pose(name)
            self.live.submit("initial" if endpoint == "/api/initial" else "go", name, pose)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True, help="edited map.yaml saved by edit_map.py")
    parser.add_argument("--port", type=int, default=8788)
    # Keep accepting commands from before live driving became the default.
    parser.add_argument("--live", action="store_true", default=argparse.SUPPRESS, help=argparse.SUPPRESS)
    parser.add_argument("--lidar", default=LIDAR)
    parser.add_argument("--serial", default=ESP32)
    parser.add_argument("--length", type=float, default=VEHICLE_LENGTH, help="vehicle length including protrusions (m)")
    parser.add_argument("--width", type=float, default=VEHICLE_WIDTH, help="vehicle width including protrusions (m)")
    parser.add_argument("--calibration", type=Path, default=CALIBRATION_PATH,
                        help="speed measurements saved by calibrate.py")
    parser.add_argument("--max-forward", type=float, help="override measured speeds together (m/s)")
    parser.add_argument("--max-sideways", type=float, help="override measured speeds together (m/s)")
    parser.add_argument("--max-turn", type=float, help="override measured speeds together (rad/s)")
    # Keep accepting legacy commands. The protective margin comes from nav_config.
    parser.add_argument("--stop-margin", type=float, default=argparse.SUPPRESS, help=argparse.SUPPRESS)
    parser.add_argument("--min-pwm", type=float, default=NAV_MAX_PWM,
                        help="minimum peak wheel PWM for motion, 0 to 1 (default: 1)")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port は1〜65535を指定してください")
    if not 0 <= args.min_pwm <= NAV_MAX_PWM:
        parser.error("--min-pwm は0〜1を指定してください")
    physical = (args.length, args.width)
    if any(not math.isfinite(v) or v <= 0 for v in physical):
        parser.error("車体寸法には正の値を指定してください")
    if Path(args.lidar).resolve() == Path(args.serial).resolve():
        parser.error("LiDARとESP32には別のUSBポートを指定してください")
    try:
        specified = {key: getattr(args, key) for key in SPEED_KEYS}
        speeds = (read_speeds(args.calibration) if all(value is None for value in specified.values())
                  else parse_speeds(specified))
        for key, speed in speeds.items():
            setattr(args, key, speed)
        from live import LiveNavigation

        with ExitStack() as cleanup:
            cleanup.enter_context(lock_robot())
            source = args.map.resolve(strict=True)
            cleanup.enter_context(lock_map(source))
            store = MapStore.open_saved(source)
            live = LiveNavigation(args, store.map_path, store)
            app = DriveControls(store, live)
            server = cleanup.enter_context(make_server(app, args.port, "drive", app.status, app.scan))
            cleanup.enter_context(live)
            print(f"地点指定走行 http://127.0.0.1:{args.port}  読み込んだ地図: {store.map_path}", flush=True)
            print(f"Nav2ログ: {store.map_path.with_name('navigation.log')}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        return 0
    except (ImportError, OSError, KeyError, ValueError, RuntimeError, yaml.YAMLError) as error:
        parser.exit(1, f"{error}\n")
    return 0


if __name__ == "__main__":
    install_shutdown_signals()
    raise SystemExit(main())
