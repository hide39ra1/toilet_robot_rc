#!/usr/bin/env python3
"""Edit a ROS map and register destinations in a local browser."""

import argparse
import base64
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import RLock

import yaml

from map_store import MapStore, lock_map
from server import make_server


class MapEditor:
    actions = frozenset(("/api/map", "/api/station"))

    def __init__(self, store):
        self.store = store
        self.lock = RLock()

    def change(self, endpoint, data):
        with self.lock, lock_map(self.store.map_path):
            self.store.reload()
            if data.get("revision") != self.store.revision:
                raise ValueError("地図が更新されています。画面を再読み込みしてください")
            if endpoint == "/api/map":
                self.store.save_map(base64.b64decode(data["cells"], validate=True))
            else:
                self.store.save_goal(data["name"], data["column"], data["row"], data["heading"])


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
    maps.add_argument("--map", type=Path, help="original ROS map.yaml from the mapper")
    maps.add_argument("--saved", type=Path, help="resume editing a saved map.yaml and its stations")
    maps.add_argument("--demo", action="store_true", help="open the sample map")
    parser.add_argument("--data", type=Path, default=Path.home() / ".toilet-robot-navigation")
    parser.add_argument("--port", type=int, default=8787)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port は1〜65535を指定してください")
    try:
        with ExitStack() as cleanup:
            source = args.map
            if args.demo:
                directory = Path(cleanup.enter_context(TemporaryDirectory(prefix="rover-demo-")))
                source = demo_map(directory)
            store = (MapStore.open_saved(args.saved, editable=True) if args.saved
                     else MapStore(source, args.data))
            if args.demo and not store.goals:
                with lock_map(store.map_path):
                    store.reload()
                    if not store.goals:
                        for name, column, row in (("station", 25, 73), ("a", 38, 27), ("b", 107, 27)):
                            store.save_goal(name, column, row, 0)
            server = cleanup.enter_context(make_server(MapEditor(store), args.port, "editor"))
            print(f"地図編集 http://127.0.0.1:{args.port}\n保存先: {store.map_path}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        return 0
    except (OSError, KeyError, ValueError, RuntimeError, yaml.YAMLError) as error:
        parser.exit(1, f"{error}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
