import base64
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import yaml

from map_store import FREE, WALL, UNKNOWN, MapStore, read_pgm
from nav_config import parameters
from protocol import drive_command
from server import Application


class PrototypeTest(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.image = self.root / "map.pgm"
        self.source = self.root / "map.yaml"
        height, width = 9, 10
        self.image.write_bytes(f"P5\n{width} {height}\n255\n".encode() + bytes([254] * (height * width)))
        self.source.write_text(yaml.safe_dump({"image": self.image.name, "resolution": .05,
                                               "origin": [1, 2, .5], "negate": 0,
                                               "free_thresh": .196, "occupied_thresh": .65}), encoding="utf-8")
        self.store = MapStore(self.source, self.root / "edits")
        self.app = Application(self.store)
        self.store.save_goal("station", 2, 4, 0)
        self.store.save_goal("a", 7, 4, .2)
        self.store.save_goal("b", 7, 6, -.2)

    def test_pgm_keeps_binary_whitespace_pixel_and_supports_ascii(self):
        self.assertEqual(read_pgm(b"P5\r\n2 1\r\n255\r\n\x0a\xff")[-1], bytes([10, 255]))
        self.assertEqual(read_pgm(b"P2 # header\n2 1\n255\n0 128")[-1], bytes([0, 128]))

    def test_edited_map_is_used_and_original_is_unchanged(self):
        initial_yaml, initial_image = self.source.read_bytes(), self.image.read_bytes()
        cells = bytearray(self.store.cells)
        cells[45] = WALL
        cells[46] = UNKNOWN
        self.app.change("/api/map", {"revision": self.store.revision,
                                     "cells": base64.b64encode(cells).decode()})
        reloaded = MapStore(self.source, self.root / "edits")
        self.assertEqual(reloaded.cells[44:47], bytes([FREE, WALL, UNKNOWN]))
        self.assertEqual(reloaded.goals, self.store.goals)
        self.assertEqual((self.source.read_bytes(), self.image.read_bytes()), (initial_yaml, initial_image))
        config = yaml.safe_load(reloaded.map_path.read_bytes())
        self.assertEqual(config["origin"], [1, 2, .5])
        self.assertEqual(read_pgm((reloaded.directory / config["image"]).read_bytes())[-1][44:47],
                         bytes([254, 0, 128]))

    def test_preview_does_not_cross_edited_obstacle(self):
        cells = bytearray(self.store.cells)
        cells[44] = WALL
        self.store.save_map(cells)
        self.app.change("/api/go", {"name": "a"})
        route = self.app.status()["path"]
        self.assertTrue(route[0]["row"] == 4.5 and route[-1]["column"] == 7.5)
        self.assertNotIn({"column": 4.5, "row": 4.5}, route)
        self.app.change("/api/stop", {})
        self.assertEqual(self.app.status()["path"], [])

    def test_saved_pose_round_trips_the_map_origin_rotation(self):
        result = self.store.cell_pose(*self.store.pose("a"))
        self.assertAlmostEqual(result["column"], 7.5)
        self.assertAlmostEqual(result["row"], 4.5)
        self.assertAlmostEqual(result["heading"], .2)

    def test_rejects_goals_in_obstacles_and_stale_editor(self):
        cells = bytearray(self.store.cells)
        cells[47] = WALL
        old = self.store.revision
        self.store.save_map(cells)
        with self.assertRaises(ValueError):
            self.app.change("/api/go", {"name": "a"})
        with self.assertRaises(ValueError):
            self.app.change("/api/map", {"revision": old, "cells": base64.b64encode(cells).decode()})

    def test_live_refuses_new_goal_until_nav_loads_the_edited_map(self):
        class Bridge:
            def snapshot(self):
                return {"busy": False, "path": [], "robot": None}

            def submit(self, *_):
                raise AssertionError("A goal would have used the stale map")

        self.app.live = Bridge()
        cells = bytearray(self.store.cells)
        cells[44] = WALL
        self.app.change("/api/map", {"revision": self.store.revision,
                                     "cells": base64.b64encode(cells).decode()})
        self.assertTrue(self.app.status()["map_pending"])
        with self.assertRaises(ValueError):
            self.app.change("/api/go", {"name": "b"})

    def test_navigation_parameters_use_the_edited_map_and_stop_zone(self):
        args = SimpleNamespace(length=.60, width=.55, max_forward=.4, max_sideways=.3,
                               max_turn=.5, stop_margin=.65)
        config = parameters(args, self.store.map_path)
        self.assertEqual(config["map_server"]["ros__parameters"]["yaml_filename"], str(self.store.map_path))
        self.assertEqual(config["controller_server"]["ros__parameters"]["FollowPath"]["min_vel_x"], 0.0)
        self.assertFalse(config["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"])
        self.assertEqual(config["collision_monitor"]["ros__parameters"]["scan"]["topic"], "/scan")

    def test_serial_command_axes_limits_and_stop(self):
        limits = (0.4, 0.3, 0.5)
        self.assertEqual(drive_command((0.2, 0.15, -0.25), limits), b"NAV DRIVE 500 -500 500\n")
        self.assertEqual(drive_command((0, 0, 0), limits, .80), b"NAV DRIVE 0 0 0\n")
        self.assertEqual(drive_command((0.04, 0, 0), limits, .80), b"NAV DRIVE 1000 0 0\n")
        self.assertEqual(drive_command((0.8, -1, 0.75), limits), b"NAV DRIVE 1000 1000 -1000\n")
        with self.assertRaises(ValueError):
            drive_command((-0.1, 0, 0), limits)
        with self.assertRaises(ValueError):
            drive_command((float("nan"), 0, 0), limits)


if __name__ == "__main__":
    unittest.main()
