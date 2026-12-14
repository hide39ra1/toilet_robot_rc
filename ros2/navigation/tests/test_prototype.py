import base64
from http.client import HTTPConnection
import json
import math
import os
from pathlib import Path
from runpy import run_path
import signal
import sys
from tempfile import TemporaryDirectory
from threading import Thread
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

import yaml

from calibrate import measured_speed, read_speeds
from check_esp32 import check_replies
from drive import DriveControls, main as drive_main
from edit_map import MapEditor, main as editor_main
from launchers import HERE, ROS_SHELL, desktop_argument, install, launch, launch_mapping, main as launcher_main, pick_map
from map_store import FREE, WALL, UNKNOWN, MapStore, lock_map, read_pgm
from nav_config import parameters
from protocol import drive_command
from runtime import lock_robot
from scan_relay import main as relay_main
from scan_view import scan_points
from server import make_server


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
        self.editor = MapEditor(self.store)
        self.store.save_goal("station", 2, 4, 0)
        self.store.save_goal("a", 7, 4, .2)
        self.store.save_goal("b", 7, 6, -.2)

    def test_pgm_keeps_binary_whitespace_pixel_and_supports_ascii(self):
        self.assertEqual(read_pgm(b"P5\r\n2 1\r\n255\r\n\x0a\xff")[-1], bytes([10, 255]))
        self.assertEqual(read_pgm(b"P2 # header\n2 1\n255\n0 128")[-1], bytes([0, 128]))

    def test_scan_relay_preserves_all_angles_after_mounting_transform_is_ready(self):
        ros = Mock()
        node = ros.create_node.return_value
        buffer = Mock()
        buffer.lookup_transform.side_effect = [LookupError(), None]
        ranges = [1 + i / 1000 for i in range(720)]
        scan = SimpleNamespace(header=SimpleNamespace(frame_id="laser", stamp=1), ranges=ranges.copy(),
                               angle_min=-math.pi, angle_increment=math.tau / len(ranges))

        def receive_samples(_):
            callback = node.create_subscription.call_args.args[2]
            callback(scan)
            node.create_publisher.return_value.publish.assert_not_called()
            callback(scan)

        ros.spin.side_effect = receive_samples
        modules = {
            "rclpy": ros,
            "rclpy.executors": SimpleNamespace(ExternalShutdownException=RuntimeError),
            "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=object()),
            "rclpy.time": SimpleNamespace(Time=Mock()),
            "sensor_msgs.msg": SimpleNamespace(LaserScan=object()),
            "tf2_ros": SimpleNamespace(Buffer=lambda: buffer, TransformException=LookupError,
                                       TransformListener=Mock()),
        }
        with patch.dict(sys.modules, modules):
            relay_main()
        self.assertEqual(node.create_subscription.call_args.args[1], "/scan_raw")
        self.assertEqual(node.create_publisher.call_args.args[1], "/scan")
        node.create_publisher.return_value.publish.assert_called_once_with(scan)
        self.assertEqual(scan.ranges, ranges)

    def test_lidar_view_projects_front_and_rear_beams(self):
        scan = SimpleNamespace(ranges=[1.0, 2.0, 3.0, 4.0, math.nan, math.inf, 0.0, 11.0],
                               angle_min=0.0, angle_increment=math.pi / 2, range_min=.1, range_max=10.0)
        self.assertEqual(scan_points(scan, (.1, -.2, math.pi)),
                         [[-.9, -.2, False], [.1, -2.2, False], [3.1, -.2, False], [.1, 3.8, False]])

    def test_edited_map_is_used_and_original_is_unchanged(self):
        initial_yaml, initial_image = self.source.read_bytes(), self.image.read_bytes()
        cells = bytearray(self.store.cells)
        cells[45] = WALL
        cells[46] = UNKNOWN
        self.editor.change("/api/map", {"revision": self.store.revision,
                                     "cells": base64.b64encode(cells).decode()})
        reloaded = MapStore.open_saved(self.store.map_path)
        self.assertEqual(reloaded.cells[44:47], bytes([FREE, WALL, UNKNOWN]))
        self.assertEqual(reloaded.goals, self.store.goals)
        self.assertEqual((self.source.read_bytes(), self.image.read_bytes()), (initial_yaml, initial_image))
        config = yaml.safe_load(reloaded.map_path.read_bytes())
        self.assertEqual(config["origin"], [1, 2, .5])
        self.assertEqual(read_pgm((reloaded.directory / config["image"]).read_bytes())[-1][44:47],
                         bytes([254, 0, 128]))

    def test_editor_reopens_saved_map_and_updates_same_files(self):
        server = MagicMock()
        args = ["edit_map.py", "--saved", str(self.store.map_path)]
        with patch.object(sys, "argv", args), patch("edit_map.make_server", return_value=server) as make, \
                patch("builtins.print"):
            self.assertEqual(editor_main(), 0)
        editor = make.call_args.args[0]
        cells = bytearray(editor.store.cells)
        cells[45] = WALL
        editor.change("/api/map", {"revision": editor.store.revision,
                                   "cells": base64.b64encode(cells).decode()})
        editor.change("/api/station", {"revision": editor.store.revision,
                                       "name": "a", "column": 6, "row": 3, "heading": .2})
        reloaded = MapStore.open_saved(self.store.map_path)
        self.assertEqual(reloaded.cells[45], WALL)
        self.assertEqual(reloaded.goals["a"]["column"], 6)
        self.assertEqual(reloaded.goals["b"], self.store.goals["b"])

    def test_install_creates_three_launchers_without_a_fixed_map(self):
        data = self.root / "desktop-data"
        desktop = self.root / "Desktop"
        desktop.mkdir()
        args = SimpleNamespace(map=None, length=.60, width=.60, ros_workspace=self.root / "ros workspace")
        with patch("launchers.shutil.which", return_value="/usr/bin/command"), \
                patch("launchers.subprocess.run", return_value=SimpleNamespace(returncode=0, stdout=str(desktop))), \
                patch.dict("launchers.os.environ", {"XDG_DATA_HOME": str(data)}), patch("builtins.print"):
            self.assertEqual(install(args), 0)
        names = ("toilet-robot-mapping.desktop", "toilet-robot-map.desktop", "toilet-robot-drive.desktop")
        mapping, edit, drive = ((data / "applications" / name).read_text(encoding="utf-8") for name in names)
        self.assertIn("Name=LiDARマッピング\n", mapping)
        self.assertIn(' "mapping"\nTerminal=true\n', mapping)
        self.assertIn(' "edit"\n', edit)
        self.assertIn(' "drive" "--length" ', drive)
        self.assertNotIn('"--map"', mapping + edit + drive)
        self.assertNotIn('"--stop-margin"', drive)
        for name, content in zip(names, (mapping, edit, drive)):
            self.assertEqual((desktop / name).read_text(encoding="utf-8"), content)
        self.assertEqual(desktop_argument("/a b/50%$"), r'"/a b/50%%\\$"')

    def test_mapping_launcher_uses_the_existing_script_in_the_terminal(self):
        process = MagicMock()
        process.__enter__.return_value = process
        process.wait.return_value = 0
        with patch.object(sys, "argv", ["launchers.py", "mapping"]), \
                patch("launchers.pick_map") as chooser, patch("launchers.subprocess.Popen", return_value=process) as popen:
            self.assertEqual(launcher_main(), 0)
        chooser.assert_not_called()
        popen.assert_called_once_with(["bash", str(HERE.parent / "start_mapping.sh")])

    def test_mapping_launcher_closes_the_mapping_script_on_interrupt(self):
        process = MagicMock()
        process.__enter__.return_value = process
        process.wait.side_effect = [KeyboardInterrupt(), 143]
        process.poll.return_value = None
        with patch("launchers.subprocess.Popen", return_value=process), self.assertRaises(KeyboardInterrupt):
            launch_mapping()
        process.terminate.assert_called_once_with()
        self.assertEqual(process.wait.call_count, 2)

    def test_map_picker_opens_selected_source_or_saved_file(self):
        with patch("launchers.shutil.which", return_value="zenity"), patch("launchers.subprocess.run") as dialog:
            dialog.return_value = SimpleNamespace(returncode=0, stdout=str(self.source) + "\n")
            self.assertEqual(pick_map("edit", self.store.map_path), (self.source.resolve(), "--map"))
            dialog.return_value = SimpleNamespace(returncode=0, stdout=str(self.store.map_path) + "\n")
            self.assertEqual(pick_map("edit", None), (self.store.map_path, "--saved"))
            self.assertEqual(pick_map("drive", None), (self.store.map_path, "--map"))

    def test_drive_picker_rejects_source_map_and_accepts_cancellation(self):
        with patch("launchers.shutil.which", return_value="zenity"), patch("launchers.subprocess.run") as dialog:
            dialog.side_effect = [SimpleNamespace(returncode=0, stdout=str(self.source) + "\n"),
                                  SimpleNamespace(returncode=0), SimpleNamespace(returncode=1)]
            self.assertIsNone(pick_map("drive", None))
            self.assertEqual(dialog.call_args_list[1].args[0][:2], ["zenity", "--error"])

    def test_both_pickers_start_at_latest_saved_file(self):
        saved = self.root / ".toilet-robot-navigation"
        for folder, time in (("old", 1000), ("latest", 2000)):
            entry = saved / folder / "map.yaml"
            entry.parent.mkdir(parents=True)
            entry.touch()
            os.utime(entry, (time, time))
        for mode in ("edit", "drive"):
            with patch("launchers.Path.home", return_value=self.root), \
                    patch("launchers.shutil.which", return_value="zenity"), \
                    patch("launchers.subprocess.run", return_value=SimpleNamespace(returncode=1)) as dialog:
                self.assertIsNone(pick_map(mode, None))
                command = dialog.call_args.args[0]
                self.assertEqual(command[command.index("--filename") + 1], str(saved / "latest" / "map.yaml"))

    def test_drive_launcher_loads_ros_and_opens_browser_for_ready_server(self):
        process, browser = MagicMock(), Mock()
        process.__enter__.return_value = process
        process.stdout = ["地点指定走行 http://127.0.0.1:8788  読み込んだ地図: saved\n"]
        process.wait.return_value = 0
        arguments = ["launchers.py", "drive", "--map", str(self.store.map_path), "--length", "0.6",
                     "--width", "0.6", "--stop-margin", "0.2", "--ros-workspace", str(self.root)]
        calibration = self.root / "speeds.json"
        calibration.touch()
        with patch.object(sys, "argv", arguments), patch("launchers.CALIBRATION_PATH", calibration), \
                patch("launchers.pick_map", return_value=(self.store.map_path, "--map")), \
                patch("launchers.subprocess.Popen", side_effect=[process, browser]) as popen, patch("builtins.print"):
            self.assertEqual(launcher_main(), 0)
        command = popen.call_args_list[0].args[0]
        self.assertEqual(command[:3], ["bash", "-c", ROS_SHELL])
        self.assertEqual(command[-4:], ["--length", "0.6", "--width", "0.6"])
        self.assertEqual(popen.call_args_list[1].args[0], ["xdg-open", "http://127.0.0.1:8788"])

    def test_launcher_forwards_shutdown_to_the_started_program(self):
        process = MagicMock()
        process.__enter__.return_value = process
        process.stdout.__iter__.side_effect = KeyboardInterrupt
        process.poll.return_value = None
        args = SimpleNamespace(mode="edit")
        with patch("launchers.subprocess.Popen", return_value=process), patch("builtins.print"):
            with self.assertRaises(KeyboardInterrupt):
                launch(args, (self.store.map_path, "--saved"))
        process.send_signal.assert_called_once_with(signal.SIGINT)
        process.wait.assert_called_once_with()

    def test_robot_lock_prevents_competing_tools_and_releases_after_exit(self):
        with patch("runtime.DATA_DIRECTORY", self.root / "data"):
            with lock_robot():
                with self.assertRaisesRegex(ValueError, "走行用または速度計測が起動中"):
                    with lock_robot():
                        self.fail("a second tool took the robot lock")
            with lock_robot():
                pass

    def test_drive_controls_pass_destinations_and_stop_to_navigation(self):
        bridge = Mock()
        driver = DriveControls(MapStore.open_saved(self.store.map_path), bridge)
        driver.change("/api/initial", {})
        bridge.submit.assert_called_once_with("initial", "station", self.store.pose("station"))
        for name in ("a", "b", "station"):
            driver.change("/api/go", {"name": name})
            bridge.submit.assert_called_with("go", name, self.store.pose(name))
        driver.change("/api/stop", {})
        bridge.submit.assert_called_with("stop")
        driver.change("/api/retry", {})
        bridge.submit.assert_called_with("retry")
        x, y, heading = self.store.pose("a")
        bridge.snapshot.return_value = {"robot": (x, y, heading), "path": [(x, y)]}
        status = driver.status(operator=True)
        bridge.browser_heartbeat.assert_called_once_with()
        self.assertAlmostEqual(status["robot"]["column"], 7.5)
        self.assertAlmostEqual(status["path"][0]["row"], 4.5)

    def test_default_drive_invocation_starts_live_navigation(self):
        bridge, server = MagicMock(), MagicMock()
        live = SimpleNamespace(LiveNavigation=Mock(return_value=bridge))
        calibration = self.root / "speeds.json"
        calibration.write_text(json.dumps({"pwm": .8, "max_forward": .4,
                                           "max_sideways": .3, "max_turn": .5}), encoding="utf-8")
        arguments = ["drive.py", "--map", str(self.store.map_path), "--calibration", str(calibration),
                     "--stop-margin", ".65"]
        with patch.object(sys, "argv", arguments), patch.dict(sys.modules, {"live": live}), \
                patch("runtime.DATA_DIRECTORY", self.root / "data"), \
                patch("drive.make_server", return_value=server), patch("builtins.print"):
            self.assertEqual(drive_main(), 0)
        self.assertEqual(live.LiveNavigation.call_args.args[1], self.store.map_path)
        self.assertEqual(live.LiveNavigation.call_args.args[0].max_sideways, .3)
        self.assertEqual(live.LiveNavigation.call_args.args[0].min_pwm, 1.0)
        self.assertEqual(live.LiveNavigation.call_args.args[0].length, .48)
        self.assertEqual(live.LiveNavigation.call_args.args[0].width, .44)
        bridge.__enter__.assert_called_once()
        server.__enter__.return_value.serve_forever.assert_called_once_with()

    def test_calibration_measures_body_axes_and_wrapped_yaw(self):
        times = [index / 10 for index in range(31)]
        forward = [(t, 0, .4 * t, math.pi / 2) for t in times]
        sideways = [(t, .3 * t, 0, math.pi / 2) for t in times]
        turn = [(t, 0, 0, math.remainder(3.0 + .5 * t, math.tau)) for t in times]
        self.assertAlmostEqual(measured_speed(forward, 0), .4)
        self.assertAlmostEqual(measured_speed(sideways, 1), .3)
        self.assertAlmostEqual(measured_speed(turn, 2), .5)
        with self.assertRaisesRegex(ValueError, "データが不足"):
            measured_speed(forward, 1)
        with self.assertRaisesRegex(ValueError, "データが不足"):
            measured_speed([(t, 0, 0, 0) for t in times], 0)

    def test_calibration_refuses_missing_or_invalid_data(self):
        path = self.root / "speeds.json"
        with self.assertRaisesRegex(ValueError, "calibrate.py"):
            read_speeds(path)
        path.write_text('{"pwm": 0.5}', encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "手動80%"):
            read_speeds(path)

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
        bridge = Mock()
        with self.assertRaises(ValueError):
            DriveControls(MapStore.open_saved(self.store.map_path), bridge).change("/api/go", {"name": "a"})
        bridge.submit.assert_not_called()
        with self.assertRaises(ValueError):
            self.editor.change("/api/map", {"revision": old, "cells": base64.b64encode(cells).decode()})

    def test_live_map_lock_blocks_edits_until_release(self):
        cells = bytearray(self.store.cells)
        cells[44] = WALL
        edit = {"revision": self.store.revision, "cells": base64.b64encode(cells).decode()}
        with lock_map(self.store.map_path):
            with self.assertRaisesRegex(ValueError, "地図を使用中"):
                self.editor.change("/api/map", edit)
            self.assertEqual(MapStore.open_saved(self.store.map_path).cells[44], FREE)
        self.editor.change("/api/map", edit)
        self.assertEqual(MapStore.open_saved(self.store.map_path).cells[44], WALL)

    def test_drive_only_loads_the_edited_map(self):
        with self.assertRaisesRegex(ValueError, "地図編集用"):
            MapStore.open_saved(self.source)
        driver_map = MapStore.open_saved(self.store.map_path)
        with self.assertRaises(ValueError):
            driver_map.save_map(driver_map.cells)

    def test_http_controls_are_separate(self):
        driver = DriveControls(MapStore.open_saved(self.store.map_path), Mock())
        driver.live.scan_snapshot.return_value = {"state": "live", "points": [[1, 0, False]],
                                                  "pose": self.store.pose("a")}
        for page, app, status, scan, forbidden, page_label, absent_id in (
                ("editor", self.editor, None, None, "/api/go", "地図編集", 'id="stop"'),
                ("drive", driver, driver.status, driver.scan, "/api/map", "地点指定走行", 'id="save-map"')):
            with self.subTest(page=page), make_server(app, 0, page, status, scan) as server:
                thread = Thread(target=server.serve_forever, daemon=True)
                thread.start()
                client = HTTPConnection("127.0.0.1", server.server_port, timeout=5)
                try:
                    client.request("GET", "/")
                    response = client.getresponse()
                    self.assertEqual(response.status, 200)
                    html = response.read().decode()
                    self.assertIn(page_label, html)
                    self.assertNotIn(absent_id, html)
                    self.assertEqual('id="lidar"' in html, page == "drive")
                    client.request("GET", "/api/scan", headers={"X-Navigation-Operator": "1"})
                    response = client.getresponse()
                    live_scan = json.loads(response.read())
                    self.assertEqual(response.status, 200 if page == "drive" else 404)
                    if page == "drive":
                        self.assertEqual(live_scan["points"], [[1, 0, False]])
                        self.assertEqual(live_scan["rear_half_angle"], 0.0)
                        self.assertAlmostEqual(live_scan["pose"]["column"], 7.5)
                        self.assertAlmostEqual(live_scan["pose"]["row"], 4.5)
                        self.assertAlmostEqual(live_scan["pose"]["heading"], .2)
                    driver.live.browser_heartbeat.assert_not_called()
                    client.request("POST", forbidden, "{}", {
                        "Content-Type": "application/json",
                        "Origin": f"http://127.0.0.1:{server.server_port}",
                    })
                    self.assertEqual(client.getresponse().status, 404)
                finally:
                    client.close()
                    server.shutdown()
                    thread.join()

    def test_navigation_parameters_use_the_edited_map_and_stop_zone(self):
        args = SimpleNamespace(length=.48, width=.44, max_forward=.4, max_sideways=.3, max_turn=.5)
        config = parameters(args, self.store.map_path)
        self.assertEqual(config["map_server"]["ros__parameters"]["yaml_filename"], str(self.store.map_path))
        controller = config["controller_server"]["ros__parameters"]
        self.assertEqual(controller["controller_frequency"], 10.0)
        follow = controller["FollowPath"]
        self.assertEqual(follow["min_vel_x"], 0.0)
        self.assertEqual((follow["vx_samples"], follow["vy_samples"], follow["vtheta_samples"]), (9, 9, 11))
        self.assertIn("ObstacleFootprint", follow["critics"])
        self.assertFalse(config["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"])
        collision = config["collision_monitor"]["ros__parameters"]
        self.assertEqual(collision["scan"]["topic"], "/collision_scan")
        self.assertEqual(collision["scan"]["type"], "pointcloud")
        self.assertFalse(collision["base_shift_correction"])
        self.assertEqual(collision["source_timeout"], .70)
        self.assertNotIn("source_timeout", collision["scan"])
        region = collision["stop_zone"]["points"]
        self.assertEqual(yaml.safe_load(region), [[.29, .27], [.29, -.27], [-.29, -.27], [-.29, .27]])
        for name in ("local_costmap", "global_costmap"):
            costmap = config[name][name]["ros__parameters"]
            self.assertEqual(costmap["footprint"], region)
            self.assertEqual(costmap["footprint_padding"], 0)
            self.assertAlmostEqual(costmap["inflation_layer"]["inflation_radius"], .270001)
            self.assertGreater(costmap["inflation_layer"]["inflation_radius"], .27)
        tree = Path(config["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"])
        self.assertEqual(tree, Path(__file__).resolve().parents[1] / "navigate.xml")
        self.assertTrue(tree.is_file())

    def test_shared_lidar_stack_places_the_sensor_behind_and_left_of_base(self):
        modules = {
            "launch": "LaunchDescription",
            "launch.actions": "DeclareLaunchArgument ExecuteProcess",
            "launch.conditions": "UnlessCondition",
            "launch.substitutions": "LaunchConfiguration",
            "launch_ros.actions": "Node",
            "launch_ros.parameter_descriptions": "ParameterValue",
        }
        stubs = {name: SimpleNamespace(**{item: Mock() for item in items.split()})
                 for name, items in modules.items()}
        launch_file = Path(__file__).resolve().parents[1] / "stack.launch.py"
        with patch.dict(sys.modules, stubs):
            run_path(str(launch_file))["generate_launch_description"]()
        transform, = [call.kwargs for call in stubs["launch_ros.actions"].Node.call_args_list
                      if call.kwargs["executable"] == "static_transform_publisher"]
        coordinates = dict(zip(transform["arguments"][::2], transform["arguments"][1::2]))
        self.assertEqual(coordinates["--frame-id"], "base_link")
        self.assertEqual(coordinates["--child-frame-id"], "laser")
        self.assertEqual(float(coordinates["--x"]), -.22)
        self.assertEqual(float(coordinates["--y"]), .20)
        self.assertAlmostEqual(float(coordinates["--yaw"]), math.pi)
        command = stubs["launch.actions"].ExecuteProcess.call_args.kwargs["cmd"]
        self.assertEqual(Path(command[-1]), launch_file.with_name("scan_relay.py"))
        rf2o, = [call.kwargs for call in stubs["launch_ros.actions"].Node.call_args_list
                 if call.kwargs["package"] == "rf2o_laser_odometry"]
        self.assertEqual(rf2o["parameters"][0]["freq"], 20.0)

    def test_serial_command_axes_limits_and_stop(self):
        limits = (0.4, 0.3, 0.5)
        self.assertEqual(drive_command((0.2, 0.15, -0.25), limits), b"NAV DRIVE 500 -500 500\n")
        self.assertEqual(drive_command((0, 0, 0), limits, .80), b"NAV DRIVE 0 0 0\n")
        self.assertEqual(drive_command((0.04, 0, 0), limits, .80), b"NAV DRIVE 800 0 0\n")
        self.assertEqual(drive_command((0.04, 0, 0), limits, 1.0), b"NAV DRIVE 1000 0 0\n")
        self.assertEqual(drive_command((0, 0, 0), limits, 1.0), b"NAV DRIVE 0 0 0\n")
        mixed = drive_command((.008, .006, -.010), limits, 1.0)
        self.assertEqual(sum(abs(int(axis)) for axis in mixed.split()[2:]), 1000)
        self.assertEqual(drive_command((0.8, -1, 0.75), limits), b"NAV DRIVE 1000 1000 -1000\n")
        with self.assertRaises(ValueError):
            drive_command((-0.1, 0, 0), limits)
        with self.assertRaises(ValueError):
            drive_command((float("nan"), 0, 0), limits)

    def test_esp32_check_handles_split_replies_without_commanding_motion(self):
        port = Mock(in_waiting=16)
        port.read.side_effect = [b"RC: 1500 | GATE=READY\r\nP", b"ONG\r\n", b"\nAUTO ARMED\n"]
        results, receiver = check_replies(port)
        self.assertEqual(results[b"PING"][0], b"PONG")
        self.assertEqual(results[b"NAV ARM"][0], b"AUTO ARMED")
        self.assertIn(b"GATE=READY", receiver)
        self.assertEqual([call.args[0] for call in port.write.call_args_list],
                         [b"\nPING\n", b"\nNAV ARM\n", b"\nAUTO STOP\n"])

    def test_esp32_check_releases_authorization_if_reading_fails(self):
        port = Mock(in_waiting=0)
        port.read.side_effect = OSError("link lost")
        with self.assertRaisesRegex(OSError, "link lost"):
            check_replies(port)
        self.assertEqual(port.write.call_args.args[0], b"\nAUTO STOP\n")


if __name__ == "__main__":
    unittest.main()
