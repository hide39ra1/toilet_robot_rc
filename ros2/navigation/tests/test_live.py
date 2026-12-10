import importlib.util
from pathlib import Path
from struct import unpack
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


def load_live():
    # Stub the ROS transport so these tests also exercise the actual control loop on Windows.
    imports = {
        "rclpy": "",
        "serial": "Serial",
        "action_msgs.msg": "GoalStatus",
        "geometry_msgs.msg": "PoseWithCovarianceStamped Twist",
        "nav2_msgs.action": "NavigateToPose",
        "nav2_msgs.msg": "CollisionMonitorState",
        "nav2_msgs.srv": "ManageLifecycleNodes",
        "nav_msgs.msg": "Odometry Path",
        "rclpy.action": "ActionClient",
        "rclpy.executors": "SingleThreadedExecutor",
        "rclpy.qos": "qos_profile_sensor_data",
        "rclpy.signals": "SignalHandlerOptions",
        "rclpy.time": "Time",
        "sensor_msgs.msg": "LaserScan PointCloud2 PointField",
        "std_srvs.srv": "Trigger",
        "tf2_ros": "Buffer TransformException TransformListener",
    }
    modules = {name: SimpleNamespace(**{symbol: Mock() for symbol in names.split()})
               for name, names in imports.items()}
    modules["nav2_msgs.msg"].CollisionMonitorState = SimpleNamespace(STOP=1, DO_NOTHING=0)
    modules["geometry_msgs.msg"].Twist = lambda: SimpleNamespace(
        linear=SimpleNamespace(x=0.0, y=0.0), angular=SimpleNamespace(z=0.0))
    modules["tf2_ros"].TransformException = LookupError
    modules["sensor_msgs.msg"].PointCloud2 = lambda: SimpleNamespace(header=SimpleNamespace())
    modules["sensor_msgs.msg"].PointField.FLOAT32 = 7
    spec = importlib.util.spec_from_file_location("test_navigation_live_impl",
                                                  Path(__file__).resolve().parents[1] / "live.py")
    live = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {**modules, spec.name: live}):
        spec.loader.exec_module(live)
    return live


live = load_live()


class LiveTest(unittest.TestCase):
    def setUp(self):
        args = SimpleNamespace(max_forward=.4, max_sideways=.3, max_turn=.5, min_pwm=0.0)
        self.nav = live.LiveNavigation(args, Path("map.yaml"))
        self.nav.stack = Mock()
        self.nav.stack.poll.return_value = None
        self.nav.board = Mock(stage="ready")
        self.nav.board.poll.return_value = None
        self.nav.start_navigation_when_localized = Mock(return_value=True)
        self.nav.collision_check_pub = Mock()
        self.nav.update_position = Mock()
        self.nav.position, self.nav.confident, self.nav.initial_sent = (1, 2, 0), True, 8
        self.refresh_sensors(10)
        self.nav.browser_time = 10
        self.nav.goal = live.Goal("a", 9, Mock())
        self.nav.command, self.nav.command_time = (.2, 0, 0), 10

    def refresh_sensors(self, now):
        self.nav.scan_deadline = now + .45
        self.nav.odom_time = now

    def test_obstacle_stops_motion_and_clearing_it_requires_a_new_goal(self):
        self.nav.step(10)
        self.nav.board.send.assert_called_once_with(b"NAV DRIVE 500 0 0\n", 10)
        self.nav.collision_check_pub.publish.assert_not_called()
        self.nav.board.send.reset_mock()

        goal = self.nav.goal
        self.nav.obstacle(SimpleNamespace(action_type=1, polygon_name="stop_zone"))
        self.nav.step(10.05)
        self.nav.board.stop.assert_called_once_with()
        goal.handle.cancel_goal_async.assert_called_once_with()
        self.assertEqual(self.nav.state, "保護範囲確認中")
        self.assertFalse(self.nav.ready)

        self.nav.step(10.1)
        self.nav.step(10.15)
        self.nav.collision_check_pub.publish.assert_called_once()
        probe = self.nav.collision_check_pub.publish.call_args.args[0]
        self.assertEqual((probe.linear.x, probe.linear.y, probe.angular.z), (0, 0, 0))
        self.nav.obstacle(SimpleNamespace(action_type=0, polygon_name=""))
        self.nav.result(goal, None)
        for now in (10.25, 10.5, 10.75, 11.0):
            self.refresh_sensors(now)
            self.nav.step(now)
            self.assertEqual(self.nav.state, "保護範囲確認中")
            self.assertFalse(self.nav.ready)
        self.refresh_sensors(11.25)
        self.nav.step(11.25)
        self.assertEqual(self.nav.state, "待機中")
        self.assertTrue(self.nav.ready)
        self.assertIsNone(self.nav.goal)
        self.nav.board.send.assert_not_called()

    def test_intermittent_collision_reports_reset_the_clearance_interval(self):
        self.nav.goal = None
        stop = SimpleNamespace(action_type=1, polygon_name="invalid source")
        clear = SimpleNamespace(action_type=0, polygon_name="")
        for now in (10.0, 10.5, 11.0):
            self.nav.obstacle(stop)
            self.refresh_sensors(now)
            self.nav.step(now)
            self.assertIn("座標変換", self.nav.detail)
            self.nav.obstacle(clear)
            self.nav.step(now + .25)
            self.assertEqual(self.nav.state, "保護範囲確認中")
            self.assertFalse(self.nav.ready)

        self.refresh_sensors(11.75)
        self.nav.step(11.75)
        self.assertFalse(self.nav.ready)
        self.nav.step(12.25)  # Stale LiDAR interrupts the clearance interval.
        self.refresh_sensors(12.5)
        self.nav.step(12.5)
        self.assertFalse(self.nav.ready)
        self.refresh_sensors(13.5)
        self.nav.step(13.5)
        self.assertTrue(self.nav.ready)

    def test_operator_disconnect_stops_and_cancels_even_with_fresh_command(self):
        self.nav.browser_time = 7
        goal = self.nav.goal
        self.nav.step(10)
        self.nav.board.stop.assert_called_once_with()
        goal.handle.cancel_goal_async.assert_called_once_with()
        self.nav.board.send.assert_not_called()
        self.assertIn("ブラウザ", self.nav.detail)

    def test_esp32_stop_and_arm_denial_allow_a_new_explicit_destination(self):
        for reply, stage in ((b"AUTO STOPPED", "ready"), (b"AUTO DENIED", "arming")):
            with self.subTest(reply=reply):
                self.setUp()
                port = Mock()
                port.write.side_effect = len
                port.read.return_value = b"\n" + reply + b"\r\n"
                with patch.object(live.serial, "Serial", return_value=port):
                    self.nav.board = live.Board("test")
                self.nav.board.stage = stage
                old_goal = self.nav.goal
                self.nav.step(10)

                self.assertFalse(self.nav.faulted)
                self.assertEqual(self.nav.state, "停止")
                self.assertIsNone(self.nav.goal)
                self.assertEqual(self.nav.board.stage, "idle")
                old_goal.handle.cancel_goal_async.assert_called_once_with()
                port.write.assert_called_once_with(b"!\nAUTO STOP\n")

                self.nav.result(old_goal, None)
                self.nav.step(10.05)
                self.assertIsNone(self.nav.goal)
                port.write.assert_called_once_with(b"!\nAUTO STOP\n")
                self.nav.start_goal = Mock()
                pose = (2, 3, 0)
                self.nav.submit("go", "b", pose)
                self.nav.step(10.1)
                self.nav.start_goal.assert_called_once_with("b", pose, 10.1)

    def test_lidar_disconnect_stops_without_resending_the_last_command(self):
        self.nav.scan_deadline = 9.45
        self.nav.step(10)
        self.nav.board.stop.assert_called_once_with()
        self.nav.board.send.assert_not_called()
        self.assertIn("LiDAR", self.nav.detail)

    def test_scan_uses_the_shorter_of_measurement_and_receive_deadlines(self):
        reading = SimpleNamespace(header=SimpleNamespace(frame_id="laser"),
                                  angle_min=0.0, angle_increment=.1,
                                  range_min=.1, range_max=4.0, ranges=[2.0])
        self.nav.node = Mock()
        self.nav.node.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000
        self.nav.tf = Mock()
        target_stamp = SimpleNamespace(nanoseconds=1_950_000_000)
        self.nav.tf.lookup_transform.return_value.header.stamp = target_stamp
        self.nav.tf.lookup_transform_full.return_value.transform = SimpleNamespace(
            translation=SimpleNamespace(x=-.2, y=0.0),
            rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
        self.nav.collision_scan_pub = Mock()
        with patch.object(live.time, "monotonic", return_value=10), \
                patch.object(live.Time, "from_msg", side_effect=lambda stamp: stamp):
            reading.header.stamp = SimpleNamespace(nanoseconds=1_900_000_000)
            self.nav.scan(reading)
            self.nav.publish_collision_scan(10)
            self.assertAlmostEqual(self.nav.scan_deadline, 10.45)
            cloud = self.nav.collision_scan_pub.publish.call_args.args[0]
            self.assertIs(cloud.header.stamp, reading.header.stamp)
            self.assertEqual(cloud.header.frame_id, "base_link")
            self.assertAlmostEqual(unpack("<fff", cloud.data)[0], 1.8)
            self.nav.tf.lookup_transform_full.assert_called_once_with(
                "base_link", target_stamp, "laser", reading.header.stamp, "odom")

            delayed = SimpleNamespace(**vars(reading))
            delayed.header = SimpleNamespace(frame_id="laser", stamp=SimpleNamespace(nanoseconds=1_388_000_000))
            self.nav.collision_scans.clear()
            self.nav.scan(delayed)
            self.nav.publish_collision_scan(10)
            self.assertAlmostEqual(self.nav.scan_deadline, 10.088)

            for rejected_stamp in (1_299_000_000, 2_010_000_000, 0):
                rejected = SimpleNamespace(**vars(reading))
                rejected.header = SimpleNamespace(frame_id="laser", stamp=SimpleNamespace(nanoseconds=rejected_stamp))
                self.nav.scan(rejected)
                self.nav.publish_collision_scan(10)
                self.assertAlmostEqual(self.nav.scan_deadline, 10.088)
            self.nav.step(10.05)
            self.nav.board.send.assert_called_once_with(b"NAV DRIVE 500 0 0\n", 10.05)
            self.nav.board.send.reset_mock()
            self.nav.step(10.1)
        self.nav.board.stop.assert_called_once_with()
        self.nav.board.send.assert_not_called()

    def test_collision_scan_uses_a_previous_sample_until_new_odometry_arrives(self):
        previous = SimpleNamespace(nanoseconds=1_700_000_000)
        newest = SimpleNamespace(nanoseconds=1_900_000_000)
        first = SimpleNamespace(header=SimpleNamespace(frame_id="laser", stamp=previous))
        second = SimpleNamespace(header=SimpleNamespace(frame_id="laser", stamp=newest))
        self.nav.collision_scans.extend([(10.1, previous, first), (10.3, newest, second)])
        self.nav.node = Mock()
        self.nav.node.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000
        self.nav.tf = Mock()
        self.nav.tf.lookup_transform_full.return_value.transform = SimpleNamespace(
            translation=SimpleNamespace(x=0.0, y=0.0),
            rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
        self.nav.collision_scan_pub = Mock()
        with patch.object(live.Time, "from_msg", side_effect=lambda stamp: stamp), \
                patch.object(live, "collision_cloud", side_effect=lambda scan, pose: scan):
            self.nav.tf.lookup_transform.return_value.header.stamp = previous
            self.nav.publish_collision_scan(10)
            self.nav.collision_scan_pub.publish.assert_called_once_with(first)
            self.assertEqual(self.nav.scan_deadline, 10.1)
            self.nav.publish_collision_scan(10.05)
            self.nav.collision_scan_pub.publish.assert_called_once_with(first)

            self.nav.tf.lookup_transform.return_value.header.stamp = newest
            self.nav.publish_collision_scan(10.2)
            self.nav.collision_scan_pub.publish.assert_called_with(second)
            self.assertEqual(self.nav.scan_deadline, 10.3)
            self.nav.publish_collision_scan(10.31)
            self.assertEqual(self.nav.collision_scan_pub.publish.call_count, 2)
            self.assertEqual(self.nav.scan_deadline, 10.3)

    def test_collision_cloud_keeps_all_valid_beams_at_full_precision(self):
        reading = SimpleNamespace(header=SimpleNamespace(stamp=object()),
                                  angle_min=0.0, angle_increment=.001, range_min=.1, range_max=4.0,
                                  ranges=[.1998] * 800 + [float("nan"), float("inf"), 0.0, 5.0])
        cloud = live.collision_cloud(reading, (-.1, 0.0, 0.0))
        self.assertEqual(cloud.width, 800)
        self.assertEqual(cloud.row_step, 12 * 800)
        self.assertAlmostEqual(unpack("<fff", cloud.data[:12])[0], .0998)

    def test_lidar_snapshot_keeps_live_points_when_map_transform_is_unavailable(self):
        stamp = SimpleNamespace(nanoseconds=100)
        reading = SimpleNamespace(
            header=SimpleNamespace(stamp=stamp, frame_id="laser"),
            angle_min=0.0, angle_increment=.1, range_min=.1, range_max=4.0, ranges=[2.0])
        mounting = SimpleNamespace(transform=SimpleNamespace(
            translation=SimpleNamespace(x=0.0, y=0.0),
            rotation=SimpleNamespace(x=0.0, y=0.0, z=1.0, w=0.0)))
        self.nav.tf = Mock()
        self.nav.tf.lookup_transform.side_effect = [LookupError(), mounting]
        with patch.object(live.time, "monotonic", return_value=10), \
                patch.object(live.Time, "from_msg", return_value=stamp):
            self.nav.raw_scan(reading)
            self.assertEqual(self.nav.scan_snapshot(),
                             {"state": "live", "points": [[-2.0, 0.0, True]], "pose": None})
        with patch.object(live.time, "monotonic", return_value=11):
            self.assertEqual(self.nav.scan_snapshot(), {"state": "waiting", "points": [], "pose": None})


if __name__ == "__main__":
    unittest.main()
