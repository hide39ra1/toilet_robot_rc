import importlib.util
from pathlib import Path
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
        "sensor_msgs.msg": "LaserScan",
        "std_srvs.srv": "Trigger",
        "tf2_ros": "Buffer TransformException TransformListener",
    }
    modules = {name: SimpleNamespace(**{symbol: Mock() for symbol in names.split()})
               for name, names in imports.items()}
    modules["nav2_msgs.msg"].CollisionMonitorState = SimpleNamespace(STOP=1, DO_NOTHING=0)
    modules["geometry_msgs.msg"].Twist = lambda: SimpleNamespace(
        linear=SimpleNamespace(x=0.0, y=0.0), angular=SimpleNamespace(z=0.0))
    modules["tf2_ros"].TransformException = LookupError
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
        self.nav.start_navigation_when_localized = Mock(return_value=True)
        self.nav.collision_check_pub = Mock()
        self.nav.update_position = Mock()
        self.nav.position, self.nav.confident, self.nav.initial_sent = (1, 2, 0), True, 8
        self.nav.scan_time = self.nav.odom_time = self.nav.browser_time = 10
        self.nav.goal = live.Goal("a", 9, Mock())
        self.nav.command, self.nav.command_time = (.2, 0, 0), 10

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
            self.nav.scan_time = self.nav.odom_time = now
            self.nav.step(now)
            self.assertEqual(self.nav.state, "保護範囲確認中")
            self.assertFalse(self.nav.ready)
        self.nav.scan_time = self.nav.odom_time = 11.25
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
            self.nav.scan_time = self.nav.odom_time = now
            self.nav.step(now)
            self.assertIn("座標変換", self.nav.detail)
            self.nav.obstacle(clear)
            self.nav.step(now + .25)
            self.assertEqual(self.nav.state, "保護範囲確認中")
            self.assertFalse(self.nav.ready)

        self.nav.scan_time = self.nav.odom_time = 11.75
        self.nav.step(11.75)
        self.assertFalse(self.nav.ready)
        self.nav.step(12.25)  # Stale LiDAR interrupts the clearance interval.
        self.nav.scan_time = self.nav.odom_time = 12.5
        self.nav.step(12.5)
        self.assertFalse(self.nav.ready)
        self.nav.scan_time = self.nav.odom_time = 13.5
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

    def test_lidar_disconnect_stops_without_resending_the_last_command(self):
        self.nav.scan_time = 9
        self.nav.step(10)
        self.nav.board.stop.assert_called_once_with()
        self.nav.board.send.assert_not_called()
        self.assertIn("LiDAR", self.nav.detail)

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
