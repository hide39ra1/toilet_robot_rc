import importlib.util
import math
from pathlib import Path
from struct import iter_unpack, pack, unpack
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from nav_config import VEHICLE_LENGTH, VEHICLE_WIDTH
from recovery import approach_hits, escape_direction


def load_live():
    # Stub the ROS transport so these tests also exercise the actual control loop on Windows.
    imports = {
        "rclpy": "",
        "serial": "Serial",
        "action_msgs.msg": "GoalStatus",
        "geometry_msgs.msg": "PoseWithCovarianceStamped Twist",
        "nav2_msgs.action": "ComputePathToPose FollowPath NavigateToPose",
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
    modules["action_msgs.msg"].GoalStatus = SimpleNamespace(STATUS_ABORTED=6, STATUS_SUCCEEDED=4)
    modules["nav2_msgs.action"].FollowPath.Result = SimpleNamespace(
        FAILED_TO_MAKE_PROGRESS=105, NO_VALID_CONTROL=106, PATIENCE_EXCEEDED=104)
    modules["nav2_msgs.action"].ComputePathToPose.Result = SimpleNamespace(START_OCCUPIED=205, NO_VALID_PATH=208)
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
        args = SimpleNamespace(max_forward=.4, max_sideways=.3, max_turn=.5, min_pwm=0.0,
                               length=VEHICLE_LENGTH, width=VEHICLE_WIDTH)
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
        self.nav.controller_time = 10

    def refresh_sensors(self, now):
        self.nav.scan_deadline = now + .45
        self.nav.odom_time = now

    def set_travel_scene(self, *points):
        self.nav.odom_pose = (0, 0, 0)
        self.nav.store = SimpleNamespace(resolution=.05, is_free=lambda *_: True,
                                         cell_pose=lambda *_: {"column": 15, "row": 15, "heading": 0})
        self.nav.latest_collision_cloud = SimpleNamespace(
            data=b"".join(pack("<fff", x, y, 0) for x, y in points))

    def test_adjacent_goal_prefers_pure_lateral_motion_through_collision_monitor(self):
        self.set_travel_scene((.08, -.85), (-.08, -.85))
        self.nav.position = (0, 0, 0)
        self.nav.goal.pose = (.02, -.22, 1.2)
        self.nav.ready = True
        self.nav.command = None
        command = live.Twist()
        command.angular.z = .2
        with patch.object(live.time, "monotonic", return_value=10):
            self.nav.controller_velocity(command)
            corrected = self.nav.collision_check_pub.publish.call_args.args[0]
            self.assertEqual((corrected.linear.x, corrected.linear.y, corrected.angular.z), (0, -.3, 0))
            self.nav.step(10)
            self.nav.board.send.assert_not_called()
            self.nav.velocity(corrected)
            self.nav.step(10)
        self.nav.board.send.assert_called_once_with(b"NAV DRIVE 0 1000 0\n", 10)
        self.assertEqual(self.nav.state, "横移動で位置合わせ中")

    def test_alignment_requires_lateral_clearance_and_preserves_stop_and_final_yaw(self):
        self.set_travel_scene((.08, -.85), (-.08, -.85), (0, -.4))
        self.nav.position = (0, 0, 0)
        self.nav.goal.pose = (.02, -.22, 1.2)
        self.nav.ready = True
        turn = live.Twist()
        turn.angular.z = .2
        with patch.object(live.time, "monotonic", return_value=10):
            self.nav.controller_velocity(turn)
            self.nav.collision_check_pub.publish.assert_called_with(turn)
            self.assertFalse(self.nav.alignment_active)

            self.set_travel_scene((.08, -.85), (-.08, -.85))
            stop = live.Twist()
            self.nav.controller_velocity(stop)
            self.nav.collision_check_pub.publish.assert_called_with(stop)
            self.assertFalse(self.nav.alignment_active)

            self.nav.position = self.nav.goal.pose[:2] + (0,)
            self.nav.controller_velocity(turn)
            self.nav.collision_check_pub.publish.assert_called_with(turn)
            self.assertFalse(self.nav.alignment_active)

    def test_projected_obstacle_pauses_before_contact_and_keeps_the_goal_during_escape(self):
        self.set_travel_scene((.34, .12), (.08, -.85), (-.08, -.85))
        goal = self.nav.goal
        goal.pose = (2, 3, 0)
        self.nav.step(10)
        self.assertEqual(self.nav.state, "障害物接近で停止")
        self.nav.board.send.assert_not_called()
        self.nav.board.stop.assert_called_once_with()
        self.assertIs(self.nav.recovery_goal, goal)
        self.nav.result(goal, None)

        self.set_travel_scene((.34, .12), (.08, -.85))
        self.refresh_sensors(10.75)
        self.nav.step(10.75)
        self.assertEqual(self.nav.state, "退避待ち")
        self.nav.board.send.assert_not_called()

        self.set_travel_scene((.34, .12), (.08, -.85), (-.08, -.85))
        self.nav.step(10.8)
        self.nav.board.send.assert_called_once_with(b"NAV DRIVE 0 800 0\n", 10.8)
        self.assertEqual(self.nav.state, "退避中")
        self.assertIs(self.nav.recovery_goal, goal)

    def test_rotation_uses_the_actual_pwm_and_holds_the_destination_before_retreat(self):
        self.set_travel_scene((.22, .303), (.08, -.85), (-.08, -.85))
        goal = self.nav.goal
        goal.pose = (2, 3, 0)
        self.nav.args.min_pwm = 1.0
        self.nav.command = (0, 0, .06)
        self.nav.step(10)
        self.assertIn("旋回", self.nav.detail)
        self.nav.board.send.assert_not_called()
        self.nav.board.stop.assert_called_once_with()
        self.assertIs(self.nav.recovery_goal, goal)
        self.nav.result(goal, None)
        self.refresh_sensors(10.75)
        self.nav.step(10.75)
        self.nav.board.send.assert_called_once_with(b"NAV DRIVE 0 800 0\n", 10.75)

    def test_narrow_straight_corridor_does_not_require_turning_clearance(self):
        bounds = self.nav.protection
        self.set_travel_scene((.22, .303), (.22, -.303))
        points = self.nav.collision_points(10)
        self.assertEqual(approach_hits(points, (.4, 0, 0), bounds), [])
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                self.assertEqual(approach_hits(points, (0, 0, sign * .625), bounds),
                                 [point for point in points if point[1] * sign > 0])

    def test_rotation_sweeps_map_cells_even_outside_the_live_lidar_sector(self):
        self.set_travel_scene((1, 0))
        self.nav.store.is_free = lambda column, row: (column, row) != (10, 21)
        args = (self.nav.protection, self.nav.store, self.nav.position)
        self.assertEqual(approach_hits([(1, 0)], (.4, 0, 0), *args), [])
        self.assertEqual(approach_hits([(1, 0)], (0, 0, -.625), *args), [])
        self.assertTrue(approach_hits([(1, 0)], (0, 0, .625), *args))

    def test_motor_pwm_is_observed_while_idle_and_reported_with_sent_axes(self):
        port = Mock()
        port.read.side_effect = [
            b"RC: 1500 1995 1996 996 1000 1000 | vx=+1.00 vy=+0.00 wz=+0.00 | SPEED=HIGH "
            b"| STATE=ARMED GATE=READY MOTOR_PWM=ON (1024/1024/1024/1024)\r\n",
            b"RC: 1500 1500 996 996 1000 1000 | vx=+0.00 vy=+0.00 wz=+0.00 | SPEED=LOW "
            b"| STATE=ARMED GATE=READY MOTOR_PWM=ON (1024/205/1024/205)\r\n",
        ]
        port.write.side_effect = len
        with patch.object(live.serial, "Serial", return_value=port):
            board = live.Board("fake")
        board.poll(10)
        self.assertEqual(board.output_snapshot(10), {"axes": None, "pwm": [100] * 4})
        board.stage = "ready"
        board.send(b"NAV DRIVE 600 0 400\n", 10.1)
        board.poll(10.2)
        self.assertEqual(board.output_snapshot(10.2), {"axes": [60.0, 0.0, 40.0], "pwm": [100, 20, 100, 20]})
        self.assertIsNone(board.output_snapshot(11)["pwm"])
        board.stop()
        self.assertIsNone(board.output_snapshot(11)["axes"])

    def test_forward_speed_uses_lidar_odometry_time_and_heading(self):
        def message(stamp, x, y):
            position = SimpleNamespace(x=x, y=y)
            orientation = SimpleNamespace(x=0, y=0, z=math.sqrt(.5), w=math.sqrt(.5))
            return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(nanoseconds=stamp)),
                                   pose=SimpleNamespace(pose=SimpleNamespace(position=position, orientation=orientation)))

        with patch.object(live.Time, "from_msg", side_effect=lambda stamp: stamp):
            self.nav.odom(message(1_000_000_000, 0, 0))
            self.nav.odom(message(1_400_000_000, .24, .20))
            self.assertAlmostEqual(self.nav.forward_speed, .5)
            self.nav.odom(message(2_400_000_000, .24, .25))
            self.assertIsNone(self.nav.forward_speed)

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

    def test_drive_diagnostics_keep_the_detected_point_and_command_stages_after_stop(self):
        self.set_travel_scene((.26, .04), (.9, 0))
        self.nav.goal.pose = (2, 3, 0)
        self.nav.controller_requests_motion = True
        self.nav.monitor_time = 10
        self.nav.board.output_snapshot.return_value = {"axes": None, "pwm": [0] * 4}
        self.nav.initial_pose_pub = Mock()
        self.nav.initial_pose_pub.get_subscription_count.return_value = 1
        with patch.object(live.time, "monotonic", return_value=10):
            self.nav.obstacle(SimpleNamespace(action_type=1, polygon_name="stop_zone"))
            self.nav.step(10)
            diagnostic = self.nav.snapshot()["diagnostics"]
        self.assertIsNone(diagnostic["current"])
        self.assertIn("前26 cm・左4 cm", diagnostic["last_stop"]["reason"])
        self.assertEqual(diagnostic["last_stop"]["nav2"], "走行指令")
        self.assertEqual(diagnostic["last_stop"]["monitor"], "停止指令")
        self.assertEqual(diagnostic["last_stop"]["board"], "ready")
        self.nav.board.stop.assert_called_once_with()
        self.nav.board.send.assert_not_called()

    def test_invalid_collision_source_keeps_destination_until_the_monitor_recovers(self):
        goal = self.nav.goal
        goal.pose = (2, 3, 0)
        stop = SimpleNamespace(action_type=1, polygon_name="invalid source")
        clear = SimpleNamespace(action_type=0, polygon_name="")
        self.nav.start_goal = Mock()
        self.nav.obstacle(stop)
        self.nav.step(10)
        self.assertIs(self.nav.recovery_goal, goal)
        self.assertIn("座標変換", self.nav.detail)
        self.nav.board.stop.assert_called_once_with()
        goal.handle.cancel_goal_async.assert_called_once_with()
        self.nav.result(goal, None)

        for now, event in ((10.25, clear), (10.5, stop), (10.75, clear), (11.5, None)):
            if event is not None:
                self.nav.obstacle(event)
            self.refresh_sensors(now)
            self.nav.step(now)
            self.assertIs(self.nav.recovery_goal, goal)
            self.assertIn("座標変換", self.nav.detail)
            self.nav.start_goal.assert_not_called()
            self.nav.board.send.assert_not_called()

        self.refresh_sensors(11.75)
        self.nav.step(11.75)
        self.nav.start_goal.assert_called_once_with("a", goal.pose, 11.75)
        self.nav.board.send.assert_not_called()

    def test_zero_motor_command_is_displayed_as_waiting_to_depart(self):
        self.nav.command = (0, 0, 0)
        self.nav.step(10)
        self.nav.board.send.assert_called_once_with(b"NAV DRIVE 0 0 0\n", 10)
        self.assertEqual(self.nav.state, "発進待ち")

    def test_controller_zeros_keep_the_robot_stopped_if_the_monitor_suppresses_repeated_zeros(self):
        stop = live.Twist()
        late_motion = live.Twist()
        late_motion.linear.x = .2
        for now in (10.05, 10.25, 10.45, 10.65, 10.85, 11.05):
            self.refresh_sensors(now)
            with patch.object(live.time, "monotonic", return_value=now):
                self.nav.controller_velocity(stop)
                self.nav.velocity(late_motion)
                self.nav.step(now)
        self.assertEqual(self.nav.state, "発進待ち")
        self.assertIsNotNone(self.nav.goal)
        self.assertEqual(self.nav.board.send.call_count, 6)
        for sent in self.nav.board.send.call_args_list:
            self.assertEqual(sent.args[0], b"NAV DRIVE 0 0 0\n")

    def test_velocity_timeout_stops_and_retries_the_same_goal_with_the_failed_topic_visible(self):
        for controller_age, monitored_age, topic in ((.30, .05, "/cmd_vel_dwb"), (.05, .30, "/cmd_vel")):
            with self.subTest(topic=topic):
                self.setUp()
                now = 10.3
                goal = self.nav.goal
                goal.pose = (2, 3, 0)
                self.nav.start_goal = Mock()
                self.nav.controller_time = now - controller_age
                self.nav.command_time = now - monitored_age
                self.refresh_sensors(now)
                self.nav.step(now)
                self.assertEqual(self.nav.state, "速度指令待ち")
                self.assertTrue(self.nav.detail.endswith(f"（{topic}）"))
                self.assertIs(self.nav.recovery_goal, goal)
                self.nav.board.stop.assert_called_once_with()
                self.nav.board.send.assert_not_called()
                goal.handle.cancel_goal_async.assert_called_once_with()

                self.nav.result(goal, None)
                self.refresh_sensors(11.1)
                self.nav.step(11.1)
                self.nav.start_goal.assert_called_once_with("a", goal.pose, 11.1)
                self.nav.board.send.assert_not_called()

    def test_stall_keeps_destination_for_retry_and_then_holds_after_the_limit(self):
        goal = self.nav.goal
        goal.pose = (2, 3, 0)
        outcome = SimpleNamespace(status=6, result=SimpleNamespace(error_code=105, error_msg="stalled"))
        with patch.object(live.time, "monotonic", return_value=10):
            self.nav.result(goal, Mock(result=Mock(return_value=outcome)))
        self.assertIs(self.nav.recovery_goal, goal)
        self.nav.board.stop.assert_called_once_with()
        self.nav.start_goal = Mock()
        self.refresh_sensors(10.5)
        self.nav.step(10.5)
        self.nav.start_goal.assert_not_called()
        self.refresh_sensors(11)
        self.nav.step(11)
        self.nav.start_goal.assert_called_once_with("a", goal.pose, 11)

        self.nav.recovery_goal = goal
        self.nav.retry_count = live.RECOVERY_ATTEMPTS
        self.nav.start_goal.reset_mock()
        self.nav.step(11.1)
        self.assertIs(self.nav.recovery_goal, goal)
        self.assertEqual(self.nav.state, "走行保留中")
        self.nav.start_goal.assert_not_called()
        self.assertTrue(self.nav.retry_available())
        with patch.object(live.time, "monotonic", return_value=11.1):
            self.nav.submit("retry")
        self.nav.step(11.15)
        self.nav.start_goal.assert_called_once_with("a", goal.pose, 11.15)

    def test_wall_escape_moves_away_then_replans_the_same_destination(self):
        goal = self.nav.goal
        goal.pose = (2, 3, 0)
        # Wall on the left with live returns on both sides of the proposed rightward direction.
        self.set_travel_scene((0, .24), (.08, -.85), (-.08, -.85))
        self.nav.obstacle(SimpleNamespace(action_type=1, polygon_name="stop_zone"))
        self.nav.step(10)
        self.assertIs(self.nav.recovery_goal, goal)
        self.nav.result(goal, None)
        self.refresh_sensors(10.75)
        self.nav.step(10.75)
        self.nav.board.send.assert_called_once_with(b"NAV DRIVE 0 800 0\n", 10.75)
        self.nav.odom_pose = (0, -.09, 0)
        self.nav.step(10.8)
        self.assertIsNone(self.nav.escape)
        self.assertEqual(self.nav.board.stop.call_count, 2)
        self.nav.board.send.assert_called_once()

        self.nav.obstacle(SimpleNamespace(action_type=0, polygon_name=""))
        self.nav.start_goal = Mock()
        for now in (11.0, 11.25, 11.5, 11.75):
            self.nav.browser_time = now
            self.refresh_sensors(now)
            self.nav.step(now)
            self.nav.start_goal.assert_not_called()
        self.refresh_sensors(12.0)
        self.nav.step(12.0)
        self.nav.start_goal.assert_called_once_with("a", goal.pose, 12.0)

    def test_escape_rejects_a_new_live_obstacle_or_nonfree_map_cells(self):
        points = [(0, .24), (.08, -.85), (-.08, -.85)]
        store = SimpleNamespace(resolution=.05, is_free=lambda *_: True,
                                cell_pose=lambda *_: {"column": 15, "row": 15, "heading": 0})
        args = (store, (0, 0, 0), VEHICLE_LENGTH, VEHICLE_WIDTH)
        self.assertEqual(escape_direction(points, *args), (0, -1))
        self.assertIsNone(escape_direction([*points, (0, -.42)], *args))
        self.assertIsNone(escape_direction(points[:2], *args))
        store.is_free = lambda column, row: row < 23
        self.assertIsNone(escape_direction(points, *args))

    def test_manual_input_cancels_a_destination_while_esp32_is_idle(self):
        port = Mock()
        port.read.return_value = (
            b"RC: 1500 1750 996 996 1000 1000 | vx=+0.20 vy=+0.00 wz=+0.00 | SPEED=LOW "
            b"| CH4=IGNORED CH5=OFF HORIZONTAL=LATERAL | INPUT=NONE CH=0\n")
        with patch.object(live.serial, "Serial", return_value=port):
            self.nav.board = live.Board("test")
        self.nav.recovery_goal, self.nav.goal = self.nav.goal, None
        self.nav.step(10)
        self.assertIsNone(self.nav.recovery_goal)
        self.assertEqual(self.nav.state, "停止")
        port.write.assert_not_called()

    def test_ch5_on_with_centered_sticks_does_not_cancel_a_destination(self):
        port = Mock()
        port.read.return_value = (
            b"RC: 1500 1500 996 996 2000 1000 | vx=+0.00 vy=+0.00 wz=-0.00 | SPEED=LOW "
            b"| CH4=IGNORED CH5=ON HORIZONTAL=ROTATION | INPUT=NONE CH=0\n")
        with patch.object(live.serial, "Serial", return_value=port):
            board = live.Board("test")
        self.assertIsNone(board.poll(10, watch_manual=True))
        port.read.return_value = port.read.return_value.replace(b"wz=-0.00", b"wz=+0.20")
        self.assertIn("ラジコン操作", board.poll(10.1, watch_manual=True))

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
            self.nav.published_collision_frame = None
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

    def test_collision_relay_does_not_replace_a_fresh_cloud_with_an_older_scan(self):
        older = SimpleNamespace(nanoseconds=1_700_000_000)
        newer = SimpleNamespace(nanoseconds=1_900_000_000)
        self.nav.collision_scans.extend((10.4, stamp, SimpleNamespace(header=SimpleNamespace(frame_id="laser")))
                                        for stamp in (older, newer))
        self.nav.published_collision_frame = (newer.nanoseconds, newer.nanoseconds)
        self.nav.node = Mock()
        self.nav.node.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000
        self.nav.tf = Mock()
        self.nav.tf.lookup_transform.return_value.header.stamp = SimpleNamespace(nanoseconds=1_950_000_000)
        self.nav.tf.lookup_transform_full.side_effect = [LookupError(), Mock()]
        self.nav.collision_scan_pub = Mock()
        with patch.object(live.Time, "from_msg", side_effect=lambda stamp: stamp), \
                patch.object(live.time, "monotonic", return_value=10.1):
            self.nav.collision_tick()
        self.nav.tf.lookup_transform_full.assert_called_once()
        self.nav.collision_scan_pub.publish.assert_not_called()
        self.assertEqual(self.nav.published_collision_frame[0], newer.nanoseconds)

    def test_collision_cloud_keeps_all_valid_beams_at_full_precision(self):
        reading = SimpleNamespace(header=SimpleNamespace(stamp=object()),
                                  angle_min=0.0, angle_increment=math.tau / 800, range_min=.1, range_max=4.0,
                                  ranges=[.1998] * 800 + [float("nan"), float("inf"), 0.0, 5.0])
        cloud = live.collision_cloud(reading, (-.1, 0.0, 0.0))
        self.assertEqual(cloud.width, 800)
        self.assertEqual(cloud.row_step, 12 * 800)
        self.assertAlmostEqual(unpack("<fff", cloud.data[:12])[0], .0998)
        self.assertAlmostEqual(min(x for x, _, _ in iter_unpack("<fff", cloud.data)), -.2998)

    def test_lidar_snapshot_keeps_live_points_when_map_transform_is_unavailable(self):
        stamp = SimpleNamespace(nanoseconds=100)
        reading = SimpleNamespace(
            header=SimpleNamespace(stamp=stamp, frame_id="laser"),
            angle_min=0.0, angle_increment=.1, range_min=.1, range_max=4.0, ranges=[2.0])
        mounting = SimpleNamespace(transform=SimpleNamespace(
            translation=SimpleNamespace(x=-.22, y=.20),
            rotation=SimpleNamespace(x=0.0, y=0.0, z=1.0, w=0.0)))
        self.nav.tf = Mock()
        self.nav.tf.lookup_transform.side_effect = [LookupError(), mounting]
        with patch.object(live.time, "monotonic", return_value=10), \
                patch.object(live.Time, "from_msg", return_value=stamp):
            self.nav.raw_scan(reading)
            self.assertEqual(self.nav.scan_snapshot(),
                             {"state": "live", "points": [[-2.22, .20, False]], "pose": None,
                              "sensor": (-.22, .20)})
        with patch.object(live.time, "monotonic", return_value=11):
            self.assertEqual(self.nav.scan_snapshot(), {"state": "waiting", "points": [], "pose": None})


if __name__ == "__main__":
    unittest.main()
