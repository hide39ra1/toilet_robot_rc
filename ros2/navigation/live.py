"""Run the navigation stack and bridge its admitted velocity commands to the ESP32."""

from array import array
from collections import deque
from contextlib import ExitStack
from dataclasses import dataclass
import math
from pathlib import Path
import re
from struct import iter_unpack, pack
import subprocess
from tempfile import TemporaryDirectory
from threading import RLock, Thread
import time

import rclpy
import serial
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from nav_config import COLLISION_SCAN_MAX_AGE, COLLISION_SCAN_TOPIC, parameters
from protocol import command_axes, drive_command, estimated_motion
from recovery import (ESCAPE_DISTANCE, ESCAPE_DURATION, ESCAPE_PWM, alignment_direction, approach_hits,
                      escape_direction, inside, protected_footprint)
from runtime import stop_ros_group
from scan_view import projected_beams, scan_points


HERE = Path(__file__).resolve().parent
COLLISION_CLEAR_SECONDS = 1.0
SCAN_RECEIVE_TIMEOUT = 0.45
COLLISION_RELAY_PERIOD = 0.02
VELOCITY_TIMEOUT = 0.25
RECOVERY_ATTEMPTS = 3
RC_MOTION = re.compile(rb"^RC: .*? \| vx=([+-]\d+\.\d+) vy=([+-]\d+\.\d+) wz=([+-]\d+\.\d+) \|")
RC_MOTOR_PWM = re.compile(rb"\bMOTOR_PWM=(?:ON|ZERO) \((\d+)/(\d+)/(\d+)/(\d+)\)")
ESP32_PWM_FULL = 1024


def planar_pose(position, rotation):
    yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                     1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
    result = (position.x, position.y, yaw)
    return result if all(map(math.isfinite, result)) else None


def collision_cloud(scan, pose):
    data = b"".join(pack("<fff", x, y, 0.0) for x, y in projected_beams(scan, pose))
    if not data:
        return None
    cloud = PointCloud2()
    cloud.header.frame_id, cloud.header.stamp = "base_link", scan.header.stamp
    cloud.fields = [PointField(name=axis, offset=offset, datatype=PointField.FLOAT32, count=1)
                    for axis, offset in zip("xyz", (0, 4, 8))]
    cloud.height, cloud.width = 1, len(data) // 12
    cloud.point_step, cloud.row_step = 12, len(data)
    cloud.is_bigendian, cloud.is_dense = False, True
    cloud.data = array("B", data)
    return cloud


class Board:
    def __init__(self, address):
        self.serial = serial.Serial(address, 115200, timeout=0, write_timeout=0.08, exclusive=True)
        self.buffer = b""
        self.stage = "idle"
        self.arm_time = 0.0
        self.drive_axes = self.motor_pwm = None
        self.motor_pwm_time = float("-inf")

    def stop(self):
        self.drive_axes = None
        if self.stage != "idle":
            self.stage = "idle"
            self.write(b"!\nAUTO STOP\n")

    def write(self, data):
        if self.serial.write(data) != len(data):
            raise OSError("ESP32への書き込みが途中で切れました")

    def close(self):
        try:
            self.stop()
        finally:
            self.serial.close()

    def poll(self, now, watch_manual=False):
        *lines, self.buffer = (self.buffer + self.serial.read(4096)).split(b"\n")
        self.buffer = self.buffer[-384:]
        for line in reversed(lines):
            match = RC_MOTION.match(line)
            if not match:
                continue
            pwm = RC_MOTOR_PWM.search(line)
            if pwm is not None:
                duties = tuple(map(int, pwm.groups()))
                if all(duty <= ESP32_PWM_FULL for duty in duties):
                    self.motor_pwm = [round(duty * 100 / ESP32_PWM_FULL) for duty in duties]
                    self.motor_pwm_time = now
            if watch_manual and b"INPUT=NONE " in line and any(map(float, match.groups())):
                return "ラジコン操作で自動走行を停止しました"
            break
        if self.stage == "idle":
            return
        replies = {line.rstrip(b"\r") for line in lines}
        if b"AUTO STOPPED" in replies:
            return "ESP32で自動走行が解除されました。スティックを中立に戻して行き先を選び直してください"
        if b"AUTO DENIED" in replies:
            return "ESP32が発進を許可しませんでした。スティックを中立に戻して行き先を選び直してください"
        if b"AUTO ARMED" in replies:
            self.stage = "ready"
        if self.stage == "arming" and now - self.arm_time >= 0.22:
            raise OSError("ESP32の発進許可が返りませんでした。check_esp32.pyで応答を確認してください")

    def send(self, command, now):
        if self.stage == "idle":
            if command == b"NAV DRIVE 0 0 0\n":
                return
            self.serial.reset_input_buffer()
            self.buffer = b""
            self.arm_time = now
            self.stage = "arming"
            self.write(b"\nNAV ARM\n")
        elif self.stage == "ready":
            self.write(command)
            self.drive_axes = [axis / 10 for axis in command_axes(command)]

    def output_snapshot(self, now):
        return {"axes": self.drive_axes, "pwm": self.motor_pwm if now - self.motor_pwm_time < 0.65 else None}


@dataclass(eq=False)
class Goal:
    name: str
    sent: float
    handle: object = None
    pose: tuple = None
    origin: tuple = None


@dataclass
class Escape:
    direction: tuple
    origin: tuple
    deadline: float


class LiveNavigation:
    def __init__(self, args, map_path, store=None):
        self.args, self.map_path = args, map_path
        self.store = store
        self.limits = (args.max_forward, args.max_sideways, args.max_turn)
        self.protection = protected_footprint(args.length, args.width)
        self.lock = RLock()
        self.state = "起動中"
        self.detail = "LiDARとNav2の起動を待っています"
        self.pending = self.goal = self.initial_sent = None
        self.recovery_goal = self.escape = None
        self.recovery_reason = ""
        self.approach_command = None
        self.alignment_active = False
        self.retry_after = 0.0
        self.retry_count = self.escape_count = 0
        self.retiring = set()
        self.command = self.position = self.confident = None
        self.controller_time = float("-inf")
        self.controller_requests_motion = False
        self.monitor_time = float("-inf")
        self.monitor_requests_motion = False
        self.last_stop = None
        self.path = []
        self.raw_scans = deque(maxlen=8)
        self.collision_scans = deque(maxlen=8)
        self.published_collision_frame = None
        self.latest_collision_cloud = self.odom_pose = None
        self.speed_anchor = self.forward_speed = None
        self.scan_deadline = self.odom_time = self.command_time = self.browser_time = 0.0
        self.nav_checked = self.nav_requested = float("-inf")
        self.nav_state_request = None
        self.nav_start_request = self.nav_start_sent = None
        self.last_collision_check = float("-inf")
        self.block_reason = None
        self.wall_blocked = False
        self.collision_clear = True
        self.collision_clear_since = None
        self.ready = self.faulted = False
        self.board = self.stack = self.executor = self.thread = self.node = self.temporary = None
        self.initialized = False

    def __enter__(self):
        try:
            self.temporary = TemporaryDirectory(prefix="toilet-nav2-")
            config = Path(self.temporary.name) / "nav2.yaml"
            config.write_text(yaml.safe_dump(parameters(self.args, self.map_path)), encoding="utf-8")
            self.board = Board(self.args.serial)
            logfile = self.map_path.parent / "navigation.log"
            with logfile.open("ab") as log:
                self.stack = subprocess.Popen(
                    ["ros2", "launch", str(HERE / "stack.launch.py"),
                     f"params:={config}", f"lidar:={self.args.lidar}"],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                )
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            self.initialized = True
            self.node = rclpy.create_node("toilet_navigation_operator")
            self.client = ActionClient(self.node, NavigateToPose, "/navigate_to_pose")
            self.nav_state = self.node.create_client(Trigger, "/lifecycle_manager/is_active")
            self.nav_start = self.node.create_client(ManageLifecycleNodes, "/lifecycle_manager/manage_nodes")
            self.initial_pose_pub = self.node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
            self.collision_check_pub = self.node.create_publisher(Twist, "/cmd_vel_nav", 1)
            self.collision_scan_pub = self.node.create_publisher(PointCloud2, COLLISION_SCAN_TOPIC, 1)
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self.node)
            self.node.create_subscription(LaserScan, "/scan", self.scan, qos_profile_sensor_data)
            self.node.create_subscription(LaserScan, "/scan_raw", self.raw_scan, qos_profile_sensor_data)
            self.node.create_subscription(Odometry, "/odom_rf2o", self.odom, qos_profile_sensor_data)
            self.node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.localize, 10)
            self.node.create_subscription(Twist, "/cmd_vel_dwb", self.controller_velocity, 1)
            self.node.create_subscription(Twist, "/cmd_vel", self.velocity, 1)
            self.node.create_subscription(CollisionMonitorState, "/collision_monitor_state", self.obstacle, 10)
            self.node.create_subscription(NavPath, "/plan", self.plan, 10)
            self.node.create_timer(COLLISION_RELAY_PERIOD, self.collision_tick)
            self.node.create_timer(0.05, self.tick)
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            self.thread = Thread(target=self.spin, daemon=True)
            self.thread.start()
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def __exit__(self, *_):
        with ExitStack() as cleanup:
            if self.temporary:
                cleanup.callback(self.temporary.cleanup)
            if self.stack:
                cleanup.callback(stop_ros_group, self.stack)
            if self.board:
                cleanup.callback(self.board.close)
            with self.lock:
                self.faulted = True
                self.finish("停止", "操作画面を終了しました")
            if self.executor:
                self.executor.shutdown(timeout_sec=1.0)
            if self.thread:
                self.thread.join(timeout=1.0)
            if self.node:
                self.node.destroy_node()
            if self.initialized:
                rclpy.try_shutdown()

    def spin(self):
        try:
            self.executor.spin()
        except Exception as error:
            with self.lock:
                self.faulted = True
                self.finish("停止", str(error))

    def scan(self, message):
        received = time.monotonic()
        stamp = Time.from_msg(message.header.stamp)
        age = (self.node.get_clock().now().nanoseconds - stamp.nanoseconds) / 1e9
        if stamp.nanoseconds <= 0 or not 0 <= age < COLLISION_SCAN_MAX_AGE:
            return
        deadline = received + min(SCAN_RECEIVE_TIMEOUT, COLLISION_SCAN_MAX_AGE - age)
        self.collision_scans.append((deadline, stamp, message))

    def collision_tick(self):
        if not self.faulted:
            self.publish_collision_scan(time.monotonic())

    def publish_collision_scan(self, now):
        if not self.collision_scans:
            return
        try:
            latest = self.tf.lookup_transform("odom", "base_link", Time())
        except TransformException:
            return
        target_stamp = Time.from_msg(latest.header.stamp)
        ros_now = self.node.get_clock().now().nanoseconds
        age = (ros_now - target_stamp.nanoseconds) / 1e9
        if target_stamp.nanoseconds <= 0 or not 0 <= age < COLLISION_SCAN_MAX_AGE:
            return
        for deadline, stamp, scan in reversed(self.collision_scans):
            if now >= deadline or stamp.nanoseconds > target_stamp.nanoseconds:
                continue
            frame = (stamp.nanoseconds, target_stamp.nanoseconds)
            if frame == self.published_collision_frame:
                return
            if (self.published_collision_frame is not None and now < self.scan_deadline
                    and frame[0] < self.published_collision_frame[0]):
                continue
            # Use only measured transforms at both ends and let tf2 interpolate without waiting.
            try:
                transform = self.tf.lookup_transform_full("base_link", target_stamp, scan.header.frame_id,
                                                          stamp, "odom").transform
            except TransformException:
                continue
            pose = planar_pose(transform.translation, transform.rotation)
            cloud = collision_cloud(scan, pose) if pose is not None else None
            if cloud is None:
                continue
            self.collision_scan_pub.publish(cloud)
            self.published_collision_frame = frame
            self.latest_collision_cloud = cloud
            self.scan_deadline = deadline
            return

    def raw_scan(self, message):
        with self.lock:
            self.raw_scans.append((time.monotonic(), message))

    def scan_snapshot(self):
        # Release the navigation lock before querying transforms or projecting points.
        with self.lock:
            samples = tuple(self.raw_scans)
            initialized = self.initial_sent
        now = time.monotonic()
        fresh = [(received, scan) for received, scan in samples if now - received <= 0.6]
        if not fresh:
            return {"state": "waiting", "points": [], "pose": None}
        _, scan = fresh[-1]
        pose = None
        if initialized is not None:
            for received, candidate in reversed(fresh):
                stamp = Time.from_msg(candidate.header.stamp)
                if received < initialized or stamp.nanoseconds == 0:
                    continue
                try:
                    frame = self.tf.lookup_transform("map", "base_link", stamp).transform
                except TransformException:
                    continue
                pose = planar_pose(frame.translation, frame.rotation)
                if pose is not None:
                    scan = candidate
                    break
        try:
            sensor = self.tf.lookup_transform("base_link", scan.header.frame_id, Time()).transform
        except TransformException:
            return {"state": "mounting", "points": [], "pose": None}
        mounting = planar_pose(sensor.translation, sensor.rotation)
        if mounting is None or not all(map(math.isfinite, (scan.angle_min, scan.angle_increment))):
            return {"state": "mounting", "points": [], "pose": None}
        return {"state": "live", "points": scan_points(scan, mounting), "pose": pose, "sensor": mounting[:2]}

    def odom(self, message):
        pose = planar_pose(message.pose.pose.position, message.pose.pose.orientation)
        if pose is not None:
            self.odom_time = time.monotonic()
            self.odom_pose = pose
            stamp = Time.from_msg(message.header.stamp).nanoseconds
            if stamp <= 0:
                self.speed_anchor = self.forward_speed = None
                return
            if self.speed_anchor is None:
                self.speed_anchor = (stamp, pose)
                return
            before, (x, y, yaw) = self.speed_anchor
            elapsed = (stamp - before) / 1e9
            if elapsed < 0 or elapsed > 0.8:
                self.speed_anchor, self.forward_speed = (stamp, pose), None
            elif elapsed >= 0.3:
                self.forward_speed = ((pose[0] - x) * math.cos(yaw) + (pose[1] - y) * math.sin(yaw)) / elapsed
                self.speed_anchor = (stamp, pose)

    def localize(self, message):
        cov = message.pose.covariance
        self.confident = all(0 <= cov[index] <= limit for index, limit in ((0, 0.25), (7, 0.25), (35, 0.30)))

    def collision_points(self, now):
        if self.latest_collision_cloud is None or now >= self.scan_deadline:
            return []
        return [(x, y) for x, y, _ in iter_unpack("<fff", self.latest_collision_cloud.data)]

    def controller_velocity(self, message):
        # Apply final alignment before Collision Monitor, which still filters the actual command.
        if not self.goal or not self.goal.handle or self.faulted:
            return
        now = time.monotonic()
        self.controller_time = now
        self.controller_requests_motion = any((message.linear.x, message.linear.y, message.angular.z))
        self.alignment_active = False
        if not self.controller_requests_motion:
            # Collision Monitor can stop publishing repeated zero commands.
            self.command, self.command_time = (0.0, 0.0, 0.0), now
        elif self.ready and self.goal.pose is not None and self.position is not None:
            direction = alignment_direction(self.collision_points(now), self.store,
                                            self.position, self.goal.pose, self.args.length, self.args.width)
            if direction is not None:
                message = Twist()
                message.linear.y = direction[1] * self.limits[1]
                self.alignment_active = True
        self.collision_check_pub.publish(message)

    def velocity(self, message):
        if self.goal and self.goal.handle:
            command = (message.linear.x, message.linear.y, message.angular.z)
            self.monitor_time = time.monotonic()
            self.monitor_requests_motion = any(command)
            if self.controller_requests_motion or not self.monitor_requests_motion:
                self.command, self.command_time = command, self.monitor_time

    def obstacle(self, message):
        with self.lock:
            self.collision_clear = message.action_type != CollisionMonitorState.STOP
            self.wall_blocked = not self.collision_clear and message.polygon_name == "stop_zone"
            if self.collision_clear:
                return
            self.ready = False
            self.collision_clear_since = None
            if message.polygon_name == "invalid source":
                self.block_reason = "衝突監視用のLiDARデータまたは座標変換が不安定です"
            else:
                self.block_reason = "停止領域で障害物を検出しました"
                if self.wall_blocked:
                    points = self.collision_points(time.monotonic())
                    nearest = min((point for point in points if inside(point, self.protection)),
                                  key=lambda point: math.hypot(*point), default=None)
                    if nearest is not None:
                        x, y = nearest
                        fore = "前" if x >= 0 else "後ろ"
                        side = "左" if y >= 0 else "右"
                        self.block_reason += f"（機体中心から{fore}{abs(x)*100:.0f} cm・{side}{abs(y)*100:.0f} cm）"

    def confirm_collision_clearance(self, now, sensors_ready):
        if not sensors_ready or not self.collision_clear:
            self.collision_clear_since = None
        elif self.block_reason is not None:
            if self.collision_clear_since is None:
                self.collision_clear_since = now
            elif now - self.collision_clear_since >= COLLISION_CLEAR_SECONDS:
                self.block_reason = None
                self.collision_clear_since = None

    def plan(self, message):
        if self.goal and message.header.frame_id == "map":
            poses = message.poses
            self.path = [(p.pose.position.x, p.pose.position.y) for p in poses[::max(1, len(poses)//250)]
                         if math.isfinite(p.pose.position.x) and math.isfinite(p.pose.position.y)]

    def command_status(self, now):
        def signal(received, requests_motion):
            if not math.isfinite(received):
                return "未受信"
            if now - received > VELOCITY_TIMEOUT:
                return "途絶"
            return "走行指令" if requests_motion else "停止指令"

        return {"nav2": signal(self.controller_time, self.controller_requests_motion),
                "monitor": signal(self.monitor_time, self.monitor_requests_motion),
                "board": self.board.stage}

    def snapshot(self):
        with self.lock:
            destination = self.goal or self.recovery_goal
            now = time.monotonic()
            output = self.board.output_snapshot(now)
            output["forward_speed"] = self.forward_speed if now - self.odom_time < 0.65 else None
            return {"state": self.state, "detail": self.detail, "ready": self.ready and not self.faulted,
                    "initial_available": not self.faulted and self.initial_pose_pub.get_subscription_count() > 0,
                    "retry_available": self.retry_available(),
                    "busy": destination is not None or self.pending is not None or bool(self.retiring),
                    "goal": destination.name if destination else None, "robot": self.position,
                    "path": list(self.path), "output": output,
                    "diagnostics": {"current": self.command_status(now) if self.goal else None,
                                    "last_stop": self.last_stop}}

    def retry_available(self):
        return (self.recovery_goal is not None and self.escape is None and self.pending is None
                and not self.retiring and not self.faulted
                and (self.state == "走行保留中"
                     or self.state == "退避待ち" and self.escape_count >= RECOVERY_ATTEMPTS))

    def submit(self, action, name=None, pose=None):
        with self.lock:
            if action == "retry":
                if not self.retry_available():
                    raise ValueError("再試行できる行き先がありません")
            elif action != "stop" and (self.faulted or self.goal or self.recovery_goal or self.pending or self.retiring):
                raise ValueError("停止してから次の操作を行ってください")
            if action == "go" and not self.ready:
                raise ValueError("自己位置とLiDARを確認し、準備完了になってから発進してください")
            if action == "initial" and self.initial_pose_pub.get_subscription_count() == 0:
                raise ValueError("AMCLの起動後に初期位置を設定してください")
            if action in ("initial", "go"):
                self.last_stop = None
            self.pending = (action, name, pose)
            self.browser_time = time.monotonic()

    def browser_heartbeat(self):
        with self.lock:
            self.browser_time = time.monotonic()

    def set_pose(self, target, values):
        x, y, yaw = values
        target.position.x, target.position.y = x, y
        target.orientation.z, target.orientation.w = math.sin(yaw/2), math.cos(yaw/2)

    def initialize(self, pose, now):
        if self.initial_pose_pub.get_subscription_count() == 0:
            self.state, self.detail = "起動中", "AMCLの起動後に初期位置を設定してください"
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id, msg.header.stamp = "map", self.node.get_clock().now().to_msg()
        self.set_pose(msg.pose.pose, pose)
        msg.pose.covariance[0], msg.pose.covariance[7], msg.pose.covariance[35] = 0.04, 0.04, 0.07
        self.confident = None
        self.initial_sent = now
        self.ready = False
        self.state, self.detail = "位置確認中", "ステーションでの自己位置を確認しています"
        self.initial_pose_pub.publish(msg)

    def start_goal(self, name, pose, now):
        goal = Goal(name, now, pose=pose, origin=self.position)
        self.goal = goal
        self.recovery_reason = ""
        self.path, self.command = [], None
        self.controller_time = float("-inf")
        self.controller_requests_motion = False
        self.monitor_time = float("-inf")
        self.monitor_requests_motion = False
        self.alignment_active = False
        self.state, self.detail = "経路計算中", ""
        message = NavigateToPose.Goal()
        message.pose.header.frame_id, message.pose.header.stamp = "map", self.node.get_clock().now().to_msg()
        self.set_pose(message.pose.pose, pose)
        self.client.send_goal_async(message).add_done_callback(lambda future: self.accepted(goal, future))

    def accepted(self, goal, future):
        with self.lock:
            handle = future.result()
            if self.goal is not goal:
                if handle and handle.accepted:
                    handle.get_result_async().add_done_callback(lambda result: self.result(goal, result))
                    handle.cancel_goal_async()
                else:
                    self.retiring.discard(goal)
                return
            if not handle or not handle.accepted:
                self.finish("停止", "Nav2が地点を受け付けませんでした。navigation.logを確認してください")
                return
            goal.handle = handle
            handle.get_result_async().add_done_callback(lambda result: self.result(goal, result))

    def result(self, goal, future):
        with self.lock:
            if self.goal is not goal:
                self.retiring.discard(goal)
                return
            outcome = future.result()
            if outcome and outcome.status == GoalStatus.STATUS_SUCCEEDED:
                self.finish("到着", "", cancel=False)
            elif outcome and outcome.status == GoalStatus.STATUS_ABORTED and outcome.result.error_code in (
                    FollowPath.Result.FAILED_TO_MAKE_PROGRESS, FollowPath.Result.NO_VALID_CONTROL,
                    FollowPath.Result.PATIENCE_EXCEEDED, ComputePathToPose.Result.START_OCCUPIED,
                    ComputePathToPose.Result.NO_VALID_PATH):
                self.postpone_goal(time.monotonic(), "経路再計算待ち", outcome.result.error_msg, cancel=False)
            else:
                self.finish("停止", "経路を完了できませんでした。通路と自己位置を確認してください", cancel=False)

    def postpone_goal(self, now, state, detail, cancel=True, approach=None):
        goal = self.goal
        self.finish(state, detail, cancel, retain=goal.pose is not None)
        if goal.pose is not None and not self.faulted:
            if goal.origin is not None and self.position is not None:
                before = math.dist(goal.origin[:2], goal.pose[:2])
                after = math.dist(self.position[:2], goal.pose[:2])
                if before - after >= 0.35:
                    self.retry_count = self.escape_count = 0
            self.recovery_goal = goal
            self.recovery_reason = detail
            self.retry_after = now + 0.7
            self.approach_command = approach

    def finish(self, state, detail, cancel=True, retain=False, record_stop=True):
        if record_stop and detail and self.board and self.goal:
            self.last_stop = {"reason": detail, **self.command_status(time.monotonic())}
        try:
            if self.board:
                self.board.stop()
        except OSError as error:
            detail = f"{detail} USB停止指令の送信に失敗しました: {error}"
            self.faulted = True
        goal, self.goal = self.goal, None
        self.command = None
        self.alignment_active = False
        self.path = []
        self.escape = None
        if not retain:
            self.recovery_goal = None
            self.recovery_reason = ""
            self.approach_command = None
            self.retry_count = self.escape_count = 0
        if cancel and goal:
            self.retiring.add(goal)
            if goal.handle:
                try:
                    goal.handle.cancel_goal_async()
                except RuntimeError as error:
                    detail = f"{detail} Nav2の目標を取り消せませんでした: {error}"
                    self.faulted = True
        self.state, self.detail = state, detail

    def stop_escape(self, now):
        if self.escape is not None:
            self.board.stop()
            self.escape = None
            self.retry_after = now + 0.7

    def recover_destination(self, now, sensors_ready):
        if now - self.browser_time > 2.0:
            self.finish("停止", "ブラウザとの通信が途切れました")
            return
        if self.retiring or not sensors_ready:
            self.stop_escape(now)
            self.state = "復帰待ち"
            self.detail = self.block_reason or self.recovery_reason or "停止とセンサーの確認を待っています"
            return
        points = self.collision_points(now)
        approaching = (approach_hits(points, self.approach_command, self.protection, self.store, self.position)
                       if self.approach_command else [])
        if self.ready and not approaching:
            self.stop_escape(now)
            if self.retry_count >= RECOVERY_ATTEMPTS:
                self.state = "走行保留中"
                self.detail = self.recovery_reason or "行き先を保持しています。機体と通路を確認してください"
            elif now >= self.retry_after:
                goal, self.recovery_goal = self.recovery_goal, None
                self.approach_command = None
                self.retry_count += 1
                self.start_goal(goal.name, goal.pose, now)
            return

        allowed = self.wall_blocked or (self.ready and approaching)
        if not allowed or self.odom_pose is None or not points:
            self.stop_escape(now)
            self.state, self.detail = "保護範囲確認中", self.block_reason or self.recovery_reason
            return
        if self.escape is None and (now < self.retry_after or self.escape_count >= RECOVERY_ATTEMPTS):
            self.state, self.detail = "退避待ち", "行き先を保持しています。保護範囲が空くまで停止します"
            return
        if self.escape:
            x, y, yaw = self.odom_pose
            ox, oy, initial_yaw = self.escape.origin
            if (now >= self.escape.deadline or math.hypot(x - ox, y - oy) >= ESCAPE_DISTANCE
                    or abs(math.remainder(yaw - initial_yaw, math.tau)) >= 0.10):
                self.stop_escape(now)
                return
        dimensions = (self.args.length, self.args.width)
        if self.escape:
            direction = escape_direction(points, self.store, self.position, *dimensions,
                                         directions=(self.escape.direction,), approaching=approaching)
        else:
            direction = escape_direction(points, self.store, self.position, *dimensions,
                                         approaching=approaching)
        if direction is None:
            self.stop_escape(now)
            self.state, self.detail = "退避待ち", "LiDARと地図で前方・左右の退避先を確認できません。行き先を保持します"
            return
        if self.escape is None:
            self.escape = Escape(direction, self.odom_pose, now + ESCAPE_DURATION)
            self.escape_count += 1
        velocity = (direction[0] * self.limits[0] * ESCAPE_PWM,
                    direction[1] * self.limits[1] * ESCAPE_PWM, 0)
        self.board.send(drive_command(velocity, self.limits), now)
        self.state, self.detail = "退避中", "壁から離れてから、同じ行き先への経路を計算し直します"

    def update_position(self):
        try:
            tf = self.tf.lookup_transform("map", "base_link", Time())
        except TransformException:
            self.position = None
            return
        stamp = Time.from_msg(tf.header.stamp)
        age = self.node.get_clock().now().nanoseconds - stamp.nanoseconds
        valid = stamp.nanoseconds != 0 and -500_000_000 <= age <= 750_000_000
        self.position = planar_pose(tf.transform.translation, tf.transform.rotation) if valid else None

    def tick(self):
        with self.lock:
            try:
                self.step(time.monotonic())
            except Exception as error:
                self.faulted = True
                self.finish("停止", f"ナビゲーションを再起動してください: {error}")

    def navigation_active(self, now):
        request = self.nav_state_request
        if request is not None and request.done():
            status = request.result()
            self.nav_state_request = None
            self.nav_checked = now if status and status.success else float("-inf")
        elif request is not None and now - self.nav_requested > 1.5:
            self.nav_state.remove_pending_request(request)
            self.nav_state_request = None
        if (self.nav_state_request is None and now - self.nav_requested >= 0.5
                and self.nav_state.service_is_ready()):
            self.nav_requested = now
            self.nav_state_request = self.nav_state.call_async(Trigger.Request())
        return now - self.nav_checked <= 1.5 and self.client.server_is_ready()

    def start_navigation_when_localized(self, now, localized):
        # The planner's costmap needs map -> base_link from AMCL before activation.
        if self.nav_start_sent is None and localized and self.nav_start.service_is_ready():
            request = ManageLifecycleNodes.Request()
            request.command = ManageLifecycleNodes.Request.STARTUP
            self.nav_start_request = self.nav_start.call_async(request)
            self.nav_start_sent = now
        if self.nav_start_request is not None:
            if not self.nav_start_request.done():
                if now - self.nav_start_sent > 90:
                    raise RuntimeError("Nav2の経路計画の起動がタイムアウトしました。navigation.logを確認してください")
                return False
            result = self.nav_start_request.result()
            if result is None or not result.success:
                raise RuntimeError("Nav2の経路計画を起動できませんでした。navigation.logを確認してください")
            self.nav_start_request = None
        return self.nav_start_sent is not None and self.navigation_active(now)

    def step(self, now):
        if self.faulted:
            return
        if self.stack.poll() is not None:
            raise OSError("ROS 2の起動が終了しました。navigation.logを確認してください")
        stop_reason = self.board.poll(now, watch_manual=self.recovery_goal is not None)
        if stop_reason:
            self.finish("停止", stop_reason)
        self.update_position()
        sensors = now < self.scan_deadline and now - self.odom_time < 0.65
        localized = self.initial_sent is not None and self.position is not None and self.confident is not None and sensors
        nav_active = self.start_navigation_when_localized(now, localized)
        sensors_ready = localized and self.confident and nav_active
        self.confirm_collision_clearance(now, sensors_ready)
        self.ready = sensors_ready and self.block_reason is None
        if self.pending:
            request, self.pending = self.pending, None
            action, name, pose = request
            if action == "stop":
                self.finish("停止", "ブラウザから停止しました", record_stop=False)
            elif action == "retry":
                if self.recovery_goal is not None:
                    self.retry_count = self.escape_count = 0
                    self.retry_after = now
            elif action == "initial":
                self.initialize(pose, now)
            elif self.ready:
                self.start_goal(name, pose, now)
            else:
                self.finish("停止", "発進前に自己位置またはLiDARが無効になりました")
        if not self.goal:
            # Jazzy's Collision Monitor reevaluates its sources on velocity input.
            if nav_active and now - self.last_collision_check >= 0.2:
                self.last_collision_check = now
                self.collision_check_pub.publish(Twist())
            if self.recovery_goal is not None:
                self.recover_destination(now, sensors_ready)
                return
            if self.state in ("起動中", "初期位置待ち", "位置確認中", "保護範囲確認中", "待機中"):
                if self.ready:
                    self.state, self.detail = "待機中", ""
                elif not sensors:
                    self.state, self.detail = "起動中", "LiDARとオドメトリのデータを待っています"
                elif self.initial_sent is None:
                    self.state, self.detail = "初期位置待ち", "機体をステーションに置き、初期位置を設定してください"
                elif not localized or not self.confident:
                    self.state, self.detail = "位置確認中", "地図とLiDARで機体の位置を確認しています"
                elif not nav_active:
                    self.state, self.detail = "起動中", "Nav2の経路計画の起動完了を待っています"
                elif self.block_reason:
                    self.state, self.detail = "保護範囲確認中", self.block_reason
            return
        if now - self.browser_time > 2.0:
            self.finish("停止", "ブラウザとの通信が途切れました")
        elif not nav_active:
            self.finish("停止", "Nav2が停止しました。navigation.logを確認してください")
        elif self.block_reason:
            self.postpone_goal(now, "保護範囲確認中", self.block_reason)
        elif not self.ready:
            self.finish("停止", "自己位置またはLiDARの更新が途切れました")
        elif self.command is None and now - self.goal.sent <= 8.0:
            return
        elif self.command is None or now - min(self.command_time, self.controller_time) > VELOCITY_TIMEOUT:
            detail = ("Nav2からの速度指令が途切れました（/cmd_vel_dwb）"
                      if now - self.controller_time > VELOCITY_TIMEOUT
                      else "衝突監視からの速度指令が途切れました（/cmd_vel）")
            self.postpone_goal(now, "速度指令待ち", detail)
        else:
            command = drive_command(self.command, self.limits, self.args.min_pwm)
            motion = estimated_motion(command, self.limits)
            if approach_hits(self.collision_points(now), motion, self.protection, self.store, self.position):
                detail = ("旋回すると機体の角が壁や障害物に近づきます" if motion[2]
                          else "進行方向の障害物が保護範囲に入りそうです")
                self.postpone_goal(now, "障害物接近で停止", detail, approach=motion)
                return
            self.board.send(command, now)
            if not any(motion):
                self.state = "発進待ち"
            elif self.board.stage == "ready":
                self.state = "横移動で位置合わせ中" if self.alignment_active else "走行中"
            else:
                self.state = "発進許可待ち"
