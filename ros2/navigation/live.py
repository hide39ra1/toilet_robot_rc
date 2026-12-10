"""Run the navigation stack and bridge its admitted velocity commands to the ESP32."""

from array import array
from collections import deque
from contextlib import ExitStack
from dataclasses import dataclass
import math
from pathlib import Path
from struct import pack
import subprocess
from tempfile import TemporaryDirectory
from threading import RLock, Thread
import time

import rclpy
import serial
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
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
from protocol import drive_command
from runtime import stop_ros_group
from scan_view import projected_beams, scan_points


HERE = Path(__file__).resolve().parent
COLLISION_CLEAR_SECONDS = 1.0
SCAN_RECEIVE_TIMEOUT = 0.45


def planar_pose(position, rotation):
    yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                     1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
    result = (position.x, position.y, yaw)
    return result if all(map(math.isfinite, result)) else None


def collision_cloud(scan, pose):
    data = b"".join(pack("<fff", x, y, 0.0) for x, y, _ in projected_beams(scan, pose))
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

    def stop(self):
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

    def poll(self, now):
        if self.stage == "idle":
            return
        *lines, self.buffer = (self.buffer + self.serial.read(4096)).split(b"\n")
        self.buffer = self.buffer[-384:]
        replies = {line.rstrip(b"\r") for line in lines}
        if b"AUTO STOPPED" in replies:
            return "ESP32で自動走行が解除されました。ラジコンを中立、CH5をOFFにして行き先を選び直してください"
        if b"AUTO DENIED" in replies:
            return "ESP32が発進を許可しませんでした。ラジコンを中立、CH5をOFFにして行き先を選び直してください"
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


@dataclass(eq=False)
class Goal:
    name: str
    sent: float
    handle: object = None


class LiveNavigation:
    def __init__(self, args, map_path):
        self.args, self.map_path = args, map_path
        self.limits = (args.max_forward, args.max_sideways, args.max_turn)
        self.lock = RLock()
        self.state = "起動中"
        self.detail = "LiDARとNav2の起動を待っています"
        self.pending = self.goal = self.initial_sent = None
        self.retiring = set()
        self.command = self.position = self.confident = None
        self.path = []
        self.raw_scans = deque(maxlen=8)
        self.collision_scans = deque(maxlen=8)
        self.published_collision_frame = None
        self.scan_deadline = self.odom_time = self.command_time = self.browser_time = 0.0
        self.nav_checked = self.nav_requested = float("-inf")
        self.nav_state_request = None
        self.nav_start_request = self.nav_start_sent = None
        self.last_collision_check = float("-inf")
        self.block_reason = None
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
            self.node.create_subscription(Twist, "/cmd_vel", self.velocity, 10)
            self.node.create_subscription(CollisionMonitorState, "/collision_monitor_state", self.obstacle, 10)
            self.node.create_subscription(NavPath, "/plan", self.plan, 10)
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
        return {"state": "live", "points": scan_points(scan, mounting), "pose": pose}

    def odom(self, message):
        if planar_pose(message.pose.pose.position, message.pose.pose.orientation):
            self.odom_time = time.monotonic()

    def localize(self, message):
        cov = message.pose.covariance
        self.confident = all(0 <= cov[index] <= limit for index, limit in ((0, 0.25), (7, 0.25), (35, 0.30)))

    def velocity(self, message):
        if self.goal and self.goal.handle:
            self.command = (message.linear.x, message.linear.y, message.angular.z)
            self.command_time = time.monotonic()

    def obstacle(self, message):
        with self.lock:
            self.collision_clear = message.action_type != CollisionMonitorState.STOP
            if self.collision_clear:
                return
            self.ready = False
            self.collision_clear_since = None
            if message.polygon_name == "invalid source":
                self.block_reason = "衝突監視用のLiDARデータまたは座標変換が不安定です"
            else:
                self.block_reason = "停止領域で障害物を検出しました"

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

    def snapshot(self):
        with self.lock:
            return {"state": self.state, "detail": self.detail, "ready": self.ready and not self.faulted,
                    "initial_available": not self.faulted and self.initial_pose_pub.get_subscription_count() > 0,
                    "busy": self.goal is not None or self.pending is not None or bool(self.retiring),
                    "goal": self.goal.name if self.goal else None, "robot": self.position, "path": list(self.path)}

    def submit(self, action, name=None, pose=None):
        with self.lock:
            if action != "stop" and (self.faulted or self.goal or self.pending or self.retiring):
                raise ValueError("停止してから次の操作を行ってください")
            if action == "go" and not self.ready:
                raise ValueError("自己位置とLiDARを確認し、準備完了になってから発進してください")
            if action == "initial" and self.initial_pose_pub.get_subscription_count() == 0:
                raise ValueError("AMCLの起動後に初期位置を設定してください")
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
        goal = Goal(name, now)
        self.goal = goal
        self.path, self.command = [], None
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
            else:
                self.finish("停止", "経路を完了できませんでした。通路と自己位置を確認してください", cancel=False)

    def finish(self, state, detail, cancel=True):
        try:
            if self.board:
                self.board.stop()
        except OSError as error:
            detail = f"{detail} USB停止指令の送信に失敗しました: {error}"
            self.faulted = True
        goal, self.goal = self.goal, None
        self.command = None
        self.path = []
        if cancel and goal:
            self.retiring.add(goal)
            if goal.handle:
                try:
                    goal.handle.cancel_goal_async()
                except RuntimeError as error:
                    detail = f"{detail} Nav2の目標を取り消せませんでした: {error}"
                    self.faulted = True
        self.state, self.detail = state, detail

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
        stop_reason = self.board.poll(now)
        if stop_reason:
            self.finish("停止", stop_reason)
        self.update_position()
        self.publish_collision_scan(now)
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
                self.finish("停止", "ブラウザから停止しました")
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
            self.finish("保護範囲確認中", self.block_reason)
        elif not self.ready:
            self.finish("停止", "自己位置またはLiDARの更新が途切れました")
        elif self.command is None:
            if now - self.goal.sent > 8.0:
                self.finish("停止", "Nav2から速度指令が届きませんでした")
        elif now - self.command_time > 0.25:
            self.finish("停止", "速度指令の通信が途切れました")
        else:
            self.board.send(drive_command(self.command, self.limits, self.args.min_pwm), now)
            if self.board.stage == "ready":
                self.state = "走行中"
