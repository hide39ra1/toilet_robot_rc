#!/usr/bin/env python3
"""Measure the robot's manual 80% speeds using LiDAR odometry."""

import argparse
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import signal
from statistics import median
import subprocess
from tempfile import TemporaryFile
import time

from map_store import atomic_write


CALIBRATION_PATH = Path.home() / ".toilet-robot-navigation" / "speeds.json"
LIDAR = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
SPEED_KEYS = ("max_forward", "max_sideways", "max_turn")
MOVEMENTS = ("前進", "横移動（左右どちらか一方向）", "旋回（左右どちらか一方向）")


def parse_speeds(values):
    if not isinstance(values, dict) or any(
            type(values.get(key)) not in (float, int)
            or not math.isfinite(values[key]) or values[key] <= 0 for key in SPEED_KEYS):
        raise ValueError("前進・横移動・旋回の3つの速度には正の実測値が必要です")
    return {key: float(values[key]) for key in SPEED_KEYS}


def read_speeds(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError as error:
        raise ValueError("速度の計測結果がありません。先に calibrate.py を実行してください") from error
    if not isinstance(data, dict) or data.get("pwm") != 0.8:
        raise ValueError("手動80%での計測結果を指定してください")
    return parse_speeds(data)


def measured_speed(poses, axis):
    """Use sustained motion on the selected body axis, excluding startup and stops."""
    if not poses:
        raise ValueError("オドメトリが取得できませんでした")
    rates = []
    start = poses[0]
    for end in poses[1:]:
        elapsed = end[0] - start[0]
        if elapsed < 0.34:
            continue
        _, x0, y0, yaw0 = start
        _, x1, y1, yaw1 = end
        start = end
        if elapsed > 0.6:
            continue
        delta_yaw = math.remainder(yaw1 - yaw0, math.tau)
        yaw = yaw0 + delta_yaw / 2
        dx, dy = (x1 - x0) / elapsed, (y1 - y0) / elapsed
        components = (dx * math.cos(yaw) + dy * math.sin(yaw),
                      -dx * math.sin(yaw) + dy * math.cos(yaw),
                      delta_yaw / elapsed)
        # Compare linear motion with motion at the edge of the 0.60 m body.
        comparable = (*components[:2], components[2] * 0.30)
        speed = components[axis]
        off_axis = max(abs(rate) for index, rate in enumerate(comparable) if index != axis)
        if (abs(speed) >= (0.08 if axis == 2 else 0.035)
                and (axis != 0 or speed > 0)
                and off_axis <= 0.6 * abs(comparable[axis])):
            rates.append(speed)
    forward = sorted((rate for rate in rates if rate > 0), reverse=True)
    reverse = sorted((-rate for rate in rates if rate < 0), reverse=True)
    strongest = max((forward[:3], reverse[:3]), key=lambda group: (len(group), sum(group)))
    if len(strongest) < 3 or strongest[0] > 1.5 * strongest[-1]:
        raise ValueError("一定方向・一定速度のデータが不足しました。もう一度計測してください")
    return median(strongest)


@contextmanager
def lidar_odometry(lidar):
    launch = Path(__file__).with_name("stack.launch.py")
    with TemporaryFile() as log, subprocess.Popen(
            ["ros2", "launch", str(launch), f"lidar:={lidar}", "odometry_only:=true"],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True) as process:
        try:
            yield process
        except RuntimeError as error:
            log.seek(max(0, log.seek(0, os.SEEK_END) - 3500))
            detail = log.read().decode("utf-8", errors="replace").strip()
            raise RuntimeError(f"{error}\n{detail}".rstrip()) from error
        finally:
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGINT)
                    process.wait(timeout=6)
                except ProcessLookupError:
                    process.wait()
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()


def collect_speeds(args):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions

    samples = []

    def receive(message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        p, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        pose = (stamp, p.x, p.y, yaw)
        if all(map(math.isfinite, pose)) and (not samples or stamp > samples[-1][0]):
            samples.append(pose)

    def spin_for(seconds, until_sample=False):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not (until_sample and samples):
            if process.poll() is not None:
                raise RuntimeError("LiDARオドメトリの起動が終了しました")
            rclpy.spin_once(node, timeout_sec=0.05)

    with lidar_odometry(args.lidar) as process:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("toilet_speed_calibration")
        try:
            node.create_subscription(Odometry, "/odom_rf2o", receive, qos_profile_sensor_data)
            print("LiDARオドメトリを待っています。機体を停止したままにしてください。", flush=True)
            spin_for(15, until_sample=True)
            if not samples:
                raise RuntimeError("/odom_rf2o から計測値が届きません。LiDARの接続を確認してください")
            speeds = {}
            for axis, (key, movement) in enumerate(zip(SPEED_KEYS, MOVEMENTS)):
                while key not in speeds:
                    input(f"{movement}を計測します。準備できたら Enter を押してください。")
                    spin_for(0.15)
                    samples.clear()
                    print(f"計測開始。手動80%で{movement}してください。計測は4秒間です。", flush=True)
                    spin_for(4)
                    print("計測終了。スティックを中立に戻してください。", flush=True)
                    try:
                        speeds[key] = measured_speed(samples, axis)
                    except ValueError as error:
                        print(error, flush=True)
            return speeds
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lidar", default=LIDAR)
    parser.add_argument("--output", type=Path, default=CALIBRATION_PATH)
    args = parser.parse_args()
    try:
        speeds = collect_speeds(args)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        atomic_write(args.output, (json.dumps({"pwm": 0.8, **speeds}, indent=2) + "\n").encode())
        print(f"速度の計測結果を保存しました。 {args.output}")
        print(f"前進 {speeds['max_forward']:.3f} m/s、横移動 {speeds['max_sideways']:.3f} m/s、"
              f"旋回 {speeds['max_turn']:.3f} rad/s")
    except (KeyboardInterrupt, EOFError):
        return 130
    except (ImportError, OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
