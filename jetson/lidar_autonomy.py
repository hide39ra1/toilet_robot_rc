#!/usr/bin/env python3
"""Calculate a wall-following motion command from RPLIDAR A1 scan data."""

import argparse
import math
import os
import re
import select
import signal
import statistics
import subprocess
import sys
import time
from contextlib import ExitStack
from itertools import product
from pathlib import Path


SDK = Path.home() / "slamtec-rplidar-sdk/output/Linux/Release/ultra_simple"
POINT = re.compile(r"\s*(S\s+)?theta:\s*(\d+(?:\.\d+)?)\s+Dist:\s*(\d+(?:\.\d+)?)\s+Q:\s*(\d+)\s*")
STOP_DISTANCE_M = 0.65
HALF_CORRIDOR_M = 0.35
FORWARD_SECTOR_EDGES = (-25, -15, -5, 5, 15, 25)
MIN_FORWARD_ROWS_PER_SECTOR = 2
LIDAR_IDLE_TIMEOUT_S = 5.0
MIN_WALL_POINTS = 8
WALL_TOLERANCE_M = 0.10
MAX_WALL_SLOPE = math.tan(math.radians(25))
STOP = (0.0, 0.0, 0.0)


class DrivePort:
    """Exchange short motion commands with the ESP32 UART over USB."""

    def __init__(self, port):
        self.port = port
        self.fd = None
        self.pending = b""
        self.arm_attempted = False

    def __enter__(self):
        import termios

        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            settings = termios.tcgetattr(fd)
            settings[:6] = [0, 0, termios.CLOCAL | termios.CREAD | termios.CS8, 0,
                            termios.B115200, termios.B115200]
            settings[6][termios.VMIN] = 1
            settings[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, settings)
            termios.tcflush(fd, termios.TCIFLUSH)
        except termios.error as error:
            os.close(fd)
            raise OSError(f"could not configure {self.port}: {error}") from error
        except BaseException:
            os.close(fd)
            raise
        self.fd = fd
        return self

    def __exit__(self, *_):
        try:
            if self.arm_attempted:
                # Invalidate any unfinished command before sending an explicit stop.
                self.send(b"!\nAUTO STOP\n")
        except OSError as error:
            print(f"ESP32 stop message failed: {error}", file=sys.stderr)
        finally:
            os.close(self.fd)

    def send(self, command):
        if os.write(self.fd, command) != len(command):
            raise OSError("short write to ESP32")

    def replies(self, wait=0):
        if not select.select([self.fd], [], [], wait)[0]:
            return []
        chunk = os.read(self.fd, 4096)
        if not chunk:
            raise OSError("ESP32 serial port disconnected")
        *lines, self.pending = (self.pending + chunk).split(b"\n")
        self.pending = self.pending[-128:]
        return [line.rstrip(b"\r") for line in lines]

    def arm(self):
        self.arm_attempted = True
        self.send(b"\nAUTO ARM\n")
        deadline = time.monotonic() + 0.2
        while (remaining := deadline - time.monotonic()) > 0:
            replies = self.replies(remaining)
            if b"AUTO DENIED" in replies or b"AUTO STOPPED" in replies:
                raise OSError("ESP32 denied autonomous drive. Check RC neutral and GATE=READY.")
            if b"AUTO ARMED" in replies:
                print("ESP32 AUTO ARMED", flush=True)
                return
        raise OSError("ESP32 did not acknowledge AUTO ARM")

    def drive(self, lateral, turn):
        if b"AUTO STOPPED" in self.replies():
            raise OSError("ESP32 stopped autonomous drive")
        self.send(f"AUTO DRIVE {round(1000 * lateral)} {round(1000 * turn)}\n".encode("ascii"))


def drive_scan_lines(pipe):
    """Read SDK output with an idle limit during an untimed drive."""
    pending = b""
    fd = pipe.fileno()
    while select.select([fd], [], [], LIDAR_IDLE_TIMEOUT_S)[0]:
        chunk = os.read(fd, 4096)
        if not chunk:
            return
        *lines, pending = (pending + chunk).split(b"\n")
        if len(pending) > 4096:
            raise OSError("LiDAR output contains an oversized line")
        for line in lines:
            yield line.decode("ascii", errors="replace")
    raise TimeoutError("LiDAR stopped sending scan data")


def complete_scans(lines, front_deg, *, include_coverage=False):
    """Yield scans between consecutive sync markers in forward/right coordinates."""
    points = None
    forward_angles = set()
    for line in lines:
        match = POINT.fullmatch(line)
        if match is None:
            continue
        sync, angle_deg, distance_mm, quality = match.groups()
        if sync:
            if points is not None:
                if include_coverage:
                    covered = all(
                        sum(left <= angle < right for angle in forward_angles) >= MIN_FORWARD_ROWS_PER_SECTOR
                        for left, right in zip(FORWARD_SECTOR_EDGES, FORWARD_SECTOR_EDGES[1:])
                    )
                    yield points, covered
                else:
                    yield points
            points = []
            forward_angles.clear()
        if points is None:
            continue
        heading = (float(angle_deg) - front_deg + 180) % 360 - 180
        distance = float(distance_mm) / 1000
        has_return = distance > 0 and int(quality) > 0
        in_front = FORWARD_SECTOR_EDGES[0] <= heading < FORWARD_SECTOR_EDGES[-1]
        if include_coverage and in_front and (has_return or distance == 0):
            # The SDK can interpolate headings of rows with no valid distance.
            forward_angles.add(heading)
        if has_return:
            angle = math.radians(heading)
            points.append((distance * math.cos(angle), distance * math.sin(angle)))


def sample_along_wall(points):
    """Bound the number of line hypotheses while sampling along the full span."""
    ordered = sorted(points)
    last = len(ordered) - 1
    return ordered if last < 8 else [ordered[last * i // 8] for i in range(9)]


def wall_inliers(front, rear, distance, slope):
    if not 0.25 < distance < 2.5 or abs(slope) > MAX_WALL_SLOPE:
        return []
    front_hits = [(x, y) for x, y in front if abs(y - distance - slope * x) <= WALL_TOLERANCE_M]
    rear_hits = [(x, y) for x, y in rear if abs(y - distance - slope * x) <= WALL_TOLERANCE_M]
    if min(len(front_hits), len(rear_hits)) < MIN_WALL_POINTS:
        return []
    if 2 * (len(front_hits) + len(rear_hits)) <= len(front) + len(rear):
        return []
    return front_hits + rear_hits


def wall_position(points, side):
    """Estimate the wall's distance at the sensor and the angle of the wall."""
    front = []
    rear = []
    for forward, right in points:
        distance = right * side
        if 0.25 < distance < 2.5:
            if 0.25 < forward < 1.5:
                front.append((forward, distance))
            elif -1.5 < forward < -0.25:
                rear.append((forward, distance))
    if min(len(front), len(rear)) < MIN_WALL_POINTS:
        return None

    front_middle = tuple(statistics.median(axis) for axis in zip(*front))
    rear_middle = tuple(statistics.median(axis) for axis in zip(*rear))
    pairs = [(front_middle, rear_middle)]
    pairs.extend(product(sample_along_wall(front), sample_along_wall(rear)))
    best_hits = []
    for (front_x, front_y), (rear_x, rear_y) in pairs:
        slope = (front_y - rear_y) / (front_x - rear_x)
        distance = front_y - slope * front_x
        hits = wall_inliers(front, rear, distance, slope)
        if len(hits) > len(best_hits):
            best_hits = hits
    if not best_hits:
        return None

    # Refine the line using only points that supported it, then verify the result.
    mean_x, mean_y = (statistics.fmean(axis) for axis in zip(*best_hits))
    slope = (sum((x - mean_x) * (y - mean_y) for x, y in best_hits)
             / sum((x - mean_x) ** 2 for x, _ in best_hits))
    distance = mean_y - slope * mean_x
    if not wall_inliers(front, rear, distance, slope):
        return None
    return distance, math.atan(slope)


def plan(points, side, reference, stop_distance=STOP_DISTANCE_M, *, forward_covered=None):
    """Return a state, normalized motion (forward/right/right turn), and reference."""
    if any(0 < x <= stop_distance and abs(y) <= HALF_CORRIDOR_M for x, y in points):
        return "STOP obstacle", STOP, reference

    if forward_covered is None:
        forward_covered = sum(x > 0 and abs(y) < 0.47 * x for x, y in points) >= 10
    if not forward_covered:
        return "STOP insufficient forward scan", STOP, reference

    wall = wall_position(points, side)
    if wall is None:
        return "STOP wall unavailable", STOP, reference

    distance, angle = wall
    if reference is None:
        reference = distance
    lateral = max(-0.15, min(0.15, side * (distance - reference)))
    turn = max(-0.20, min(0.20, side * angle))
    return "FOLLOW", (0.15, lateral, turn), reference


def show(state, motion):
    forward, lateral, turn = motion
    print(f"{state:30} vx={forward:+.2f} vy={lateral:+.2f} wz={turn:+.2f}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wall-side", choices=("left", "right"), default="left")
    parser.add_argument("--front-deg", type=float, default=0.0, help="LiDAR angle of vehicle forward")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--drive-port", help="ESP32 serial port, drives until a stop condition")
    parser.add_argument("--stop-distance-m", type=float, help="obstacle stop distance ahead of the LiDAR")
    args = parser.parse_args()
    if not math.isfinite(args.front_deg):
        parser.error("--front-deg must be a finite angle")
    if args.drive_port and args.stop_distance_m is None:
        parser.error("--drive-port requires --stop-distance-m")
    stop_distance = STOP_DISTANCE_M if args.stop_distance_m is None else args.stop_distance_m
    if not math.isfinite(stop_distance) or stop_distance <= 0:
        parser.error("--stop-distance-m must be positive and finite")
    if args.drive_port and Path(args.drive_port).resolve() == Path(args.port).resolve():
        parser.error("--drive-port and --port must name different devices")

    side = -1 if args.wall_side == "left" else 1
    reference = None
    seen_scan = False
    last_state = None
    last_report = 0.0
    command = ["stdbuf", "-oL", str(SDK), "--channel", "--serial", args.port, "115200"]
    if not args.drive_port:
        command = ["timeout", "-s", "INT", "-k", "5s", "15s", *command]
    show("STOP waiting for scan", STOP)
    try:
        with subprocess.Popen(command, stdout=subprocess.PIPE, text=True, encoding="ascii",
                              errors="replace", start_new_session=True) as lidar:
            read_to_end = False
            try:
                with ExitStack() as stack:
                    drive = stack.enter_context(DrivePort(args.drive_port)) if args.drive_port else None
                    lines = drive_scan_lines(lidar.stdout) if drive is not None else lidar.stdout
                    for points, forward_covered in complete_scans(lines, args.front_deg, include_coverage=True):
                        seen_scan = True
                        state, motion, reference = plan(
                            points, side, reference, stop_distance, forward_covered=forward_covered
                        )
                        if drive is not None:
                            if state != "FOLLOW":
                                stack.close()
                                show(state, motion)
                                return 0
                            if not drive.arm_attempted:
                                drive.arm()
                            drive.drive(motion[1], motion[2])
                            motion = (1.0, motion[1], motion[2])
                        now = time.monotonic()
                        if state != last_state or now - last_report >= 0.5:
                            show(state, motion)
                            last_state, last_report = state, now
                    read_to_end = True
            except KeyboardInterrupt:
                show("STOP interrupted", STOP)
                return 130
            finally:
                if not read_to_end and lidar.poll() is None:
                    lidar.send_signal(signal.SIGINT)
                try:
                    lidar.communicate(timeout=6)
                except subprocess.TimeoutExpired:
                    lidar.kill()
                    lidar.communicate()
            status = lidar.returncode
    except TimeoutError as error:
        show("STOP scan unavailable", STOP)
        print(error, file=sys.stderr)
        return 1
    except OSError as error:
        show("STOP serial or scan error", STOP)
        print(error, file=sys.stderr)
        return 1

    if args.drive_port or not seen_scan or status not in (0, 124, 130, -signal.SIGINT):
        show("STOP scan unavailable", STOP)
        return 1
    show("STOP test complete", STOP)
    return 0


if __name__ == "__main__":
    sys.exit(main())
