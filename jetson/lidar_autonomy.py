#!/usr/bin/env python3
"""Calculate a wall-following motion command from RPLIDAR A1 scan data."""

import argparse
import math
import re
import signal
import statistics
import subprocess
import sys
import time
from pathlib import Path


SDK = Path.home() / "slamtec-rplidar-sdk/output/Linux/Release/ultra_simple"
POINT = re.compile(r"\s*(S\s+)?theta:\s*([\d.]+)\s+Dist:\s*([\d.]+)\s+Q:\s*(\d+)\s*")
STOP_DISTANCE_M = 0.65
HALF_CORRIDOR_M = 0.35
STOP = (0.0, 0.0, 0.0)


def complete_scans(lines, front_deg):
    """Yield scans between consecutive sync markers in forward/right coordinates."""
    points = None
    for line in lines:
        match = POINT.fullmatch(line)
        if match is None:
            continue
        sync, angle_deg, distance_mm, quality = match.groups()
        if sync:
            if points is not None:
                yield points
            points = []
        distance = float(distance_mm) / 1000
        if points is not None and distance > 0 and int(quality) > 0:
            angle = math.radians(float(angle_deg) - front_deg)
            points.append((distance * math.cos(angle), distance * math.sin(angle)))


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
    if min(len(front), len(rear)) < 8:
        return None

    front_x, front_distance = (statistics.median(axis) for axis in zip(*front))
    rear_x, rear_distance = (statistics.median(axis) for axis in zip(*rear))
    slope = (front_distance - rear_distance) / (front_x - rear_x)
    distance = front_distance - slope * front_x
    angle = math.atan(slope)
    if not 0.25 < distance < 2.5 or abs(angle) > math.radians(25):
        return None

    residuals = [abs(y - distance - slope * x) for x, y in front + rear]
    if sum(error <= 0.10 for error in residuals) < 0.75 * len(residuals):
        return None
    return distance, angle


def plan(points, side, reference):
    """Return a state, normalized motion (forward/right/right turn), and reference."""
    if any(0 < x <= STOP_DISTANCE_M and abs(y) <= HALF_CORRIDOR_M for x, y in points):
        return "STOP obstacle", STOP, reference

    # A missing return cannot establish that the path ahead is clear.
    front_returns = sum(x > 0 and abs(y) < 0.47 * x for x, y in points)
    if front_returns < 10:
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
    args = parser.parse_args()
    if not math.isfinite(args.front_deg):
        parser.error("--front-deg must be a finite angle")

    side = -1 if args.wall_side == "left" else 1
    reference = None
    seen_scan = False
    last_state = None
    last_report = 0.0
    command = ["timeout", "-s", "INT", "-k", "5s", "15s", "stdbuf", "-oL",
               str(SDK), "--channel", "--serial", args.port, "115200"]
    show("STOP waiting for scan", STOP)
    try:
        with subprocess.Popen(command, stdout=subprocess.PIPE, text=True, encoding="ascii", errors="replace") as lidar:
            try:
                for points in complete_scans(lidar.stdout, args.front_deg):
                    seen_scan = True
                    state, motion, reference = plan(points, side, reference)
                    now = time.monotonic()
                    if state != last_state or now - last_report >= 0.5:
                        show(state, motion)
                        last_state, last_report = state, now
            except KeyboardInterrupt:
                lidar.send_signal(signal.SIGINT)
                lidar.communicate()
            status = lidar.wait()
    except OSError as error:
        show("STOP scan could not start", STOP)
        print(error, file=sys.stderr)
        return 1

    if not seen_scan or status not in (0, 124, 130, -signal.SIGINT):
        show("STOP scan unavailable", STOP)
        return 1
    show("STOP test complete", STOP)
    return 0


if __name__ == "__main__":
    sys.exit(main())
