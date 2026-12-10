"""Convert live scanner ranges into vehicle-relative display points."""

import math

from scan_filter import is_rear_beam


def scan_points(scan, mounting_pose):
    sensor_x, sensor_y, sensor_yaw = mounting_pose
    points = []
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max or distance <= 0:
            continue
        angle = scan.angle_min + index * scan.angle_increment + sensor_yaw
        x = sensor_x + distance * math.cos(angle)
        y = sensor_y + distance * math.sin(angle)
        if math.isfinite(x) and math.isfinite(y):
            points.append([round(x, 3), round(y, 3), is_rear_beam(angle)])
    return [points[index * len(points) // 720] for index in range(720)] if len(points) > 720 else points
