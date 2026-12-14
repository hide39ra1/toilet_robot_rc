"""Project planar scanner ranges into vehicle-relative points."""

import math


def projected_beams(scan, mounting_pose):
    sensor_x, sensor_y, sensor_yaw = mounting_pose
    if not all(map(math.isfinite, (scan.angle_min, scan.angle_increment))):
        return
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max or distance <= 0:
            continue
        angle = scan.angle_min + index * scan.angle_increment + sensor_yaw
        x = sensor_x + distance * math.cos(angle)
        y = sensor_y + distance * math.sin(angle)
        if math.isfinite(x) and math.isfinite(y):
            yield x, y


def scan_points(scan, mounting_pose):
    # Keep the existing scan API's exclusion flag for clients of /api/scan.
    points = [[round(x, 3), round(y, 3), False] for x, y in projected_beams(scan, mounting_pose)]
    return [points[index * len(points) // 720] for index in range(720)] if len(points) > 720 else points
