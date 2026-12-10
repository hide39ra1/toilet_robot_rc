"""Check a short, straight escape against the live scan and saved map."""

import math

from nav_config import GOAL_XY_TOLERANCE, STOP_ZONE_POINTS


STOP_BOUNDS = (min(x for x, _ in STOP_ZONE_POINTS), max(x for x, _ in STOP_ZONE_POINTS),
               min(y for _, y in STOP_ZONE_POINTS), max(y for _, y in STOP_ZONE_POINTS))
ESCAPE_DIRECTIONS = ((1, 0), (0, 1), (0, -1))
ESCAPE_CLEARANCE = 0.18
ESCAPE_DISTANCE = 0.08
ESCAPE_DURATION = 0.45
ESCAPE_PWM = 0.80
APPROACH_DISTANCE = 0.08
ALIGN_PWM = 0.80


def inside(point, bounds):
    x, y = point
    xmin, xmax, ymin, ymax = bounds
    return xmin <= x <= xmax and ymin <= y <= ymax


def swept_bounds(bounds, direction, padding=0.0, distance=ESCAPE_CLEARANCE):
    xmin, xmax, ymin, ymax = bounds
    dx, dy = (axis * distance for axis in direction)
    return (xmin + min(0, dx) - padding, xmax + max(0, dx) + padding,
            ymin + min(0, dy) - padding, ymax + max(0, dy) + padding)


def map_allows_escape(store, pose, bounds, direction, distance=ESCAPE_CLEARANCE):
    if store is None:
        return False
    center = store.cell_pose(*pose)
    scale = store.resolution
    cos, sin = math.cos(center["heading"]), math.sin(center["heading"])
    padding = scale / math.sqrt(2)
    swept = swept_bounds(bounds, direction, padding, distance)
    resting = swept_bounds(bounds, (0, 0), padding)
    xmin, xmax, ymin, ymax = swept
    corners = [(center["column"] + (x * cos - y * sin) / scale,
                center["row"] - (x * sin + y * cos) / scale)
               for x in (xmin, xmax) for y in (ymin, ymax)]
    columns, rows = zip(*corners)
    dx, dy = direction
    for row in range(math.floor(min(rows)), math.ceil(max(rows))):
        for column in range(math.floor(min(columns)), math.ceil(max(columns))):
            if store.is_free(column, row):
                continue
            cx = (column + 0.5 - center["column"]) * scale
            cy = (center["row"] - row - 0.5) * scale
            point = (cx * cos + cy * sin, -cx * sin + cy * cos)
            if inside(point, swept) and (not inside(point, resting)
                                         or point[0] * dx + point[1] * dy >= -padding):
                return False
    return True


def protected_footprint(length, width):
    xmin, xmax, ymin, ymax = STOP_BOUNDS
    return (min(xmin, -length / 2), max(xmax, length / 2),
            min(ymin, -width / 2), max(ymax, width / 2))


def approach_hits(points, velocity):
    dx, dy = velocity[:2]
    speed = math.hypot(dx, dy)
    if not math.isfinite(speed) or speed < 0.01:
        return []
    dx, dy = dx * APPROACH_DISTANCE / speed, dy * APPROACH_DISTANCE / speed
    return [(x, y) for x, y in points if not inside((x, y), STOP_BOUNDS)
            and (inside((x - dx, y - dy), STOP_BOUNDS)
                 or inside((x - dx / 2, y - dy / 2), STOP_BOUNDS))]


def travel_clear(points, store, pose, bounds, direction, distance=ESCAPE_CLEARANCE):
    dx, dy = direction
    swept = swept_bounds(bounds, direction, distance=distance)
    observed = set()
    for x, y in points:
        forward = x * dx + y * dy
        if inside((x, y), swept) and (not inside((x, y), bounds) or forward >= -0.02):
            return False
        lateral = -x * dy + y * dx
        if forward > distance and abs(lateral) <= forward * .4:
            observed.add(lateral >= 0)
    # Require observed free rays on both sides of the direction of travel.
    return len(observed) == 2 and map_allows_escape(store, pose, bounds, direction, distance)


def escape_direction(points, store, pose, length, width, directions=ESCAPE_DIRECTIONS, approaching=()):
    hits = [point for point in points if inside(point, STOP_BOUNDS)] + list(approaching)
    if not hits:
        return None
    bounds = protected_footprint(length, width)
    for direction in directions:
        dx, dy = direction
        if (all(x * dx + y * dy < -0.02 for x, y in hits)
                and travel_clear(points, store, pose, bounds, direction)):
            return direction
    return None


def alignment_direction(points, store, pose, goal, length, width):
    x, y, heading = pose
    dx, dy = goal[0] - x, goal[1] - y
    distance = math.hypot(dx, dy)
    if not GOAL_XY_TOLERANCE < distance <= 0.40:
        return None
    forward = dx * math.cos(heading) + dy * math.sin(heading)
    left = -dx * math.sin(heading) + dy * math.cos(heading)
    if abs(forward) > 0.085:
        return None
    direction = (0, 1 if left > 0 else -1)
    bounds = protected_footprint(length, width)
    if travel_clear(points, store, pose, bounds, direction, min(abs(left), ESCAPE_CLEARANCE)):
        return direction
    return None
