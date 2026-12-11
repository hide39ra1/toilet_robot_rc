"""Check the swept protection rectangle against the scan and saved map."""

import math

from nav_config import GOAL_XY_TOLERANCE, protected_half_extents


ESCAPE_DIRECTIONS = ((1, 0), (0, 1), (0, -1))
ESCAPE_CLEARANCE = 0.18
ESCAPE_DISTANCE = 0.08
ESCAPE_DURATION = 0.45
ESCAPE_PWM = 0.80
APPROACH_DISTANCE = 0.08
TURN_LOOKAHEAD_SECONDS = 0.45
SWEEP_STEP_METRES = 0.006


def inside(point, bounds):
    x, y = point
    xmin, xmax, ymin, ymax = bounds
    return xmin <= x <= xmax and ymin <= y <= ymax


def swept_bounds(bounds, direction, distance=ESCAPE_CLEARANCE):
    xmin, xmax, ymin, ymax = bounds
    dx, dy = (axis * distance for axis in direction)
    return (xmin + min(0, dx), xmax + max(0, dx), ymin + min(0, dy), ymax + max(0, dy))


def blocked_cells(store, pose, bounds):
    """Yield nonfree cell centers in the robot's present coordinate frame."""
    center = store.cell_pose(*pose)
    scale = store.resolution
    cos, sin = math.cos(center["heading"]), math.sin(center["heading"])
    xmin, xmax, ymin, ymax = bounds
    corners = [(center["column"] + (x * cos - y * sin) / scale,
                center["row"] - (x * sin + y * cos) / scale)
               for x in (xmin, xmax) for y in (ymin, ymax)]
    columns, rows = zip(*corners)
    for row in range(math.floor(min(rows)), math.ceil(max(rows))):
        for column in range(math.floor(min(columns)), math.ceil(max(columns))):
            if store.is_free(column, row):
                continue
            cx = (column + 0.5 - center["column"]) * scale
            cy = (center["row"] - row - 0.5) * scale
            yield (cx * cos + cy * sin, -cx * sin + cy * cos)


def overlaps_cell(point, bounds, turn, map_heading, half_cell):
    # Test the projections onto the axes of both rectangles (body and map cell).
    xmin, xmax, ymin, ymax = bounds
    hx, hy = (xmax - xmin) / 2, (ymax - ymin) / 2
    x, y = point[0] - (xmax + xmin) / 2, point[1] - (ymax + ymin) / 2
    relative = map_heading + turn
    c, s = abs(math.cos(relative)), abs(math.sin(relative))
    extent = half_cell * (c + s)
    if abs(x) > hx + extent or abs(y) > hy + extent:
        return False
    mx = x * math.cos(relative) - y * math.sin(relative)
    my = x * math.sin(relative) + y * math.cos(relative)
    return abs(mx) <= half_cell + hx * c + hy * s and abs(my) <= half_cell + hx * s + hy * c


def map_allows_escape(store, pose, bounds, direction, distance=ESCAPE_CLEARANCE):
    if store is None:
        return False
    swept = swept_bounds(bounds, direction, distance)
    heading = store.cell_pose(*pose)["heading"]
    half_cell = store.resolution / 2
    dx, dy = direction
    for point in blocked_cells(store, pose, swept):
        if overlaps_cell(point, swept, 0, heading, half_cell) and (
                not overlaps_cell(point, bounds, 0, heading, half_cell)
                or point[0] * dx + point[1] * dy >= 0):
            return False
    return True


def protected_footprint(length, width):
    hx, hy = protected_half_extents(length, width)
    return (-hx, hx, -hy, hy)


def approach_hits(points, velocity, bounds, store=None, pose=None):
    dx, dy, yaw = velocity
    if yaw:
        return turn_hits(points, velocity, bounds, store, pose)
    speed = math.hypot(dx, dy)
    if not math.isfinite(speed) or speed < 0.01:
        return []
    dx, dy = dx * APPROACH_DISTANCE / speed, dy * APPROACH_DISTANCE / speed
    return [(x, y) for x, y in points if not inside((x, y), bounds)
            and (inside((x - dx, y - dy), bounds)
                 or inside((x - dx / 2, y - dy / 2), bounds))]


def turn_hits(points, velocity, bounds, store, pose):
    vx, vy, yaw = velocity
    radius = math.hypot(bounds[1], bounds[3])
    travel = math.hypot(vx, vy) * TURN_LOOKAHEAD_SECONDS
    arc = radius * abs(yaw) * TURN_LOOKAHEAD_SECONDS
    steps = max(1, math.ceil((travel + arc) / SWEEP_STEP_METRES))
    # Pad only the sampled poses, by the maximum movement between a sample and
    # either end of its interval. The stationary protection rectangle is exact.
    pad = (travel + arc) / (2 * steps)
    box = (bounds[0] - pad, bounds[1] + pad, bounds[2] - pad, bounds[3] + pad)
    samples = []
    for index in range(steps):
        angle = yaw * TURN_LOOKAHEAD_SECONDS * (index + 0.5) / steps
        c, s = math.cos(angle), math.sin(angle)
        x = (vx * s - vy * (1 - c)) / yaw
        y = (vx * (1 - c) + vy * s) / yaw
        samples.append((x, y, angle, c, s))

    def local(point, x, y, c, s):
        dx, dy = point[0] - x, point[1] - y
        return (dx * c + dy * s, -dx * s + dy * c)

    extent = radius + travel + 2 * pad
    hits = [point for point in points if abs(point[0]) <= extent and abs(point[1]) <= extent
            and not inside(point, bounds)
            and any(inside(local(point, x, y, c, s), box) for x, y, _, c, s in samples)]
    if store is not None and pose is not None:
        heading = store.cell_pose(*pose)["heading"]
        half_cell = store.resolution / 2
        for point in blocked_cells(store, pose, (-extent, extent, -extent, extent)):
            if any(overlaps_cell(local(point, x, y, c, s), box, angle, heading, half_cell)
                   for x, y, angle, c, s in samples):
                hits.append(point)
    return hits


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
    bounds = protected_footprint(length, width)
    hits = [point for point in points if inside(point, bounds)] + list(approaching)
    if not hits:
        return None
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
