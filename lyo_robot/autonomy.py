"""Low-speed controllers shared by simulation and the explicit drive connection."""

from collections import deque
from math import atan2, ceil, cos, hypot, isfinite, pi, remainder, sin, sqrt, tau

from .yahboom import STOP

MIN_CLEARANCE = .30
MAX_SPEED = .08
MAX_TURN = .32


def limit(value, low, high):
    return max(low, min(high, value))


def number(value):
    return type(value) in (float, int) and isfinite(value)


def sectors(scan, yaw=0., x=0., y=0.):
    """Use body-frame angles and retain sectors with known clear beams."""
    distances = [[], [], [], []]  # front, left, rear, right
    has_return = False
    for index, distance in enumerate(scan.ranges):
        if isfinite(distance) and 0 < distance and scan.range_min <= distance <= scan.range_max:
            has_return = True
        elif distance == float("inf") and scan.range_max > 0:
            distance = scan.range_max
        else:
            continue
        angle = remainder(scan.angle_min + index * scan.angle_increment + yaw, 2 * pi)
        px, py = x + distance * cos(angle), y + distance * sin(angle)
        angle = atan2(py, px)
        distances[round(angle / (pi / 2)) % 4].append(hypot(px, py))
    return tuple(min(values) if values and has_return else None for values in distances)


def guard_velocity(command, clearance):
    if command is None or len(command) != 3 or not all(map(number, command)):
        return STOP
    x, y, turn = (limit(command[0], -MAX_SPEED, MAX_SPEED),
                  limit(command[1], -MAX_SPEED, MAX_SPEED), limit(command[2], -MAX_TURN, MAX_TURN))
    scale = MAX_SPEED / max(MAX_SPEED, hypot(x, y))
    front, left, rear, right = clearance
    closest = lambda distance: distance is None or distance <= MIN_CLEARANCE
    if ((x > 0 and closest(front)) or (x < 0 and closest(rear))
            or (y > 0 and closest(left)) or (y < 0 and closest(right))
            or (turn and any(map(closest, clearance)))):
        return STOP
    return x * scale, y * scale, turn


def vision_velocity(mode, observation):
    position = observation.get("x_error")
    if observation.get("found") is not True or not number(position) or abs(position) > 1:
        return None
    if mode == "line":
        heading = observation.get("heading_deg")
        if not number(heading):
            return None
        turn = limit(-.40 * position - .005 * heading, -MAX_TURN, MAX_TURN)
        return (.035 if abs(turn) > .24 else .063), 0., turn
    distance = observation.get("distance_m")
    if not number(distance) or not .2 <= distance <= 4.:
        return None
    advance = limit((distance - .70) * .22, 0., .07) if abs(position) < .30 else 0.
    return advance, 0., limit(-.5 * position, -MAX_TURN, MAX_TURN)


def avoid_velocity(clearance):
    front, left, _, right = clearance
    if front is None:
        return STOP
    if front > .58:
        return .066, 0., 0.
    if left is None or right is None:
        return STOP
    return 0., 0., .25 if left >= right else -.25


def lidar_target(scan, yaw):
    """Select a group of adjacent returns in front, without equating it to a person."""
    hits = []
    previous = None
    for index, distance in enumerate(scan.ranges):
        angle = remainder(scan.angle_min + index * scan.angle_increment + yaw, 2 * pi)
        if (isfinite(distance) and max(.30, scan.range_min) <= distance <= min(1.6, scan.range_max)
                and abs(angle) <= .52):
            if previous is None or abs(distance - previous) > .15:
                hits.append([])
            hits[-1].append((distance, angle))
            previous = distance
        else:
            previous = None
    clusters = [cluster for cluster in hits if len(cluster) >= 3 and
                (max(angle for _, angle in cluster) - min(angle for _, angle in cluster)) < .50]
    if not clusters:
        return None
    closest = min(clusters, key=lambda cluster: sum(value for value, _ in cluster) / len(cluster))
    return tuple(sum(row[index] for row in closest) / len(closest) for index in range(2))


def follow_velocity(target):
    if target is None:
        return None
    distance, angle = target
    return limit((distance - .73) * .18, 0., .06) if abs(angle) < .27 else 0., 0., limit(angle, -.28, .28)


def frontier_step(grid, start, resolution):
    """Return a short reachable step toward unknown space inside a known clear corridor."""
    import numpy as np

    height, width = grid.shape
    if not (0 < resolution <= .5 and 0 <= start[0] < width and 0 <= start[1] < height):
        return None
    radius = ceil(.24 / resolution)
    span = radius * 2 + 1
    padded = np.pad(grid > 25, ((radius + 1, radius), (radius + 1, radius)))
    summed = padded.cumsum(axis=0, dtype=np.int32).cumsum(axis=1, dtype=np.int32)
    occupied = summed[span:, span:] - summed[span:, :-span] - summed[:-span, span:] + summed[:-span, :-span]
    free = (grid >= 0) & (grid <= 25) & (occupied == 0)
    if not free[start[1], start[0]]:
        return None
    queue = deque([start])
    previous = {start: None}
    cell = None
    while queue and len(previous) < 16000:
        current = queue.popleft()
        x, y = current
        neighbours = [(a, b) for a, b in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1))
                      if 0 <= a < width and 0 <= b < height]
        if (hypot(x - start[0], y - start[1]) * resolution >= .25
                and any(grid[b, a] < 0 for a, b in neighbours)):
            cell = current
            break
        for neighbour in neighbours:
            a, b = neighbour
            if free[b, a] and neighbour not in previous:
                previous[neighbour] = current
                queue.append(neighbour)
    if cell is None:
        return None
    path = []
    while cell != start:
        path.append(cell)
        cell = previous[cell]
    first = path[-1]
    dx, dy = first[0] - start[0], first[1] - start[1]
    steps = max(1, int(.35 / resolution))
    for index, point in enumerate(reversed(path), 1):
        if index > steps or point != (start[0] + dx * index, start[1] + dy * index):
            break
        first = point
    return first


def waypoint_velocity(pose, goal):
    x, y, yaw = pose
    dx, dy = goal[0] - x, goal[1] - y
    angle = remainder(atan2(dy, dx) - yaw, 2 * pi)
    return min(.065, hypot(dx, dy) * .55) if abs(angle) < .35 else 0., 0., limit(angle * .9, -.28, .28)


def patrol_path(shape, size, pose):
    if shape == "triangle":
        route = [(size, 0), (size / 2, size * sqrt(3) / 2), (0, 0)]
    elif shape == "square":
        route = [(size, 0), (size, size), (0, size), (0, 0)]
    elif shape == "parallelogram":
        route = [(size, 0), (1.5 * size, .7 * size), (.5 * size, .7 * size), (0, 0)]
    else:
        radius = size / 2
        route = [(radius * sin(step * tau / 12), radius * (1 - cos(step * tau / 12))) for step in range(1, 12)]
        route.append((0, 0))
    x, y, yaw = pose
    c, s = cos(yaw), sin(yaw)
    return [(x + c * forward - s * left, y + s * forward + c * left) for forward, left in route]


def patrol_velocity(pose, goal):
    x, y, yaw = pose
    dx, dy = goal[0] - x, goal[1] - y
    speed = min(.065, hypot(dx, dy) * .7)
    angle = atan2(dy, dx) - yaw
    return speed * cos(angle), speed * sin(angle), 0.
