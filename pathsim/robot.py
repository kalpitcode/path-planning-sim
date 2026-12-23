"""A two-wheeled robot that drives along a planned path.

It works like a simple real robot: it turns on the spot for sharp corners and otherwise
steers towards a point a little way ahead on the path (pure pursuit). Its motors and its
position estimate are slightly wrong at every step, so it never follows the path exactly.
All units here are metres, seconds and radians.
"""

import math
import random
from dataclasses import dataclass

from .maps import CELL_M

RADIUS = 0.15
MAX_SPEED = 0.5
MAX_TURN = 2.0
DT = 0.05
LOOKAHEAD = 0.25
GOAL_TOLERANCE = 0.05
MOTOR_NOISE = 0.05  # standard deviation, as a share of the commanded speed
POSITION_NOISE = 0.01  # standard deviation of the position estimate, in metres
HEADING_NOISE = math.radians(1)
SPACING = 0.02  # distance between the points that the path is split into


@dataclass
class Drive:
    arrived: bool
    collided: bool
    seconds: float
    travelled: float
    mean_error: float  # distance from the planned path
    max_error: float
    goal_error: float
    clearance: float  # smallest gap between the robot's body and a wall
    trace: list[tuple[float, float, float]]  # x, y and heading at every step


def _angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _split(path):
    """Points along the path, close together."""
    points = [path[0]]
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        n = max(1, math.ceil(math.hypot(x1 - x0, y1 - y0) / SPACING))
        points += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(1, n + 1)]
    return points


def _segment_distance(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0 if not length2 else max(0, min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def wall_distance(walls, x, y, reach=4):
    """Distance from a point to the nearest wall, looking up to `reach` cells away."""
    cx, cy = int(x / CELL_M), int(y / CELL_M)
    best = reach * CELL_M
    for j in range(max(0, cy - reach), min(len(walls), cy + reach + 1)):
        for i in range(max(0, cx - reach), min(len(walls[0]), cx + reach + 1)):
            if walls[j][i]:
                dx = max(i * CELL_M - x, 0, x - (i + 1) * CELL_M)
                dy = max(j * CELL_M - y, 0, y - (j + 1) * CELL_M)
                best = min(best, math.hypot(dx, dy))
    return best


def drive(walls, path_cells, seed=0, noise=True) -> Drive:
    """Follow a path given in cells and measure how well it went."""
    rng = random.Random(seed)
    scale = 1.0 if noise else 0.0
    path = [(x * CELL_M, y * CELL_M) for x, y in path_cells]
    points = _split(path)
    goal = points[-1]
    x, y = points[0]
    heading = math.atan2(path[1][1] - y, path[1][0] - x) if len(path) > 1 else 0.0
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    limit = int((length / MAX_SPEED * 6 + 30) / DT)

    progress, turning, travelled, steps = 0, False, 0.0, 0
    errors, trace, clearance = [], [(x, y, heading)], wall_distance(walls, x, y) - RADIUS
    arrived = math.dist((x, y), goal) <= GOAL_TOLERANCE
    while not arrived and steps < limit:
        # Where the robot thinks it is
        px = x + scale * rng.gauss(0, POSITION_NOISE)
        py = y + scale * rng.gauss(0, POSITION_NOISE)
        ph = heading + scale * rng.gauss(0, HEADING_NOISE)

        # Nearest path point, searching only a little ahead so it cannot skip a loop
        window = range(progress, min(len(points), progress + 15))
        progress = min(window, key=lambda i: (points[i][0] - px) ** 2 + (points[i][1] - py) ** 2)
        target = points[min(len(points) - 1, progress + round(LOOKAHEAD / SPACING))]
        distance = math.hypot(target[0] - px, target[1] - py)
        off = _angle(math.atan2(target[1] - py, target[0] - px) - ph)

        if abs(off) > math.radians(35):
            turning = True
        elif abs(off) < math.radians(8):
            turning = False
        if turning:
            speed, turn = 0.0, 3.0 * off
        else:
            speed = MAX_SPEED * min(1.0, math.dist((px, py), goal) / 0.3 + 0.15) * math.cos(off) ** 4
            turn = 2 * speed * math.sin(off) / max(distance, 0.05)
        turn = max(-MAX_TURN, min(MAX_TURN, turn))

        # What the motors actually do
        speed *= 1 + scale * rng.gauss(0, MOTOR_NOISE)
        turn *= 1 + scale * rng.gauss(0, MOTOR_NOISE)
        heading = _angle(heading + turn * DT)
        x += speed * math.cos(heading) * DT
        y += speed * math.sin(heading) * DT
        travelled += abs(speed) * DT
        steps += 1

        near = range(max(0, progress - 15), min(len(points) - 1, progress + 15))
        errors.append(min(
            (_segment_distance((x, y), points[i], points[i + 1]) for i in near),
            default=math.dist((x, y), goal),
        ))
        clearance = min(clearance, wall_distance(walls, x, y) - RADIUS)
        trace.append((x, y, heading))
        arrived = math.dist((x, y), goal) <= GOAL_TOLERANCE

    return Drive(
        arrived=arrived,
        collided=clearance < 0,
        seconds=steps * DT,
        travelled=travelled,
        mean_error=sum(errors) / len(errors) if errors else 0.0,
        max_error=max(errors, default=0.0),
        goal_error=math.dist((x, y), goal),
        clearance=clearance,
        trace=trace,
    )
