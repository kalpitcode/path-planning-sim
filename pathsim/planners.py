"""Six path planners with the same inputs and outputs.

Every planner takes the blocked grid, a start cell and a goal cell, and returns a Plan.
Paths are lists of (x, y) points in cells, from the start cell's centre to the goal's.
"""

import heapq
import math
import random
from dataclasses import dataclass, field

from .geometry import line_free

SQRT2 = math.sqrt(2)
MOVES = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]


@dataclass
class Plan:
    path: list[tuple[float, float]] | None  # None if no path was found
    explored: list = field(default_factory=list)  # cells in order, or tree edges for RRT

    @property
    def nodes(self) -> int:
        return len(self.explored)


def _centre(cell):
    return cell[0] + 0.5, cell[1] + 0.5


def _neighbours(blocked, cell):
    """Free neighbours in 8 directions. Diagonal steps may not cut a blocked corner."""
    x, y = cell
    for dx, dy, cost in MOVES:
        nx, ny = x + dx, y + dy
        if blocked[ny][nx]:
            continue
        if dx and dy and (blocked[y][nx] or blocked[ny][x]):
            continue
        yield (nx, ny), cost


def _trace(parent, cell):
    cells = [cell]
    while parent[cell] != cell:
        cell = parent[cell]
        cells.append(cell)
    return [_centre(c) for c in reversed(cells)]


def _simplify(path):
    """Drop points in the middle of a straight run. The route itself does not change."""
    kept = path[:1]
    for before, here, after in zip(path, path[1:], path[2:]):
        ax, ay = here[0] - before[0], here[1] - before[1]
        bx, by = after[0] - here[0], after[1] - here[1]
        if abs(ax * by - ay * bx) > 1e-9:
            kept.append(here)
    return kept + path[-1:] if len(path) > 1 else path


def _grid_search(blocked, start, goal, g_weight, h_weight):
    """Shared search loop. It always expands the open cell with the lowest
    g_weight * (distance so far) + h_weight * (estimated distance left)."""

    def estimate(cell):  # exact distance on an empty 8-direction grid
        dx, dy = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
        return max(dx, dy) + (SQRT2 - 1) * min(dx, dy)

    cost, parent = {start: 0.0}, {start: start}
    closed, explored = set(), []
    h = estimate(start)
    heap = [(h_weight * h, h, start)]
    while heap:
        _, _, cell = heapq.heappop(heap)
        if cell in closed:
            continue
        closed.add(cell)
        explored.append(cell)
        if cell == goal:
            return Plan(_simplify(_trace(parent, cell)), explored)
        for other, step in _neighbours(blocked, cell):
            if other in closed:
                continue
            new_cost = cost[cell] + step
            if new_cost < cost.get(other, math.inf):
                cost[other], parent[other] = new_cost, cell
                h = estimate(other)
                heapq.heappush(heap, (g_weight * new_cost + h_weight * h, h, other))
    return Plan(None, explored)


def dijkstra(blocked, start, goal, seed=0):
    return _grid_search(blocked, start, goal, 1, 0)


def a_star(blocked, start, goal, seed=0):
    return _grid_search(blocked, start, goal, 1, 1)


def weighted_a_star(blocked, start, goal, seed=0):
    return _grid_search(blocked, start, goal, 1, 1.5)


def greedy(blocked, start, goal, seed=0):
    return _grid_search(blocked, start, goal, 0, 1)


def theta_star(blocked, start, goal, seed=0):
    """A* whose path may skip ahead to any cell in line of sight, so it can turn at any
    angle instead of only in steps of 45 degrees."""
    gx, gy = goal
    cost, parent = {start: 0.0}, {start: start}
    closed, explored = set(), []
    h = math.dist(start, goal)
    heap = [(h, h, start)]
    while heap:
        _, _, cell = heapq.heappop(heap)
        if cell in closed:
            continue
        closed.add(cell)
        explored.append(cell)
        if cell == goal:
            return Plan(_simplify(_trace(parent, cell)), explored)
        above = parent[cell]
        ax, ay = _centre(above)
        for other, step in _neighbours(blocked, cell):
            if other in closed:
                continue
            old_cost = cost.get(other, math.inf)
            # By the triangle inequality the direct line is never longer
            direct = cost[above] + math.dist(above, other)
            if direct < old_cost and line_free(blocked, ax, ay, other[0] + 0.5, other[1] + 0.5):
                cost[other], parent[other] = direct, above
            elif cost[cell] + step < old_cost:
                cost[other], parent[other] = cost[cell] + step, cell
            else:
                continue
            h = math.hypot(other[0] - gx, other[1] - gy)
            heapq.heappush(heap, (cost[other] + h, h, other))
    return Plan(None, explored)


def rrt(blocked, start, goal, seed=0, max_samples=5000, step=2.0, goal_bias=0.1):
    """Grow a random tree from the start until it can see a nearby goal."""
    rng = random.Random(seed)
    height, width = len(blocked), len(blocked[0])
    (sx, sy), (gx, gy) = _centre(start), _centre(goal)
    xs, ys, parent, edges = [sx], [sy], [0], []
    for _ in range(max_samples):
        if rng.random() < goal_bias:
            x, y = gx, gy
        else:
            x, y = rng.uniform(1, width - 1), rng.uniform(1, height - 1)
        near = min(range(len(xs)), key=lambda i: (xs[i] - x) ** 2 + (ys[i] - y) ** 2)
        nx, ny = xs[near], ys[near]
        distance = math.hypot(x - nx, y - ny)
        if distance < 1e-9:
            continue
        if distance > step:
            x, y = nx + (x - nx) * step / distance, ny + (y - ny) * step / distance
        if not line_free(blocked, nx, ny, x, y):
            continue
        xs.append(x)
        ys.append(y)
        parent.append(near)
        edges.append((nx, ny, x, y))
        if math.hypot(gx - x, gy - y) <= step and line_free(blocked, x, y, gx, gy):
            path, i = [(gx, gy)], len(xs) - 1
            while i:
                path.append((xs[i], ys[i]))
                i = parent[i]
            path.append((sx, sy))
            path = [p for i, p in enumerate(path) if i == 0 or p != path[i - 1]]
            return Plan(path[::-1], edges)
    return Plan(None, edges)


PLANNERS = {
    "Dijkstra": dijkstra,
    "A*": a_star,
    "Weighted A*": weighted_a_star,
    "Greedy best-first": greedy,
    "Theta*": theta_star,
    "RRT": rrt,
}
RANDOM_PLANNERS = {"RRT"}
