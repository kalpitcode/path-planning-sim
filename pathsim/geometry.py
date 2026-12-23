"""Straight-line checks and the true shortest path, both exact for grid maps."""

import heapq
import math

INF = math.inf


def path_length(path) -> float:
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def line_free(blocked, x0, y0, x1, y1) -> bool:
    """True if the straight line stays in free cells.

    It visits each cell the line enters. Where the line passes exactly through a cell
    corner, both cells beside that corner must be free too, which is the same rule the
    grid planners use for diagonal steps.
    """
    cx, cy, ex, ey = int(x0), int(y0), int(x1), int(y1)
    if blocked[cy][cx] or blocked[ey][ex]:
        return False
    dx, dy = x1 - x0, y1 - y0
    sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
    # tx, ty: how far along the line (0 to 1) the next vertical / horizontal grid line is
    step_x, step_y = (abs(1 / dx) if dx else INF), (abs(1 / dy) if dy else INF)
    tx = ((cx + 1 - x0) if dx > 0 else (x0 - cx)) * step_x if dx else INF
    ty = ((cy + 1 - y0) if dy > 0 else (y0 - cy)) * step_y if dy else INF
    while (cx, cy) != (ex, ey) and min(tx, ty) <= 1 + 1e-9:
        if abs(tx - ty) < 1e-9:
            if blocked[cy][cx + sx] or blocked[cy + sy][cx]:
                return False
            cx, cy, tx, ty = cx + sx, cy + sy, tx + step_x, ty + step_y
        elif tx < ty:
            cx, tx = cx + sx, tx + step_x
        else:
            cy, ty = cy + sy, ty + step_y
        if blocked[cy][cx]:
            return False
    return True


def _touching_line_free(blocked, a, b) -> bool:
    """Like line_free, but the line may run along or touch the edge of a blocked cell."""
    (x0, y0), (x1, y1) = a, b
    dx, dy = x1 - x0, y1 - y0
    cuts = {0.0, 1.0}
    if dx:
        cuts.update((x - x0) / dx for x in range(math.ceil(min(x0, x1)), math.floor(max(x0, x1)) + 1))
    if dy:
        cuts.update((y - y0) / dy for y in range(math.ceil(min(y0, y1)), math.floor(max(y0, y1)) + 1))
    cuts = sorted(cuts)
    for t0, t1 in zip(cuts, cuts[1:]):
        if t1 - t0 < 1e-9:
            continue
        mid = (t0 + t1) / 2
        x, y = x0 + mid * dx, y0 + mid * dy
        if not dx and float(x0).is_integer():  # on a vertical grid line
            sides = [(int(x) - 1, int(y)), (int(x), int(y))]
        elif not dy and float(y0).is_integer():  # on a horizontal grid line
            sides = [(int(x), int(y) - 1), (int(x), int(y))]
        else:
            sides = [(int(x), int(y))]
        if all(blocked[cy][cx] for cx, cy in sides):
            return False
    if dx and dy:  # do not squeeze between two blocked cells that meet at a corner
        for t in cuts[1:-1]:
            x, y = x0 + t * dx, y0 + t * dy
            i, j = round(x), round(y)
            if abs(x - i) < 1e-9 and abs(y - j) < 1e-9:
                if dx * dy > 0:
                    pinched = blocked[j - 1][i] and blocked[j][i - 1]
                else:
                    pinched = blocked[j - 1][i - 1] and blocked[j][i]
                if pinched:
                    return False
    return True


class ShortestPaths:
    """Exact shortest routes, used as the 100% mark for path accuracy.

    In a space with polygon obstacles, the shortest route is made of straight lines
    that only bend at obstacle corners. So it is enough to connect all corners that can
    see each other and search that graph. It is slow to build and is not one of the
    planners being compared.
    """

    def __init__(self, blocked):
        self.blocked = blocked
        self.corners = [
            (x, y)
            for y in range(1, len(blocked))
            for x in range(1, len(blocked[0]))
            if blocked[y - 1][x - 1] + blocked[y - 1][x] + blocked[y][x - 1] + blocked[y][x] == 1
        ]
        self.edges = {corner: [] for corner in self.corners}
        for i, a in enumerate(self.corners):
            for b in self.corners[i + 1:]:
                if _touching_line_free(blocked, a, b):
                    length = math.dist(a, b)
                    self.edges[a].append((b, length))
                    self.edges[b].append((a, length))

    def length(self, start, goal) -> float:
        """Shortest distance between two points, or infinity if there is no route."""
        if _touching_line_free(self.blocked, start, goal):
            return math.dist(start, goal)
        to_goal = {c: math.dist(c, goal) for c in self.corners
                   if _touching_line_free(self.blocked, c, goal)}
        best = {c: math.dist(start, c) for c in self.corners
                if _touching_line_free(self.blocked, start, c)}
        heap = [(d, c) for c, d in best.items()]
        heapq.heapify(heap)
        answer = INF
        while heap:
            d, corner = heapq.heappop(heap)
            if d >= answer:
                break
            if d > best[corner]:
                continue
            if corner in to_goal:
                answer = min(answer, d + to_goal[corner])
            for other, length in self.edges[corner]:
                if d + length < best.get(other, INF):
                    best[other] = d + length
                    heapq.heappush(heap, (d + length, other))
        return answer
