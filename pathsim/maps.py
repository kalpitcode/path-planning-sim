"""The seven test maps.

A map is a grid of square cells. `walls` marks the real obstacles. `blocked` also
marks every cell next to a wall, so a planner can treat the robot as a point: if the
robot's centre stays in unblocked cells, its body cannot touch a wall.

Positions are (x, y) in cells, with y pointing down. Cell (3, 5) covers x from 3 to 4
and y from 5 to 6, so its centre is (3.5, 5.5).
"""

import random
from collections import deque
from dataclasses import dataclass, field

CELL_M = 0.25  # size of one cell in metres
WIDTH, HEIGHT = 49, 33  # 12.25 m x 8.25 m


@dataclass
class Map:
    key: str
    name: str
    tests: str
    walls: list[list[bool]]
    start: tuple[int, int]
    goal: tuple[int, int]
    blocked: list[list[bool]] = field(init=False)

    def __post_init__(self):
        self.blocked = inflate(self.walls)
        for cell in (self.start, self.goal):
            if self.blocked[cell[1]][cell[0]]:
                raise ValueError(f"{self.key}: {cell} is not free")

    def routes(self, extra: int) -> list[tuple[tuple[int, int], tuple[int, int]]]:
        """The main start and goal, then `extra` random pairs that are far apart."""
        rng = random.Random(f"routes-{self.key}")
        cells = sorted(reachable(self.blocked, self.start))
        pairs = [(self.start, self.goal)]
        while len(pairs) <= extra:
            a, b = rng.choice(cells), rng.choice(cells)
            if (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 >= 18**2:
                pairs.append((a, b))
        return pairs


def inflate(walls):
    """Block every cell that touches a wall, diagonals included."""
    height, width = len(walls), len(walls[0])
    return [
        [
            any(
                walls[ny][nx]
                for ny in range(max(0, y - 1), min(height, y + 2))
                for nx in range(max(0, x - 1), min(width, x + 2))
            )
            for x in range(width)
        ]
        for y in range(height)
    ]


def reachable(blocked, start):
    """All cells that can be reached from `start`."""
    seen = {start}
    queue = deque([start])
    while queue:
        x, y = queue.popleft()
        for cell in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if cell not in seen and not blocked[cell[1]][cell[0]]:
                seen.add(cell)
                queue.append(cell)
    return seen


def _room():
    return [
        [x in (0, WIDTH - 1) or y in (0, HEIGHT - 1) for x in range(WIDTH)]
        for y in range(HEIGHT)
    ]


def _fill(walls, x0, y0, x1, y1, value=True):
    """Set all cells from (x0, y0) to (x1, y1), both included."""
    for y in range(y0, y1 + 1):
        for x in range(x0, x1 + 1):
            walls[y][x] = value


def empty_room():
    return Map("empty", "Empty room", "Basic check: nothing is in the way",
               _room(), (4, 4), (44, 21))


def scattered():
    start, goal = (3, 3), (45, 29)
    rng = random.Random(7)
    while True:
        walls = _room()
        for _ in range(42):
            w, h = rng.randint(1, 3), rng.randint(1, 3)
            x, y = rng.randint(2, WIDTH - 5), rng.randint(2, HEIGHT - 5)
            near_ends = any(abs(x - cx) < 5 and abs(y - cy) < 5 for cx, cy in (start, goal))
            if not near_ends:
                _fill(walls, x, y, x + w - 1, y + h - 1)
        if goal in reachable(inflate(walls), start):
            return Map("scattered", "Scattered obstacles", "Weaving between many small boxes",
                       walls, start, goal)


def narrow_passage():
    walls = _room()
    _fill(walls, 16, 1, 16, HEIGHT - 2)
    _fill(walls, 16, 4, 16, 6, False)
    _fill(walls, 32, 1, 32, HEIGHT - 2)
    _fill(walls, 32, 26, 32, 28, False)
    return Map("narrow", "Narrow passages", "Two gaps of 0.75 m for a robot 0.30 m wide",
               walls, (5, 27), (43, 5))


def u_trap():
    walls = _room()
    _fill(walls, 14, 7, 34, 7)
    _fill(walls, 14, 25, 34, 25)
    _fill(walls, 34, 7, 34, 25)
    return Map("trap", "U-shaped trap", "A dead end directly between start and goal",
               walls, (5, 15), (43, 15))


def maze():
    """Corridors three cells wide, with some walls removed so there is a choice of route."""
    rng = random.Random(11)
    walls = [[True] * WIDTH for _ in range(HEIGHT)]
    cols, rows = (WIDTH - 1) // 4, (HEIGHT - 1) // 4

    def carve(a, b):
        (ax, ay), (bx, by) = sorted((a, b))
        _fill(walls, ax * 4 + 1, min(ay, by) * 4 + 1, bx * 4 + 3, max(ay, by) * 4 + 3, False)

    def neighbours(cell):
        x, y = cell
        options = ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1))
        return [(i, j) for i, j in options if 0 <= i < cols and 0 <= j < rows]

    seen, stack = {(0, 0)}, [(0, 0)]
    while stack:
        options = [n for n in neighbours(stack[-1]) if n not in seen]
        if not options:
            stack.pop()
            continue
        chosen = rng.choice(options)
        carve(stack[-1], chosen)
        seen.add(chosen)
        stack.append(chosen)
    for _ in range(16):
        cell = (rng.randrange(cols), rng.randrange(rows))
        carve(cell, rng.choice(neighbours(cell)))
    return Map("maze", "Maze", "Long winding corridors with several routes",
               walls, (2, 2), (46, 30))


def rooms():
    walls = _room()
    _fill(walls, 1, 13, WIDTH - 2, 13)
    _fill(walls, 1, 19, WIDTH - 2, 19)
    for x in (16, 32):
        _fill(walls, x, 1, x, 12)
    for x in (12, 24, 36):
        _fill(walls, x, 20, x, HEIGHT - 2)
    for x in (10, 22, 40):  # doors to the upper rooms
        _fill(walls, x, 13, x + 3, 13, False)
    for x in (4, 17, 28, 38):  # doors to the lower rooms
        _fill(walls, x, 19, x + 3, 19, False)
    _fill(walls, 16, 4, 16, 7, False)  # doors between rooms
    _fill(walls, 24, 25, 24, 28, False)
    return Map("rooms", "Rooms and corridor", "An indoor layout where every route uses doors",
               walls, (4, 4), (45, 29))


def warehouse():
    walls = _room()
    for y in range(5, HEIGHT - 5, 6):
        for x in range(5, WIDTH - 8, 11):
            _fill(walls, x, y, x + 6, y + 1)
    return Map("warehouse", "Warehouse aisles", "Rows of shelves with many equal routes",
               walls, (2, 2), (46, 30))


def all_maps() -> list[Map]:
    return [empty_room(), scattered(), narrow_passage(), u_trap(), maze(), rooms(), warehouse()]
