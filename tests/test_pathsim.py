import heapq
import math
import random

import pytest

from pathsim.geometry import ShortestPaths, line_free, path_length
from pathsim.maps import all_maps, inflate, reachable
from pathsim.planners import PLANNERS, SQRT2, _neighbours, rrt
from pathsim.robot import RADIUS, drive, wall_distance

MAPS = {m.key: m for m in all_maps()}
GRID_PLANNERS = [name for name in PLANNERS if name != "RRT"]


def grid(*rows):
    return [[c == "#" for c in row] for row in rows]


def centre(cell):
    return cell[0] + 0.5, cell[1] + 0.5


def grid_distance(blocked, start, goal):
    """Independent check: relax every cell until nothing improves (no early exit)."""
    best, heap = {start: 0.0}, [(0.0, start)]
    while heap:
        d, cell = heapq.heappop(heap)
        for other, step in _neighbours(blocked, cell):
            if d + step < best.get(other, math.inf) - 1e-12:
                best[other] = d + step
                heapq.heappush(heap, (d + step, other))
    return best.get(goal, math.inf)


# Maps

def test_seven_different_maps():
    assert len(MAPS) == 7
    assert len({str(m.walls) for m in MAPS.values()}) == 7


@pytest.mark.parametrize("m", MAPS.values(), ids=MAPS)
def test_map_is_closed_and_solvable(m):
    assert all(m.walls[0]) and all(m.walls[-1])
    assert all(row[0] and row[-1] for row in m.walls)
    assert m.goal in reachable(m.blocked, m.start)


@pytest.mark.parametrize("m", MAPS.values(), ids=MAPS)
def test_routes_are_repeatable_and_reachable(m):
    routes = m.routes(20)
    assert len(routes) == 21 and routes == m.routes(20)
    assert all(b in reachable(m.blocked, a) for a, b in routes)


# Straight lines

def test_line_is_blocked_by_wall_and_by_corners():
    g = grid("#####", "#...#", "#.#.#", "#...#", "#####")
    assert line_free(g, 1.5, 1.5, 3.5, 1.5)
    assert not line_free(g, 1.5, 1.5, 3.5, 3.5)  # through the middle block
    assert not line_free(g, 1.5, 2.5, 2.5, 1.5)  # exactly over its corner


def test_line_matches_dense_sampling():
    rng = random.Random(1)
    blocked = MAPS["scattered"].blocked
    cells = sorted(reachable(blocked, MAPS["scattered"].start))
    outcomes = set()
    for _ in range(1500):
        (ax, ay), (bx, by) = rng.choice(cells), rng.choice(cells)
        a = (ax + rng.random(), ay + rng.random())
        b = (bx + rng.random(), by + rng.random())
        n = int(math.dist(a, b) * 200) + 1
        hits = sum(blocked[int(a[1] + (b[1] - a[1]) * i / n)][int(a[0] + (b[0] - a[0]) * i / n)]
                   for i in range(n + 1))
        free = line_free(blocked, *a, *b)
        outcomes.add(free)
        if hits:
            assert not free
        elif not free:  # the samples may only have missed a tiny corner
            assert 0 < _blocked_length(blocked, a, b) < 0.01
    assert outcomes == {True, False}


def _blocked_length(blocked, a, b):
    n = 200_000
    inside = sum(blocked[int(a[1] + (b[1] - a[1]) * i / n)][int(a[0] + (b[0] - a[0]) * i / n)]
                 for i in range(n + 1))
    return inside / n * math.dist(a, b)


# True shortest path

def test_shortest_path_around_one_block():
    walls = [[x in (0, 10) or y in (0, 10) for x in range(11)] for y in range(11)]
    walls[5][5] = True  # blocks cells 4 to 6 once inflated, i.e. the square from 4 to 7
    expected = 2 * math.dist((2.5, 5.5), (4, 4)) + 3
    assert ShortestPaths(inflate(walls)).length((2.5, 5.5), (8.5, 5.5)) == pytest.approx(expected)


def test_shortest_path_does_not_squeeze_between_touching_blocks():
    g = grid("######", "#..#.#", "#..#.#", "###..#", "#....#", "######")
    assert ShortestPaths(g).length((1.5, 1.5), (4.5, 4.5)) == math.inf


# Planners

@pytest.mark.parametrize("name", PLANNERS)
@pytest.mark.parametrize("m", MAPS.values(), ids=MAPS)
def test_paths_are_valid_and_never_beat_the_true_shortest(m, name):
    truth = ShortestPaths(m.blocked)
    solved = 0
    for start, goal in m.routes(4):
        path = PLANNERS[name](m.blocked, start, goal, seed=3).path
        if path is None:
            assert name == "RRT"
            continue
        solved += 1
        assert path[0] == centre(start) and path[-1] == centre(goal)
        assert all(line_free(m.blocked, *a, *b) for a, b in zip(path, path[1:]))
        assert path_length(path) >= truth.length(centre(start), centre(goal)) - 1e-6
    # RRT often runs out of samples in the maze's narrow corridors, which is a real result
    assert solved or (name, m.key) == ("RRT", "maze")


@pytest.mark.parametrize("m", MAPS.values(), ids=MAPS)
def test_search_guarantees(m):
    for start, goal in m.routes(6):
        best = grid_distance(m.blocked, start, goal)
        length = {n: path_length(PLANNERS[n](m.blocked, start, goal).path) for n in GRID_PLANNERS}
        assert length["Dijkstra"] == pytest.approx(best)
        assert length["A*"] == pytest.approx(best)
        assert best - 1e-6 <= length["Weighted A*"] <= 1.5 * best + 1e-6
        assert length["Greedy best-first"] >= best - 1e-6
        nodes = {n: PLANNERS[n](m.blocked, start, goal).nodes for n in ("Dijkstra", "A*")}
        assert nodes["A*"] <= nodes["Dijkstra"]


@pytest.mark.parametrize("name", PLANNERS)
def test_no_path_is_reported(name):
    g = grid("#######", "#..#..#", "#..#..#", "#######")
    plan = PLANNERS[name](g, (1, 1), (5, 1), seed=0)
    assert plan.path is None


def test_diagonal_steps_do_not_cut_corners():
    g = grid("####", "#.##", "#..#", "####")
    assert dict(_neighbours(g, (1, 1))) == {(1, 2): 1.0}
    assert dict(_neighbours(grid("####", "#..#", "#..#", "####"), (1, 1)))[(2, 2)] == SQRT2


def test_rrt_depends_only_on_the_seed():
    m = MAPS["rooms"]
    run = [rrt(m.blocked, m.start, m.goal, seed=s).path for s in (1, 1, 2)]
    assert run[0] == run[1] != run[2]


# Robot

def test_wall_distance():
    walls = MAPS["empty"].walls
    assert wall_distance(walls, 0.5, 2.0) == pytest.approx(0.25)
    assert wall_distance(walls, 0.45, 0.45) == pytest.approx(0.2)


def test_robot_without_noise_stays_on_a_straight_path():
    result = drive(MAPS["empty"].walls, [(4.5, 10.5), (40.5, 10.5)], noise=False)
    assert result.arrived and not result.collided
    assert result.max_error < 1e-6
    assert result.travelled == pytest.approx(9.0, abs=0.06)


def test_robot_reports_a_collision():
    walls = MAPS["trap"].walls
    assert drive(walls, [(20.5, 15.5), (40.5, 15.5)]).collided  # path goes through a wall


@pytest.mark.parametrize("m", MAPS.values(), ids=MAPS)
def test_robot_reaches_the_goal(m):
    path = PLANNERS["A*"](m.blocked, m.start, m.goal).path
    result = drive(m.walls, path, seed=5)
    assert result.arrived and not result.collided
    assert result.clearance > 0 and result.max_error < 0.25 - RADIUS
