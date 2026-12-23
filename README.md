# Robot Path Planning Simulator

Six path planning algorithms compared on seven maps. Each one plans a route, then a simulated two-wheeled robot drives it. Written in Python with no libraries needed to run it.

**[Open the live demo](https://kalpitcode.github.io/path-planning-sim/)**

![Six planners after searching the same map; the robot has driven each route](docs/preview.png)

## Quick start

Requires Python 3.10 or newer.

```
python -m pathsim
```

This takes about 40 seconds. Then open `viewer/index.html` in a browser to watch the planners search and the robot drive. The page works without a server, and the repository already includes the results of one run.

## Results

Averages over 21 routes on each map, 147 in total. RRT is random, so it ran three times on each route.

| Planner | Solved | Planning time | Nodes explored | Path accuracy | Drive time | Follow error |
|---|---|---|---|---|---|---|
| Dijkstra | 100% | 1.6 ms | 646 | 91.9% | 24.4 s | 0.69 cm |
| A* | 100% | 0.6 ms | 198 | 91.9% | 24.4 s | 0.68 cm |
| Weighted A* | 100% | 0.4 ms | 137 | 91.4% | 24.5 s | 0.66 cm |
| Greedy best-first | 100% | 0.3 ms | 101 | 86.7% | 26.7 s | 0.70 cm |
| Theta* | 100% | 1.3 ms | 203 | 95.2% | 23.6 s | 0.52 cm |
| RRT | 86% | 54.5 ms | 217 | 76.2% | 25.5 s | 1.18 cm |

- **A\* found paths exactly as short as Dijkstra's while exploring 31% as many cells.** The cost estimate steers it towards the goal.
- **Theta\* gave the shortest paths and the fewest turns**, because it can turn at any angle. It took about twice as long to plan as A*.
- **Greedy search was fastest but unreliable.** On the main maze route its path was almost twice as long as A*'s.
- **RRT struggled in tight spaces.** It solved only 6 of its 63 maze runs, all on routes shorter than average.
- **The robot arrived on all 1,113 drives without a collision.** Its largest distance from the planned path was 7.2 cm.

RRT's accuracy, drive time and follow error cover only the runs that found a route. [results/summary.md](results/summary.md) has the numbers for each map, and [results/runs.csv](results/runs.csv) has every run.

## What the columns mean

| Column | Meaning |
|---|---|
| Solved | Share of runs that found a route |
| Planning time | Time to find a route or give up. The median of five repeats, except for RRT |
| Nodes explored | Cells examined. For RRT, points in its random tree |
| Path accuracy | True shortest distance divided by the length of the planned path |
| Drive time | Simulated time for the robot to reach the goal |
| Follow error | Average distance between the robot and the planned path |

The true shortest distance is calculated separately, by connecting all obstacle corners that can see each other. No planner can beat it, so 100% is the limit. A* stays below 100% because it can only turn in steps of 45 degrees.

## Maps

Each map is 12.25 m by 8.25 m, made of 25 cm cells.

| Map | What it tests |
|---|---|
| Empty room | Basic check: nothing is in the way |
| Scattered obstacles | Weaving between many small boxes |
| Narrow passages | Two gaps of 0.75 m for a robot 0.30 m wide |
| U-shaped trap | A dead end directly between start and goal |
| Maze | Long winding corridors with several routes |
| Rooms and corridor | An indoor layout where every route uses doors |
| Warehouse aisles | Rows of shelves with many equal routes |

## How it works

1. **`maps.py`** builds the maps and blocks every cell next to a wall, so the robot's body stays clear if its centre stays in free cells.
2. **`planners.py`** contains the six planners. Dijkstra, A*, weighted A* and greedy share one search loop and differ only in how they weigh distance so far against estimated distance left.
3. **`robot.py`** drives the path. The robot steers towards a point 25 cm ahead, turns on the spot at sharp corners, and has simulated motor and position errors.
4. **`geometry.py`** checks straight lines and finds the true shortest distance.
5. **`benchmark.py`** runs everything and saves the results.

To add a planner, write a function with the same inputs and outputs and add it to `PLANNERS`.

## Limitations

- This is a simplified 2D model, not Gazebo or a real robot. There is no wheel slip, no moving obstacles, and the map is known in advance.
- Times are for plain Python on one laptop (Intel Core i7-1255U). They change slightly between runs; all other numbers repeat exactly.
- RRT uses a 0.5 m step and stops after 5,000 samples. In a small trial on the maze, 15,000 samples solved more routes but took seconds, and no step size solved them all.
- Path accuracy only measures length, not smoothness or distance from walls.

## Tests

```
python -m pip install -r requirements-dev.txt
python -m pytest
```

The tests check, among other things, that every path stays in free space, that A* matches Dijkstra, and that no path is shorter than the true shortest distance.

## How it was built

The code, tests and this README were written with substantial help from an AI assistant.
