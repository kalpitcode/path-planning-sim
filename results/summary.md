# Results

Made by `python -m pathsim`. The README explains each column.

RRT did not solve every route. Its accuracy, turns, drive time and follow error cover only the runs that did, and in the maze those were shorter routes.

## All seven maps

| Planner | Solved | Planning time | Nodes explored | Path accuracy | Worst accuracy | Turns | Drive time | Follow error |
|---|---|---|---|---|---|---|---|---|
| Dijkstra | 100% | 1.6 ms | 646 | 91.9% | 79.6% | 6.5 | 24.4 s | 0.69 cm |
| A* | 100% | 0.6 ms | 198 | 91.9% | 79.6% | 6.7 | 24.4 s | 0.68 cm |
| Weighted A* | 100% | 0.4 ms | 137 | 91.4% | 77.5% | 6.6 | 24.5 s | 0.66 cm |
| Greedy best-first | 100% | 0.3 ms | 101 | 86.7% | 44.3% | 7.6 | 26.7 s | 0.70 cm |
| Theta* | 100% | 1.3 ms | 203 | 95.2% | 80.2% | 4.0 | 23.6 s | 0.52 cm |
| RRT | 86% | 54.5 ms | 217 | 76.2% | 35.3% | 23.8 | 25.5 s | 1.18 cm |

## Empty room

| Planner | Solved | Planning time | Nodes explored | Path accuracy | Worst accuracy | Turns | Drive time | Follow error |
|---|---|---|---|---|---|---|---|---|
| Dijkstra | 100% | 2.6 ms | 979 | 95.4% | 92.4% | 2.8 | 15.5 s | 0.44 cm |
| A* | 100% | 0.3 ms | 63 | 95.4% | 92.4% | 2.4 | 15.5 s | 0.39 cm |
| Weighted A* | 100% | 0.1 ms | 27 | 95.4% | 92.4% | 1.0 | 15.4 s | 0.28 cm |
| Greedy best-first | 100% | 0.1 ms | 27 | 95.4% | 92.4% | 1.0 | 15.4 s | 0.28 cm |
| Theta* | 100% | 0.6 ms | 36 | 100.0% | 100.0% | 0.0 | 14.7 s | 0.20 cm |
| RRT | 100% | 0.5 ms | 49 | 80.9% | 57.5% | 17.5 | 19.1 s | 1.14 cm |

## Scattered obstacles

| Planner | Solved | Planning time | Nodes explored | Path accuracy | Worst accuracy | Turns | Drive time | Follow error |
|---|---|---|---|---|---|---|---|---|
| Dijkstra | 100% | 1.4 ms | 524 | 92.3% | 79.6% | 7.2 | 19.4 s | 0.74 cm |
| A* | 100% | 0.4 ms | 123 | 92.3% | 79.6% | 8.1 | 19.5 s | 0.78 cm |
| Weighted A* | 100% | 0.3 ms | 75 | 91.4% | 77.5% | 9.5 | 19.6 s | 0.84 cm |
| Greedy best-first | 100% | 0.2 ms | 50 | 87.2% | 64.8% | 10.7 | 20.9 s | 0.93 cm |
| Theta* | 100% | 1.0 ms | 131 | 96.5% | 82.8% | 3.1 | 18.4 s | 0.41 cm |
| RRT | 97% | 54.1 ms | 215 | 76.7% | 42.5% | 23.3 | 25.1 s | 1.20 cm |

## Narrow passages

| Planner | Solved | Planning time | Nodes explored | Path accuracy | Worst accuracy | Turns | Drive time | Follow error |
|---|---|---|---|---|---|---|---|---|
| Dijkstra | 100% | 2.2 ms | 840 | 91.9% | 89.4% | 6.0 | 25.2 s | 0.60 cm |
| A* | 100% | 1.3 ms | 409 | 91.9% | 89.4% | 6.4 | 25.1 s | 0.60 cm |
| Weighted A* | 100% | 1.0 ms | 307 | 91.4% | 89.4% | 6.4 | 25.1 s | 0.59 cm |
| Greedy best-first | 100% | 0.7 ms | 200 | 84.3% | 69.4% | 7.0 | 27.7 s | 0.62 cm |
| Theta* | 100% | 2.7 ms | 419 | 97.1% | 95.2% | 2.6 | 23.5 s | 0.38 cm |
| RRT | 94% | 157.1 ms | 509 | 73.8% | 55.7% | 30.9 | 32.6 s | 1.19 cm |

## U-shaped trap

| Planner | Solved | Planning time | Nodes explored | Path accuracy | Worst accuracy | Turns | Drive time | Follow error |
|---|---|---|---|---|---|---|---|---|
| Dijkstra | 100% | 1.9 ms | 754 | 94.5% | 91.5% | 3.9 | 19.7 s | 0.50 cm |
| A* | 100% | 0.9 ms | 266 | 94.5% | 91.5% | 3.2 | 19.6 s | 0.45 cm |
| Weighted A* | 100% | 0.7 ms | 196 | 93.9% | 87.4% | 3.1 | 19.8 s | 0.44 cm |
| Greedy best-first | 100% | 0.5 ms | 152 | 88.0% | 68.6% | 3.5 | 21.7 s | 0.47 cm |
| Theta* | 100% | 1.9 ms | 281 | 98.2% | 95.0% | 1.1 | 18.9 s | 0.30 cm |
| RRT | 100% | 21.9 ms | 225 | 75.7% | 49.6% | 25.1 | 26.7 s | 1.12 cm |

## Maze

| Planner | Solved | Planning time | Nodes explored | Path accuracy | Worst accuracy | Turns | Drive time | Follow error |
|---|---|---|---|---|---|---|---|---|
| Dijkstra | 100% | 0.5 ms | 257 | 84.5% | 80.2% | 15.9 | 53.1 s | 1.30 cm |
| A* | 100% | 0.4 ms | 213 | 84.5% | 80.2% | 15.9 | 53.1 s | 1.30 cm |
| Weighted A* | 100% | 0.3 ms | 194 | 84.3% | 80.2% | 16.0 | 53.2 s | 1.31 cm |
| Greedy best-first | 100% | 0.3 ms | 152 | 77.1% | 44.3% | 17.5 | 60.3 s | 1.26 cm |
| Theta* | 100% | 0.7 ms | 215 | 84.5% | 80.2% | 15.9 | 53.1 s | 1.30 cm |
| RRT | 10% | 123.3 ms | 236 | 84.1% | 78.3% | 27.5 | 28.6 s | 1.26 cm |

## Rooms and corridor

| Planner | Solved | Planning time | Nodes explored | Path accuracy | Worst accuracy | Turns | Drive time | Follow error |
|---|---|---|---|---|---|---|---|---|
| Dijkstra | 100% | 1.7 ms | 660 | 92.6% | 88.3% | 5.2 | 20.7 s | 0.62 cm |
| A* | 100% | 0.6 ms | 196 | 92.6% | 88.3% | 6.0 | 20.7 s | 0.64 cm |
| Weighted A* | 100% | 0.4 ms | 116 | 91.6% | 82.0% | 6.1 | 20.9 s | 0.65 cm |
| Greedy best-first | 100% | 0.3 ms | 88 | 85.8% | 65.0% | 8.2 | 22.9 s | 0.72 cm |
| Theta* | 100% | 1.2 ms | 213 | 95.6% | 92.4% | 3.1 | 19.9 s | 0.49 cm |
| RRT | 100% | 15.6 ms | 162 | 76.0% | 53.6% | 24.6 | 26.4 s | 1.23 cm |

## Warehouse aisles

| Planner | Solved | Planning time | Nodes explored | Path accuracy | Worst accuracy | Turns | Drive time | Follow error |
|---|---|---|---|---|---|---|---|---|
| Dijkstra | 100% | 1.2 ms | 506 | 92.2% | 87.4% | 4.9 | 17.3 s | 0.61 cm |
| A* | 100% | 0.3 ms | 115 | 92.2% | 87.4% | 4.8 | 17.3 s | 0.62 cm |
| Weighted A* | 100% | 0.1 ms | 44 | 91.7% | 85.1% | 4.0 | 17.3 s | 0.54 cm |
| Greedy best-first | 100% | 0.1 ms | 37 | 89.3% | 76.3% | 5.1 | 17.9 s | 0.62 cm |
| Theta* | 100% | 0.7 ms | 126 | 94.6% | 91.7% | 2.4 | 16.8 s | 0.58 cm |
| RRT | 100% | 8.9 ms | 126 | 73.1% | 35.3% | 21.4 | 23.3 s | 1.21 cm |
