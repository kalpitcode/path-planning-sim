"""Run every planner on every map, drive the robot, and save the results.

    python -m pathsim            full run, about a minute
    python -m pathsim --routes 3 quicker and less reliable
"""

import argparse
import csv
import gc
import json
import statistics
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from .geometry import ShortestPaths, path_length
from .maps import CELL_M, HEIGHT, WIDTH, all_maps
from .planners import PLANNERS, RANDOM_PLANNERS
from .robot import DT, RADIUS, drive

ROOT = Path(__file__).resolve().parent.parent
REPEATS = 5  # timing repeats for planners that always do the same thing
SEEDS = 3  # runs per route for planners that use random numbers
FRAME_STEPS = 4  # the viewer keeps every 4th robot position


def plan_all(maps, extra_routes):
    """Plan every route. Runs in one process, because parallel work distorts timings."""
    runs = []
    gc.disable()
    try:
        for m in maps:
            for route, (start, goal) in enumerate(m.routes(extra_routes)):
                times = {name: [] for name in PLANNERS if name not in RANDOM_PLANNERS}
                plans = {}
                for _ in range(REPEATS):  # taking turns spreads any slow moment evenly
                    for name in times:
                        begin = time.perf_counter()
                        plans[name] = PLANNERS[name](m.blocked, start, goal)
                        times[name].append((time.perf_counter() - begin) * 1000)
                for name in PLANNERS:
                    if name in times:
                        results = [(0, plans[name], statistics.median(times[name]))]
                    else:
                        results = []
                        for seed in range(SEEDS):
                            begin = time.perf_counter()
                            plan = PLANNERS[name](m.blocked, start, goal, seed=1000 * route + seed)
                            results.append((seed, plan, (time.perf_counter() - begin) * 1000))
                    for seed, plan, ms in results:
                        runs.append({"map": m.key, "planner": name, "route": route, "seed": seed,
                                     "start": start, "goal": goal, "plan": plan, "plan_ms": ms})
                gc.collect()
    finally:
        gc.enable()
    return runs


def _shortest_lengths(args):
    blocked, routes = args
    truth = ShortestPaths(blocked)
    return [truth.length((a[0] + 0.5, a[1] + 0.5), (b[0] + 0.5, b[1] + 0.5)) for a, b in routes]


def _drive(args):
    walls, path, seed, keep_trace = args
    result = drive(walls, path, seed)
    if not keep_trace:
        result.trace = []
    return result


def measure(maps, runs, extra_routes, workers):
    """Add the true shortest length and the robot's drive to every run."""
    walls = {m.key: m.walls for m in maps}
    solved = [r for r in runs if r["plan"].path]
    with ProcessPoolExecutor(workers) as pool:
        lengths = pool.map(_shortest_lengths, [(m.blocked, m.routes(extra_routes)) for m in maps])
        shortest = {m.key: values for m, values in zip(maps, lengths)}
        jobs = [(walls[r["map"]], r["plan"].path, r["route"], r["route"] == 0) for r in solved]
        for run, result in zip(solved, pool.map(_drive, jobs, chunksize=8)):
            run["drive"] = result
    for run in runs:
        run["shortest_m"] = shortest[run["map"]][run["route"]] * CELL_M
        run["row"] = _row(run)


def _row(run):
    """The numbers for one run, as saved in runs.csv."""
    path, result = run["plan"].path, run.get("drive")
    row = {
        "map": run["map"], "planner": run["planner"], "route": run["route"], "seed": run["seed"],
        "solved": int(bool(path)),
        "plan_ms": round(run["plan_ms"], 3),
        "nodes": run["plan"].nodes,
        "shortest_m": round(run["shortest_m"], 3),
    }
    if path:
        length = path_length(path) * CELL_M
        row |= {
            "path_m": round(length, 3),
            "accuracy_pct": round(100 * run["shortest_m"] / length, 2),
            "turns": len(path) - 2,
            "arrived": int(result.arrived),
            "collided": int(result.collided),
            "drive_s": round(result.seconds, 2),
            "follow_error_cm": round(result.mean_error * 100, 3),
            "max_error_cm": round(result.max_error * 100, 2),
            "goal_error_cm": round(result.goal_error * 100, 2),
            "clearance_cm": round(result.clearance * 100, 2),
        }
    return row


def summarise(rows):
    """Averages for one group of runs. Path and driving numbers cover solved runs only."""
    solved = [r for r in rows if r["solved"]]

    def mean(key, group):
        return statistics.fmean(r[key] for r in group) if group else None

    return {
        "runs": len(rows),
        "solved_pct": 100 * len(solved) / len(rows),
        "plan_ms": mean("plan_ms", rows),
        "nodes": mean("nodes", rows),
        "accuracy_pct": mean("accuracy_pct", solved),
        "worst_accuracy_pct": min((r["accuracy_pct"] for r in solved), default=None),
        "turns": mean("turns", solved),
        "drive_s": mean("drive_s", solved),
        "follow_error_cm": mean("follow_error_cm", solved),
        "max_error_cm": max((r["max_error_cm"] for r in solved), default=None),
        "clearance_cm": min((r["clearance_cm"] for r in solved), default=None),
        "arrived": sum(r["arrived"] for r in solved),
        "collisions": sum(r["collided"] for r in solved),
    }


def summaries(maps, rows):
    """One summary per map and planner, then one per planner over all maps."""
    result = []
    for key in [m.key for m in maps] + ["all"]:
        for name in PLANNERS:
            group = [r for r in rows if r["planner"] == name and key in (r["map"], "all")]
            result.append({"map": key, "planner": name} | summarise(group))
    return result


def write_csv(path, rows):
    fields = list(max(rows, key=len))
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: round(v, 3) if isinstance(v, float) else v for k, v in row.items()})


def markdown(maps, summary):
    names = {m.key: m.name for m in maps} | {"all": "All seven maps"}
    lines = ["# Results", "", "Made by `python -m pathsim`. The README explains each column.", "",
             "RRT did not solve every route. Its accuracy, turns, drive time and follow error cover only the "
             "runs that did, and in the maze those were shorter routes.", ""]
    for key in ["all"] + [m.key for m in maps]:
        lines += [
            f"## {names[key]}", "",
            "| Planner | Solved | Planning time | Nodes explored | Path accuracy | Worst accuracy "
            "| Turns | Drive time | Follow error |",
            "|---|---|---|---|---|---|---|---|---|",
        ]
        for s in (s for s in summary if s["map"] == key):
            cells = [s["planner"], f"{s['solved_pct']:.0f}%", f"{s['plan_ms']:.1f} ms", f"{s['nodes']:.0f}"]
            if s["accuracy_pct"] is None:
                cells += ["-"] * 5
            else:
                cells += [f"{s['accuracy_pct']:.1f}%", f"{s['worst_accuracy_pct']:.1f}%", f"{s['turns']:.1f}",
                          f"{s['drive_s']:.1f} s", f"{s['follow_error_cm']:.2f} cm"]
            lines.append("| " + " | ".join(cells) + " |")
        lines.append("")
    return "\n".join(lines)


def viewer_data(maps, runs, summary, extra_routes):
    """What the web page needs: the main route of each map in full, plus the averages."""
    def compact(run):
        plan, result = run["plan"], run.get("drive")
        if run["planner"] in RANDOM_PLANNERS:
            explored = [round(v, 1) for edge in plan.explored for v in edge]
        else:
            explored = [y * WIDTH + x for x, y in plan.explored]
        frames = result.trace[::FRAME_STEPS] + result.trace[-1:] if result else []
        return {
            "planner": run["planner"], "tree": run["planner"] in RANDOM_PLANNERS, "explored": explored,
            "path": [round(v, 2) for p in plan.path or [] for v in p],
            "robot": [round(v, 2) for x, y, a in frames for v in (x / CELL_M, y / CELL_M, a)],
            "row": run["row"],
        }

    return {
        "width": WIDTH, "height": HEIGHT, "cell": CELL_M, "radius": RADIUS / CELL_M,
        "frame_s": DT * FRAME_STEPS, "routes": extra_routes + 1, "seeds": SEEDS, "planners": list(PLANNERS),
        "maps": [
            {"key": m.key, "name": m.name, "tests": m.tests, "start": m.start, "goal": m.goal,
             "walls": ["".join(".#"[w] for w in row) for row in m.walls],
             "runs": [compact(r) for r in runs if r["map"] == m.key and r["route"] == 0 and r["seed"] == 0]}
            for m in maps
        ],
        "summary": [{k: round(v, 2) if isinstance(v, float) else v for k, v in s.items()} for s in summary],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--routes", type=int, default=21, help="routes per map (default 21)")
    parser.add_argument("--workers", type=int, default=4, help="processes for the driving part (default 4)")
    parser.add_argument("--out", type=Path, default=ROOT, help="folder that gets results/ and viewer/data.js")
    args = parser.parse_args()
    if args.routes < 1:
        parser.error("--routes must be at least 1")

    maps, extra = all_maps(), args.routes - 1
    begin = time.perf_counter()
    print(f"Planning {args.routes} routes on each of {len(maps)} maps...", flush=True)
    runs = plan_all(maps, extra)
    print(f"Driving the robot ({time.perf_counter() - begin:.0f} s so far)...", flush=True)
    measure(maps, runs, extra, args.workers)
    rows = [r["row"] for r in runs]
    summary = summaries(maps, rows)

    results, viewer = args.out / "results", args.out / "viewer"
    results.mkdir(parents=True, exist_ok=True)
    viewer.mkdir(parents=True, exist_ok=True)
    write_csv(results / "runs.csv", rows)
    write_csv(results / "summary.csv", summary)
    (results / "summary.md").write_text(markdown(maps, summary), encoding="utf-8")
    data = json.dumps(viewer_data(maps, runs, summary, extra), separators=(",", ":"))
    (viewer / "data.js").write_text(f"window.SIM = {data};\n", encoding="utf-8")

    print(f"\n{'':18}{'solved':>8}{'plan ms':>9}{'nodes':>7}{'accuracy':>10}{'follow cm':>11}")
    for s in summary[-len(PLANNERS):]:
        print(f"{s['planner']:18}{s['solved_pct']:7.0f}%{s['plan_ms']:9.1f}{s['nodes']:7.0f}"
              f"{s['accuracy_pct']:9.1f}%{s['follow_error_cm']:11.2f}")
    drives = [r for r in rows if r["solved"]]
    print(f"\n{len(drives)} drives: {sum(r['arrived'] for r in drives)} arrived, "
          f"{sum(r['collided'] for r in drives)} collisions")
    print(f"Done in {time.perf_counter() - begin:.0f} s. Open viewer/index.html to watch it.")
