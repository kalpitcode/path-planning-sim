import csv
import json
import subprocess
import sys
from pathlib import Path

import pytest

from pathsim.benchmark import summarise

ROOT = Path(__file__).resolve().parent.parent


def row(**changes):
    base = dict(solved=1, plan_ms=1.0, nodes=10, accuracy_pct=100.0, turns=1, drive_s=20.0, follow_error_cm=1.0,
                max_error_cm=3.0, clearance_cm=20.0, arrived=1, collided=0)
    return base | changes


def test_failed_runs_count_for_time_but_not_for_accuracy():
    failed = {"solved": 0, "plan_ms": 9.0, "nodes": 30}
    s = summarise([row(), row(accuracy_pct=80.0, collided=1), failed, failed])
    assert s["solved_pct"] == 50
    assert s["plan_ms"] == 5 and s["nodes"] == 20
    assert s["accuracy_pct"] == 90 and s["worst_accuracy_pct"] == 80
    assert s["collisions"] == 1


def test_all_runs_failed():
    s = summarise([{"solved": 0, "plan_ms": 9.0, "nodes": 30}])
    assert s["solved_pct"] == 0 and s["accuracy_pct"] is None


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    folder = tmp_path_factory.mktemp("run")
    subprocess.run([sys.executable, "-m", "pathsim", "--routes", "2", "--workers", "2", "--out", folder],
                   cwd=ROOT, check=True, capture_output=True, timeout=120)
    return folder


def test_full_run_writes_consistent_results(output):
    with open(output / "results" / "runs.csv", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 7 * 2 * (5 + 3)
    for r in rows:
        if r["solved"] == "1":
            assert float(r["accuracy_pct"]) <= 100.01
            assert r["arrived"] == "1" and r["collided"] == "0"


def test_viewer_data_matches_the_runs(output):
    text = (output / "viewer" / "data.js").read_text(encoding="utf-8")
    data = json.loads(text.removeprefix("window.SIM = ").rstrip().removesuffix(";"))
    assert len(data["maps"]) == 7
    for m in data["maps"]:
        assert [r["planner"] for r in m["runs"]] == data["planners"]
        for r in m["runs"]:
            assert len(r["explored"]) == r["row"]["nodes"] * (4 if r["tree"] else 1)
            assert bool(r["path"]) == bool(r["robot"]) == bool(r["row"]["solved"])
