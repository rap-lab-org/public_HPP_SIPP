#!/usr/bin/env -S pixi run python
"""Run the four planners over data/hybrid_set/ and write one CSV row each.

    ./python/run_hybrid_expr.py                  # the whole set
    ./python/run_hybrid_expr.py 0-4-0 15-5-2     # named instances

Four planners, two pairs. `hybrid_plan --joint` (HybridHPPSIPP) and
`hybrid_plan` (HybridMLA*) read the instance JSON directly. `api` (HPPSIPP) and
`run_cmp` (MLA*) are the grid planners: they read a MovingAI map plus a scen
JSON, so `to_scen` writes those out first. Within each pair the visiting order
comes from the same place — ALGO and HybridHPPSIPP each discover their own,
while run_cmp's `gen_tsp_seq` is the very function hybrid_plan's `lkh_sequence`
calls — so the pairs differ in the motion model and nothing else.

The two sides run on different clocks: the hybrid planners in ticks, the grid
planners at one cell per timestep. Every number below is reported in seconds
and in cells, so the columns compare directly. `runtime` is wall clock around
the subprocess, which is the only basis all four share — hybrid_plan reports no
timing of its own. `arrival` is the moment the last service completes, which is
what `plan_arrival` reads on the hybrid side; a run that did not service every
task reports -1.

`--margin` reaches the two hybrid planners and nothing else: it moves static
clearance, the continuous test against the map, and a grid planner has no such
term — its robot is a point in a cell. The marks are read exactly as baked
either way. A run that names one writes `results-<margin>.csv` and
`plans-<margin>/` so it never overwrites another margin's numbers.

`--sr` is the same shape of knob one step further in: the prune-cell size,
which moves only what counts as a duplicate state. A grid planner has
no counterpart for it either. It tags the output the same way, as `-sr<S>`.
"""

import argparse
import csv
import json
import math
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from tqdm import tqdm

from plan_io import (grid_plan_to_dump, read_grid_plan, served_sequence,
                     start_cell, ticks_per_grid_step)

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"
DATA = ROOT / "data" / "hybrid_set"
OUT = ROOT / "hybrid_output"

# (column name, filename slug, binary, flags). The binary picks the runner:
# hybrid_plan takes the instance as it stands, the other two take a converted
# scen. The slug exists because `*` has no business in a filename.
ALGS = (
    ("HPPSIPP", "hppsipp", "api", []),
    ("MLA*", "mla", "run_cmp", ["-s", "tsp"]),
    ("HybridHPPSIPP", "hybrid_hppsipp", "hybrid_plan", ["--joint"]),
    ("HybridMLA*", "hybrid_mla", "hybrid_plan", []),
)

FIELDS = ("alg", "instance", "success", "runtime", "arrival", "pathlen", "seq")
# `seq` is the visiting order in authored task indices, dash-joined so it sits
# in one CSV cell. Both pairs discover or fix their own order, so this is the
# column that says whether two planners solved the same tour or a different one.
FAILED = (False, -1.0, -1.0, "")  # success, arrival, pathlen, seq


def to_scen(inst, prefix):
    """Write the MovingAI map and scen JSON that `api` and `run_cmp` read.

    Vertex ids already agree — both sides number a cell `row * ncol + col` — so
    the only real conversion is time: per-tick marks fold into grid timesteps,
    and a timestep is blocked if any tick inside it is. That rounds up, never
    down, so the grid planner is never handed a gap the instance does not have.
    """
    p, grid = inst["params"], inst["map"]
    ncol = len(grid[0])
    step = round(ticks_per_grid_step(p))
    mapfile, scenfile = Path(str(prefix) + ".map"), Path(str(prefix) + ".scen.json")

    mapfile.write_text(
        "type octile\nheight %d\nwidth %d\nmap\n%s\n"
        % (len(grid), ncol, "\n".join(grid))
    )

    by_v = {}
    for v, t in sorted({(v, t // step) for v, t in inst["node_constraints"]}):
        by_v.setdefault(str(v), []).append(t)
    # consecutive timesteps back into the inclusive [tl, tr] ranges the scen
    # format states and the loader re-expands
    ncs = {}
    for v, ts in by_v.items():
        runs, lo, hi = [], ts[0], ts[0]
        for t in ts[1:]:
            if t == hi + 1:
                hi = t
            else:
                runs.append([lo, hi])
                lo = hi = t
        ncs[v] = runs + [[lo, hi]]

    r, c = start_cell(inst)
    scenfile.write_text(
        json.dumps(
            {
                "data": [
                    {
                        "source": r * ncol + c,
                        "targetSet": [tr * ncol + tc for tr, tc in inst["tasks"]],
                        "node_constraints": ncs,
                    }
                ]
            }
        )
    )
    return mapfile, scenfile


def timed(cmd, timeout):
    """Wall clock around one planner run. A planner that overruns is a failure
    of that run, not of the sweep, so the timeout comes back as a return code."""
    t0 = time.perf_counter()
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        code = r.returncode
    except subprocess.TimeoutExpired:
        code = -1
    return time.perf_counter() - t0, code


def run_hybrid(flags, inst_path, inst, tmp, timeout, keep=None, margin=None, sr=None):
    out = tmp / "plan.json"
    if margin is not None:
        flags = flags + ["--margin", repr(float(margin))]
    if sr is not None:
        flags = flags + ["--sr", repr(float(sr))]
    rt, code = timed(
        [str(BUILD / "hybrid_plan")] + flags + [str(inst_path), str(out)], timeout
    )
    # exit 2 is "could not run at all"; 1 is violations, which still leaves a
    # dump worth reading
    if code not in (0, 1) or not out.exists():
        return (rt,) + FAILED
    res = json.loads(out.read_text())["result"]
    if not res["success"] or not res["task_arrival"]:
        return (rt,) + FAILED
    if keep:
        keep.write_bytes(out.read_bytes())

    p = inst["params"]
    service = max(1, round(p["service_seconds"] * p["ticks_per_second"]))
    arrival = (res["task_arrival"][-1] + service) / p["ticks_per_second"]
    traj = res["trajectory"]
    pathlen = sum(
        math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(traj, traj[1:])
    )
    return rt, True, arrival, pathlen, "-".join(str(i) for i in res["sequence"])


def run_grid(exe, flags, inst, mapfile, scenfile, tmp, timeout, keep=None):
    out = tmp / "grid.txt"
    if out.exists():
        out.unlink()  # run_cmp writes nothing when it fails, so a stale file lies
    rt, code = timed(
        [str(BUILD / exe), "-m", str(mapfile), "-i", str(scenfile), "-o", str(out)]
        + flags,
        timeout,
    )
    if code != 0 or not out.exists():
        return (rt,) + FAILED

    steps = read_grid_plan(out)
    serves = [s for s in steps if s[3] == "SERVE"]
    if len(serves) != len(inst["tasks"]):
        return (rt,) + FAILED
    if keep:
        keep.write_text(json.dumps(grid_plan_to_dump(inst, steps), indent=1) + "\n")

    p = inst["params"]
    # a timestep is one cell at v_max, which is what makes these seconds
    seconds_per_step = p["cell_size"] / p["v_max"]
    arrival = serves[-1][2] * seconds_per_step
    # The plan file starts after the first move, and a SERVE row may carry a
    # move of its own, so length is read off the cells rather than the actions.
    cells = [start_cell(inst)] + [(r, c) for r, c, _, _ in steps]
    pathlen = sum(
        abs(b[0] - a[0]) + abs(b[1] - a[1]) for a, b in zip(cells, cells[1:])
    ) * p["cell_size"]
    seq = served_sequence(inst, steps)
    return rt, True, arrival, pathlen, "-".join(str(i) for i in seq)


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("instance", nargs="*", help="instance stems (default: all of %s)" % DATA)
    ap.add_argument(
        "-o", "--out", help="CSV to write (default %s/results[-<margin>].csv)" % OUT
    )
    ap.add_argument(
        "--plans",
        nargs="?",
        const="",
        help="also keep each successful plan as <instance>-<alg>.json in this "
        "directory (default %s/plans[-<margin>]). All four are written in the "
        "plan-dump schema, so `viz.py hybrid` renders them the same way." % OUT,
    )
    ap.add_argument(
        "--margin",
        type=float,
        help="plan the hybrid methods at this static clearance instead of the "
        "instance's. It cannot reach api or run_cmp, whose robot is a point in "
        "a cell, and it never touches the baked marks. Naming one tags the "
        "output: results-<margin>.csv and plans-<margin>/.",
    )
    ap.add_argument(
        "--sr",
        type=float,
        help="plan the hybrid methods at this prune-cell size (world units, "
        "e.g. 0.25) instead of the instance's. Like --margin it "
        "cannot reach the grid baselines and touches no baked mark; unlike it, "
        "it moves only what counts as a duplicate state. Naming one tags the "
        "output: results-sr<S>.csv and plans-sr<S>/.",
    )
    ap.add_argument(
        "--timeout",
        type=float,
        default=120.0,
        help="seconds one planner run may take before it counts as a failure",
    )
    args = ap.parse_args(argv)

    for name in {exe for _, _, exe, _ in ALGS}:
        if not (BUILD / name).exists():
            sys.exit("missing %s — build it first (pixi run build)" % (BUILD / name))
    paths = (
        [DATA / (n + ".json") for n in args.instance]
        if args.instance
        else sorted(DATA.glob("*.json"), key=lambda p: int(p.stem.split("-")[0]))
    )
    missing = [p for p in paths if not p.exists()]
    if missing:
        sys.exit("no such instance: %s" % ", ".join(p.stem for p in missing))

    # a planner knob tags every output it could change, so two settings of one
    # never collide
    tag = "" if args.margin is None else "-%g" % args.margin
    if args.sr is not None:
        tag += "-sr%g" % args.sr
    out = Path(args.out or OUT / ("results%s.csv" % tag))
    out.parent.mkdir(parents=True, exist_ok=True)
    plans = None if args.plans is None else Path(args.plans or OUT / ("plans%s" % tag))
    if plans:
        plans.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="") as f, tempfile.TemporaryDirectory() as tmpdir:
        w = csv.writer(f)
        w.writerow(FIELDS)
        tmp = Path(tmpdir)
        solved = {name: 0 for name, _, _, _ in ALGS}
        for path in tqdm(paths, unit="inst"):
            inst = json.loads(path.read_text())
            mapfile, scenfile = to_scen(inst, tmp / path.stem)
            for name, slug, exe, flags in ALGS:
                keep = plans / ("%s-%s.json" % (path.stem, slug)) if plans else None
                if exe == "hybrid_plan":
                    rt, ok, arrival, pathlen, seq = run_hybrid(
                        flags, path, inst, tmp, args.timeout, keep, args.margin, args.sr
                    )
                else:
                    rt, ok, arrival, pathlen, seq = run_grid(
                        exe, flags, inst, mapfile, scenfile, tmp, args.timeout, keep
                    )
                solved[name] += ok
                w.writerow(
                    [name, path.stem, ok, "%.6f" % rt, "%.3f" % arrival,
                     "%.3f" % pathlen, seq]
                )
            f.flush()

    print("wrote %s (%d instances)" % (out, len(paths)))
    for name, _, _, _ in ALGS:
        print("  %-14s solved %d/%d" % (name, solved[name], len(paths)))


if __name__ == "__main__":
    main()
