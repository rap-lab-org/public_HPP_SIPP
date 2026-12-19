#!/usr/bin/env -S pixi run python
"""Author the baked hybrid-SIPP instances.

    ./python/gen.py demo_batch     # data/hybrid_set/: one instance per start cell
    ./python/gen.py demo           # data/hybrid/generated/demo.json
    ./python/gen.py                # every scenario
    ./python/gen.py --check        # regenerate elsewhere and compare

A scenario is a flat function that writes a self-contained instance JSON:
`dynobst` (per-tick obstacle trajectories) and the `node_constraints` baked
from them. The output is generated, not tracked.

Obstacle trajectories come from the planner itself, run as a subprocess leg by
leg: a leg is just a single-task instance (task at the leg's destination,
service_seconds 0, stay off), so the driver needs no travel-only mode. Legs are
stitched, the heading is dropped, and the head is padded with hold states so
every trajectory is dense from tick 0 even when it departs mid-timeline.
Obstacles are placed one at a time and each avoids the ones already placed, via
the converter — the same code that does the final robot bake, with the
inflation radius as its caller parameter. JSON in, JSON out; no bindings.
"""

import argparse
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DRIVER = ROOT / "build" / "hybrid_plan"
CONVERTER = ROOT / "build" / "hybrid_convert"
DATA = ROOT / "data" / "hybrid" / "generated"
# How long every obstacle stands at its final position, in ticks. It has to
# outlast the plans made against these instances — the longest here is 1164
# ticks — since a plan running past the last state is one the parked obstacles
# were invisible to.
HOLD_TICKS = 3000
# Spatial resolution handed to every driver run (`--sr`); None keeps the
# driver's default. Set once from the command line, like DATA.
SR = None


# --- subprocess seams ------------------------------------------------------


def _require_binaries():
    for exe in (DRIVER, CONVERTER):
        if not exe.exists():
            sys.exit("missing %s — build it first (pixi run build)" % exe)


def bake(inst, out_path, agent_radius=None):
    """Union the marks derived from `inst['dynobst']` into its node_constraints.

    `agent_radius` is the planning agent's: the robot's for the final bake,
    another obstacle's when generating that obstacle's trajectory.
    """
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "in.json"
        src.write_text(json.dumps(inst))
        cmd = [str(CONVERTER), str(src), str(out_path)]
        if agent_radius is not None:
            cmd.append(repr(float(agent_radius)))
        subprocess.run(
            cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
    return json.loads(Path(out_path).read_text())


def plan(inst, margin=None):
    """Run the driver on an instance and return its plan dump.

    `margin` is the static clearance this run keeps off the walls. It reaches
    the planner and nothing else: `node_constraints` are already baked and are
    read exactly as they are.
    """
    with tempfile.TemporaryDirectory() as tmp:
        src, dst = Path(tmp) / "in.json", Path(tmp) / "plan.json"
        src.write_text(json.dumps(inst))
        cmd = [str(DRIVER), str(src), str(dst)]
        if margin is not None:
            cmd += ["--margin", repr(float(margin))]
        if SR is not None:
            cmd += ["--sr", repr(float(SR))]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            sys.exit(
                "driver failed on %s:\n%s%s" % (inst.get("name"), r.stdout, r.stderr)
            )
        return json.loads(dst.read_text())


# --- obstacle authoring ----------------------------------------------------


def _off_the_walls(grid, cell, what):
    """A leg endpoint must not share an edge with a blocked cell or with the
    region outside the map.

    An obstacle is held at rest at its start and at each goal, and a goal is a
    task, so the planner refuses it unless its centre is further than
    `radius + margin + service_tolerance` from every wall. A cell that shares
    an edge with one is half a cell from it, which that sum passes as soon as
    the margin is raised at all. Checked as a flat adjacency rule rather than
    the arithmetic so the answer does not move when a param does.
    """
    r, c = cell
    for dr, dc in ((0, 0), (-1, 0), (1, 0), (0, -1), (0, 1)):
        rr, cc = r + dr, c + dc
        if (
            rr < 0
            or rr >= len(grid)
            or cc < 0
            or cc >= len(grid[rr])
            or grid[rr][cc] != "."
        ):
            sys.exit(
                "%s [%d, %d] is next to a wall or the map edge at [%d, %d]"
                % (what, r, c, rr, cc)
            )


def obstacle(base, placed, start, goals, radius, start_tick=0, margin=None):
    """Plan one obstacle's legs and return its `dynobst` entry.

    `placed` are the obstacles already authored; this one is planned around
    them, so the scenario's obstacles never collide with each other.

    `margin` is the static clearance the legs keep off the walls. Dynamic
    safety is not its business: that is the leg's node_constraints, baked below
    from `placed` and read as they are. Asking for one also asks the endpoints
    to be off the walls, since that is the pairing a raised margin refuses;
    without one a leg runs at the instance's own margin, which the one-cell
    corridor scenarios need to be able to stop inside.
    """
    if margin is not None:
        _off_the_walls(base["map"], [int(start["y"]), int(start["x"])], "obstacle start")
        for goal in goals:
            _off_the_walls(base["map"], goal, "obstacle goal")
    states = [{"x": start["x"], "y": start["y"]}] * start_tick
    pose, t = dict(start), start_tick
    for goal in goals:
        leg = dict(
            base,
            name="%s-leg@%d" % (base.get("name", "leg"), t),
            feasible="unknown",
            start=pose,
            tasks=[list(goal)],
            dynobst=placed,
            node_constraints=[],
            params=dict(
                base["params"],
                robot_radius=radius,
                service_seconds=0.0,
                stay=False,
                start_tick=t,
            ),
        )
        with tempfile.TemporaryDirectory() as tmp:
            leg = bake(leg, Path(tmp) / "leg.json", radius)
        traj = plan(leg, margin)["result"]
        if not traj["success"]:
            sys.exit("obstacle leg to %s failed: %s" % (goal, traj["terminal_cause"]))
        tr = traj["trajectory"]
        # the last state of a leg is the first state of the next one
        states += [{"x": s["x"], "y": s["y"]} for s in tr[:-1]]
        pose = {"x": tr[-1]["x"], "y": tr[-1]["y"], "theta": tr[-1]["theta"]}
        t = tr[-1]["t"]
    states.append({"x": pose["x"], "y": pose["y"]})
    assert len(states) == t + 1, "trajectory must be dense from tick 0"

    # A leg ends within service_tolerance of the goal cell's centre, not on it,
    # because durations round to whole ticks. That fraction of a cell decides
    # which cells the inflated disc covers — at the shipped defaults R = 0.7 and
    # a cell corner is 0.707 away, so an obstacle parked a few centimetres off
    # centre marks diagonal cells that the same obstacle parked on the centre
    # does not. One more tick of motion puts it on the centre, so a stopped
    # obstacle covers the same cells whatever leg brought it there.
    #
    # Then it stands there. The obstacle holds its final position forever, but a
    # mark is `[vid, tick]` and cannot say "forever", so the marks stop with the
    # trajectory: without these states a plan outliving the last leg runs
    # against an empty constraint grid and every parked obstacle is invisible to
    # it. Standing still is written out, one state per tick, like any other
    # stretch of the trajectory.
    if goals:
        cs = base["params"].get("cell_size", 1.0)
        cx, cy = (goals[-1][1] + 0.5) * cs, (goals[-1][0] + 0.5) * cs
        step = base["params"].get("v_max", 1.0) / base["params"].get("ticks_per_second", 10)
        assert math.hypot(cx - pose["x"], cy - pose["y"]) <= step + 1e-9, (
            "the step onto the cell centre must be one tick of travel or less"
        )
        states.append({"x": cx, "y": cy})
        while len(states) - 1 < HOLD_TICKS:
            states.append({"x": cx, "y": cy})
    return {"radius": radius, "states": states}


def write(inst, name):
    """Bake the robot's constraints and write <DATA>/<name>.json."""
    inst = dict(inst, name=name)
    DATA.mkdir(parents=True, exist_ok=True)
    out = DATA / (name + ".json")
    bake(inst, out)
    print(
        "wrote %s (%d obstacle(s), %d marks)"
        % (
            out,
            len(inst["dynobst"]),
            len(json.loads(out.read_text())["node_constraints"]),
        )
    )
    return out


def centre(cell):
    return {"x": cell[1] + 0.5, "y": cell[0] + 0.5}


# --- locations -------------------------------------------------------------
#
# A location is a character written into the map where it sits. `.` is floor
# and `@` is wall, as before. A digit is a task, and it is the task's own index
# — `0` is tasks[0] — so the picture reads in the same terms as a plan's
# sequence. Everything else a scenario names is a letter: robot starts,
# obstacle starts, the turns of a route.
#
# Nothing below a map repeats a coordinate, so moving a location is one
# keystroke in the picture and the picture is always what ran. `plain` scrubs
# the marks back to floor for the instance, which has no idea any of this
# happened.
#
# Ten digits is the ceiling on tasks a map can name; nothing here comes close.


def find_cell(grid, ch):
    """The [row, col] of the location `ch` names."""
    hits = [[r, c] for r, row in enumerate(grid) for c, x in enumerate(row) if x == ch]
    if len(hits) != 1:
        sys.exit("the map names '%s' %d time(s), expected once" % (ch, len(hits)))
    return hits[0]


def find_cells(grid, chars):
    """`find_cell` for a run of marks, in the order written."""
    return [find_cell(grid, ch) for ch in chars]


def plain(grid):
    """The map the instance carries: every location mark is an ordinary free cell."""
    return ["".join("." if x.isalnum() else x for x in row) for row in grid]


# --- scenarios -------------------------------------------------------------

def demo_batch():
    # 0 1 2 3 the anchors, s the robot start. Each obstacle gets a letter for
    # where it starts and one per turn of its route: e shuttles across 0 via f,
    # k shuttles across 2 via l, r laps the middle. Read the routes off the map.
    MAP = [
        "..o...@...o..",
        ".oao..@..odo.",
        "..o...@...o..",
        "..0...@...1..",
        ".............",
        ".............",
        ".............",
        ".............",
        "..2...@...3..",
        "..o...@......",
        ".obo..@...c..",
        "..o...@......",
    ]
    # "s" denotes all possible start locations
    starts = [[r, c] for r, row in enumerate(MAP) for c, x in enumerate(row) if x not in "@abdo"]
    base = {
        "name": "demo_batch",
        # a declaration is a claim about one start, and this writes one per
        # cell; the sweep is what finds out which of them hold
        "feasible": "unknown",
        "map": plain(MAP),
        "start": dict(centre(starts[0]), theta=-math.pi / 2),
        "tasks": find_cells(MAP, "0123"),
        "dynobst": [],
        "node_constraints": [],
        "params": {"n_theta": 24},
    }
    obs = []
    # the three routes keep two columns apart, which already clears the
    # inflation radius, so no obstacle ever has to stop and let another past
    obs.append(
        obstacle(
            base,
            obs,
            dict(centre(find_cell(MAP, "a")), theta=0.0),
            find_cells(MAP, "0231d"),
            radius=0.3,
            margin=0.3,
        )
    )
    obs.append(
        obstacle(
            base,
            obs,
            dict(centre(find_cell(MAP, "b")), theta=0.0),
            find_cells(MAP, "20a13c"),
            radius=0.3,
            margin=0.3,
        )
    )
    obs.append(
        obstacle(
            base,
            obs,
            dict(centre(find_cell(MAP, "d")), theta=0.0),
            find_cells(MAP, "1320a"),
            radius=0.3,
            margin=0.3,
        )
    )
    # Neither the obstacles nor the marks baked from them depend on where the
    # robot starts, so one bake serves the whole set and every instance carries
    # the same bytes. The start is the only thing that moves.
    out = ROOT / "data" / "hybrid_set"
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        baked = bake(dict(base, dynobst=obs), Path(tmp) / "baked.json")
    for i, (r, c) in enumerate(starts):
        name = "%d-%d-%d" % (i, r, c)
        inst = dict(baked, name=name, start=dict(centre([r, c]), theta=-math.pi / 2))
        (out / (name + ".json")).write_text(json.dumps(inst) + "\n")
    print(
        "wrote %d instances to %s (%d obstacle(s), %d marks each)"
        % (len(starts), out, len(obs), len(baked["node_constraints"]))
    )
    return out

def demo():
    # 0 1 2 3 the anchors, s the robot start. Each obstacle gets a letter for
    # where it starts and one per turn of its route: e shuttles across 0 via f,
    # k shuttles across 2 via l, r laps the middle. Read the routes off the map.
    MAP = [
        "......@......",
        "..a...@...d..",
        "......@......",
        "..0...@...1..",
        ".............",
        "..s..........",
        ".............",
        ".............",
        "..2...@...3..",
        "......@......",
        "..b...@...c..",
        "......@......",
    ]
    base = {
        "name": "demo",
        "feasible": "feasible",
        "map": plain(MAP),
        "start": dict(centre(find_cell(MAP, "s")), theta=-math.pi / 2),
        "tasks": find_cells(MAP, "0123"),
        "dynobst": [],
        "node_constraints": [],
        "params": {"n_theta": 24},
    }
    obs = []
    # the three routes keep two columns apart, which already clears the
    # inflation radius, so no obstacle ever has to stop and let another past
    obs.append(
        obstacle(
            base,
            obs,
            dict(centre(find_cell(MAP, "a")), theta=0.0),
            find_cells(MAP, "0231d"),
            radius=0.3,
            margin=0.3,
        )
    )

    obs.append(
        obstacle(
            base,
            obs,
            dict(centre(find_cell(MAP, "b")), theta=0.0),
            find_cells(MAP, "20a13c"),
            radius=0.3,
            margin=0.3,
        )
    )

    obs.append(
        obstacle(
            base,
            obs,
            dict(centre(find_cell(MAP, "d")), theta=0.0),
            find_cells(MAP, "1320a"),
            radius=0.3,
            margin=0.3,
        )
    )
    return write(dict(base, dynobst=obs), "demo")


def demo2():
    # 0 1 2 3 the anchors, s the robot start. Each obstacle gets a letter for
    # where it starts and one per turn of its route: e shuttles across 0 via f,
    # k shuttles across 2 via l, r laps the middle. Read the routes off the map.
    MAP = [
        ".........@..........",
        ".....g.h.@..........",
        ".........@..........",
        "..e0f...........1...",
        "....................",
        "...s................",
        ".....j.i..r...u.....",
        "....................",
        "@@@@............@@@@",
        "......qp............",
        "..........w...v.....",
        "....................",
        "..k2l...........3...",
        ".........@..........",
        "......mn.@..........",
        ".........@..........",
    ]
    base = {
        "name": "demo2",
        "feasible": "feasible",
        "map": plain(MAP),
        "start": dict(centre(find_cell(MAP, "s")), theta=-math.pi / 2),
        "tasks": find_cells(MAP, "0123"),
        "dynobst": [],
        "node_constraints": [],
        "params": {},
    }
    obs = []
    # the three routes keep two columns apart, which already clears the
    # inflation radius, so no obstacle ever has to stop and let another past
    obs.append(
        obstacle(
            base,
            obs,
            dict(centre(find_cell(MAP, "e")), theta=0.0),
            find_cells(MAP, "fe" * 5 + "ghij" * 3),
            radius=0.3,
            margin=0.3,
        )
    )
    obs.append(
        obstacle(
            base,
            obs,
            dict(centre(find_cell(MAP, "k")), theta=0.0),
            find_cells(MAP, "lk" + "mnpq" * 5),
            radius=0.3,
            margin=0.3,
        )
    )
    obs.append(
        obstacle(
            base,
            obs,
            dict(centre(find_cell(MAP, "r")), theta=0.0),
            find_cells(MAP, "uvwr" * 5),
            radius=0.3,
            margin=0.3,
        )
    )
    return write(dict(base, dynobst=obs), "demo2")


SCENARIOS = {
    "demo": demo,
    "demo2": demo2,
    "demo_batch": demo_batch,
}


# --- reproduction check ----------------------------------------------------


def semantically_equal(a, b, tol=1e-9):
    """Same trajectories and same constraint set. Byte equality is not the
    point: a later planner change may legitimately move an obstacle."""
    if len(a["dynobst"]) != len(b["dynobst"]):
        return False
    for x, y in zip(a["dynobst"], b["dynobst"]):
        if abs(x["radius"] - y["radius"]) > tol or len(x["states"]) != len(y["states"]):
            return False
        for p, q in zip(x["states"], y["states"]):
            if abs(p["x"] - q["x"]) > tol or abs(p["y"] - q["y"]) > tol:
                return False
    return {(v, t) for v, t in a["node_constraints"]} == {
        (v, t) for v, t in b["node_constraints"]
    }


def check(names):
    """Regenerate into a scratch copy of data/hybrid and compare."""
    global DATA
    committed = {n: json.loads((DATA / (n + ".json")).read_text()) for n in names}
    bad = []
    with tempfile.TemporaryDirectory() as tmp:
        DATA = Path(tmp)
        for n in names:
            SCENARIOS[n]()
            fresh = json.loads((DATA / (n + ".json")).read_text())
            same = semantically_equal(committed[n], fresh)
            print("  %-10s %s" % (n, "reproduced" if same else "DIFFERS"))
            if not same:
                bad.append(n)
    return bad


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument(
        "scenario",
        nargs="*",
        help="scenarios to author (default: all of %s)" % ", ".join(sorted(SCENARIOS)),
    )
    ap.add_argument(
        "--check",
        action="store_true",
        help="regenerate elsewhere and compare with the committed JSONs",
    )
    ap.add_argument(
        "--sr",
        type=float,
        default=None,
        help="spatial resolution passed to the driver when planning obstacle legs",
    )
    args = ap.parse_args(argv)
    global SR
    SR = args.sr
    unknown = [n for n in args.scenario if n not in SCENARIOS]
    if unknown:
        ap.error("unknown scenario(s): %s" % ", ".join(unknown))
    _require_binaries()
    names = args.scenario or sorted(SCENARIOS)
    if args.check:
        bad = check(names)
        sys.exit("not reproduced: %s" % ", ".join(bad) if bad else 0)
    for n in names:
        SCENARIOS[n]()


if __name__ == "__main__":
    main()
