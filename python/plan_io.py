"""Read grid instances and grid plans, and convert a grid plan into the hybrid
plan-dump schema (`hybrid-sipp-plan/1`), so one viewer draws both.

Grid side: a MovingAI map, an instance JSON (`source`, `targetSet`,
`node_constraints` as {vid: [[l, r], ...]} in timesteps), and the plan file
written by `api`, `run_cmp` or `unsafe` (lines `row col t ACTION`).
Vertex ids are `row * ncol + col` on both sides.
"""
import json
import math

# The grid planners spend one timestep per service.
SERVICE_STEPS = 1
PASSABLE = ".GS"  # MovingAI free-cell characters


def ticks_per_grid_step(p):
    """Ticks in one grid timestep: the time to cross one cell at v_max."""
    return p["cell_size"] / p["v_max"] * p["ticks_per_second"]


def start_cell(inst):
    cell = inst["params"]["cell_size"]
    return int(inst["start"]["y"] // cell), int(inst["start"]["x"] // cell)


def read_map(mapfile):
    """MovingAI map as rows of '.' (free) and '@' (blocked)."""
    lines = open(mapfile).read().splitlines()
    rows = lines[lines.index("map") + 1:]
    return ["".join("." if ch in PASSABLE else "@" for ch in row)
            for row in rows if row]


def read_grid_instance(mapfile, instfile):
    """A grid instance as (hybrid-schema instance, marks).

    The instance holds the map, tasks and start, with one grid timestep lasting
    one second. `marks` is {vid: [[l, r], ...]}, the occupied timesteps; they are
    kept as intervals because an interval may run to "forever" (1 << 30).
    """
    grid = read_map(mapfile)
    ncol = len(grid[0])
    entry = json.load(open(instfile))["data"][0]
    r, c = divmod(entry["source"], ncol)
    inst = {
        "name": instfile.rsplit("/", 1)[-1].removesuffix(".json"),
        "map": grid,
        "start": {"x": c + 0.5, "y": r + 0.5, "theta": 0.0},
        "tasks": [list(divmod(v, ncol)) for v in entry["targetSet"]],
        "dynobst": [],
        "node_constraints": [],
        "params": {"cell_size": 1.0, "v_max": 1.0, "ticks_per_second": 10},
    }
    return inst, entry["node_constraints"]


def read_grid_plan(planfile):
    """The plan as [(row, col, t, ACTION)]; the CSV header and result row,
    which contain commas, are skipped."""
    steps = []
    for line in open(planfile):
        f = line.split()
        if len(f) == 4 and "," not in line:
            steps.append((int(f[0]), int(f[1]), int(f[2]), f[3]))
    return steps


def served_sequence(inst, steps):
    """The served cells as task indices, in service order. Two tasks on one
    cell take the lowest unused index."""
    seq, used = [], set()
    for r, c, _, act in steps:
        if act != "SERVE":
            continue
        for j, task in enumerate(inst["tasks"]):
            if j not in used and list(task) == [r, c]:
                used.add(j)
                seq.append(j)
                break
    return seq


def grid_plan_to_dump(inst, steps):
    """A grid plan as a hybrid plan dump.

    Each grid timestep lasts `ticks_per_grid_step` ticks and a move is
    interpolated across them. Waits that the plan leaves implicit (a jump in
    `t`) are written out. The robot faces the way it last moved.
    """
    p = inst["params"]
    cell, step = p["cell_size"], round(ticks_per_grid_step(p))

    def centre(rc):
        return ((rc[1] + 0.5) * cell, (rc[0] + 0.5) * cell)

    # the plan as (action, from, to, t0, t1) in timesteps, waits explicit
    cur, cur_t, segs = start_cell(inst), 0, []
    for r, c, t, act in steps:
        arrive = t - SERVICE_STEPS if act == "SERVE" else t
        if (r, c) != cur:
            if arrive - 1 > cur_t:
                segs.append(("WAIT", cur, cur, cur_t, arrive - 1))
            segs.append(("MOVE", cur, (r, c), arrive - 1, arrive))
        elif arrive > cur_t:
            segs.append(("WAIT", cur, cur, cur_t, arrive))
        cur, cur_t = (r, c), arrive
        if act == "SERVE":
            segs.append(("SERVE", cur, cur, cur_t, t))
            cur_t = t

    traj, k, theta, arrivals = [], 0, inst["start"]["theta"], []
    for action, a, b, t0, t1 in segs:
        (ax, ay), (bx, by) = centre(a), centre(b)
        if action == "MOVE":
            theta = math.atan2(by - ay, bx - ax)
        if action == "SERVE":
            arrivals.append(t0 * step)
        span = (t1 - t0) * step
        for j in range(span):
            f = j / span
            traj.append({"t": t0 * step + j, "x": ax + (bx - ax) * f,
                         "y": ay + (by - ay) * f, "theta": theta, "k": k,
                         "action": action,
                         "v": p["v_max"] if action == "MOVE" else 0.0, "w": 0.0})
        if action == "SERVE":
            k += 1
    ex, ey = centre(cur)
    traj.append({"t": cur_t * step, "x": ex, "y": ey, "theta": theta, "k": k,
                 "action": "WAIT", "v": 0.0, "w": 0.0})

    seq = served_sequence(inst, steps)
    done = len(seq) == len(inst["tasks"])
    return {
        "schema": "hybrid-sipp-plan/1",
        "instance": inst,
        "result": {
            "success": done,
            "max_k": k,
            "terminal_cause": "goal_reached" if done else "no_plan",
            "end_tick": traj[-1]["t"],
            "sequence": seq,
            "task_arrival": arrivals,
            "trajectory": traj,
            "generated": 0,
            "expanded": 0,
            "pruned": 0,
        },
    }
