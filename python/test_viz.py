#!/usr/bin/env -S pixi run python
"""Self-check for viz.py and plan_io.py. Run: ./python/test_viz.py"""
import json
import os
import tempfile

import skia

from viz import HUD_H, View, draw_frame, scene_from_dump, scene_from_grid

DUMP = {
    "schema": "hybrid-sipp-plan/1",
    "instance": {
        "name": "t",
        "map": ["@@@@", "@..@", "@..@", "@@@@"],
        "start": {"x": 1.5, "y": 1.5, "theta": 0.0},
        "tasks": [[1, 2], [2, 1]],
        # cell (1,2) has vid 1*4+2 = 6, unsafe at ticks 0 and 1 only
        "node_constraints": [[6, 0], [6, 1]],
        # two states, so tick 2 onwards holds the final position
        "dynobst": [{"radius": 0.3, "states": [{"x": 2.5, "y": 1.5},
                                               {"x": 2.5, "y": 2.5}]}],
        "params": {"ticks_per_second": 10},
    },
    "result": {
        "success": False,
        "terminal_cause": "open_exhausted",
        "trajectory": [
            {"t": 0, "x": 1.5, "y": 1.5, "theta": 0.0, "k": 0, "action": "SERVE"},
            {"t": 1, "x": 1.5, "y": 1.5, "theta": 0.0, "k": 0, "action": "SERVE"},
            {"t": 2, "x": 2.5, "y": 1.5, "theta": 0.0, "k": 1, "action": "MOVE"},
        ],
    },
}


def draw_all(scene, axes="RU"):
    view = View(scene, 32.0, axes)
    surface = skia.Surface(view.width, view.height)
    font = skia.Font(skia.Typeface(None), 14)
    for t in range(scene.frames):
        with surface as canvas:
            draw_frame(canvas, scene, view, t, font, detail=True, draw_axes=True)
    return view


def test_hybrid():
    s = scene_from_dump(DUMP)
    assert s.constrained_cells(0) == {(1, 2)} and s.constrained_cells(2) == set()
    assert not s.serviced(0, 1) and s.serviced(0, 2) and not s.serviced(1, 2)
    assert s.stall is not None and s.stall.t == 2
    assert s.frames == 3 and s.at(5).t == 2
    assert s.obstacles_at(0) == [(2.5, 1.5, 0.3)]
    assert s.obstacles_at(9) == [(2.5, 2.5, 0.3)]
    assert draw_all(s).height == (4 * 32 + HUD_H) // 2 * 2

    # a plan starting mid-timeline is indexed by absolute tick
    late = json.loads(json.dumps(DUMP))
    for i, st in enumerate(late["result"]["trajectory"]):
        st["t"] = i + 40
    d = scene_from_dump(late)
    assert d.frames == 43 and d.at(0).t == 40 and d.at(99).t == 42

    # instance only: no robot
    e = scene_from_dump(DUMP, env=True)
    assert e.at(0) is None and e.stall is None
    draw_all(e)

    # RU puts map row 0 at the bottom, RD at the top
    assert View(s, 32.0, "RU").matrix.mapXY(0, 0) == (0, 128)
    assert View(s, 32.0, "RD").matrix.mapXY(0, 0) == (0, 0)
    for bad in ("RR", "R", "RX"):
        try:
            View(s, 32.0, bad)
        except SystemExit:
            continue
        raise AssertionError("axes %r should be refused" % bad)


def test_grid():
    tmp = tempfile.mkdtemp()
    mapfile, instfile, planfile = (os.path.join(tmp, f) for f in ("m.map", "i.json", "p.out"))
    with open(mapfile, "w") as f:
        f.write("type octile\nheight 3\nwidth 4\nmap\n....\n.@..\n....\n")
    # start (0,0) = vid 0; tasks (0,3) = 3 and (2,3) = 11; (0,2) unsafe at
    # timesteps 1..2, (2,0) unsafe forever from 5
    with open(instfile, "w") as f:
        json.dump({"data": [{"source": 0, "targetSet": [3, 11],
                             "node_constraints": {"2": [[1, 2]], "8": [[5, 1 << 30]]}}]}, f)
    # wait at (0,0) until 2, then move right; serve (0,3), go down, serve (2,3)
    with open(planfile, "w") as f:
        f.write("map,inst,cost\nm.map,i.json,9\n"
                "0 1 3 MOVE\n0 2 4 MOVE\n0 3 6 SERVE\n1 3 7 MOVE\n2 3 9 SERVE\n")

    s = scene_from_grid(mapfile, instfile, planfile)
    step = s.ticks_per_mark
    assert s.map == ["....", ".@..", "...."] and s.tasks == [(0, 3), (2, 3)]
    assert s.success and s.sequence == [0, 1]
    assert s.frames == 10 * step  # timesteps 0..9
    assert s.constrained_cells(1 * step) == {(0, 2)}
    assert s.constrained_cells(3 * step) == set()
    assert s.constrained_cells(9 * step) == {(2, 0)}
    # waits until timestep 2, at (0,1) at 3, served task 0 by 6
    assert (s.at(2 * step).x, s.at(2 * step).y) == (0.5, 0.5)
    assert (s.at(3 * step).x, s.at(3 * step).y) == (1.5, 0.5)
    assert not s.serviced(0, 5 * step) and s.serviced(0, 6 * step)
    draw_all(s, "RD")

    # instance only: drawn up to the last finite unsafe timestep
    e = scene_from_grid(mapfile, instfile)
    assert e.at(0) is None and e.frames == 6 * step
    draw_all(e, "RD")


if __name__ == "__main__":
    test_hybrid()
    test_grid()
    print("ok")
