#!/usr/bin/env -S pixi run python
"""Render a plan as an mp4 (Skia draws the frames, ffmpeg encodes them).

Hybrid plan (JSON written by build/hybrid_plan), or a hybrid instance alone:
    ./python/viz.py hybrid plan.json -o plan.mp4

Grid plan (output file of build/api, build/run_cmp or build/unsafe):
    ./python/viz.py grid -m MAP -i INSTANCE -p PLAN -o plan.mp4
Without -p it renders the instance alone.

Drawn: static obstacles (dark), tasks (orange, green once served), the robot
(blue) and its path, moving obstacles (red circles, hybrid only; the grid
instance has no trajectories) and the cells that are unsafe at the current
time (light red, off with --no-cstrs). A failed plan ends with a red cross
where it stopped.

--axes says which way the map's x and y run on screen, as two of U/D/L/R:
+x first, then +y. RD puts map row 0 at the top (default for grid), RU at the
bottom (default for hybrid).
"""
import argparse
import json
import math
import subprocess

import skia
from tqdm import tqdm

import plan_io

# --- palette (ARGB) --------------------------------------------------------
BG = skia.ColorSetARGB(255, 250, 250, 248)
BLOCKED = skia.ColorSetARGB(255, 60, 64, 72)
GRID = skia.ColorSetARGB(255, 222, 224, 228)
CONSTRAINT = skia.ColorSetARGB(90, 214, 60, 60)
TASK_TODO = skia.ColorSetARGB(255, 226, 145, 30)
TASK_DONE = skia.ColorSetARGB(255, 70, 160, 90)
ROBOT = skia.ColorSetARGB(255, 40, 100, 200)
OBSTACLE = skia.ColorSetARGB(255, 176, 84, 96)
TRAIL = skia.ColorSetARGB(120, 40, 100, 200)
OBST_TRAIL = skia.ColorSetARGB(250, 176, 84, 96)
STALL = skia.ColorSetARGB(255, 200, 30, 30)
INK = skia.ColorSetARGB(255, 30, 32, 36)
HUD_BG = skia.ColorSetARGB(255, 236, 238, 242)

# Sizes in px below were tuned at this px_per_unit; View.k rescales them.
REF_PX_PER_UNIT = 32.0
HUD_H = 34
HUD_FONT_PX = 14

# --draw-axes arrows
AXIS_INSET = 0.35     # map units
AXIS_LEN = 1.0        # map units
AXIS_HEAD = 0.3       # map units
AXIS_WIDTH = 2.0      # px
AXIS_LABEL_PX = 16
AXIS_LABEL_GAP = 4    # px
AXIS_X_COLOR = skia.ColorSetARGB(250, 40, 40, 220)
AXIS_Y_COLOR = skia.ColorSetARGB(250, 220, 40, 40)

# Screen direction of each axis name; screen y grows downward.
AXIS = {"R": (1.0, 0.0), "L": (-1.0, 0.0), "U": (0.0, -1.0), "D": (0.0, 1.0)}

# gen_lorr.py writes "occupied forever" as an interval ending here
FOREVER = 1 << 30


# --- scene: what to draw, in map units and ticks ---------------------------


class TickState:
    __slots__ = ("t", "x", "y", "theta", "k", "action")

    def __init__(self, d):
        self.t = int(d["t"])
        self.x = float(d["x"])
        self.y = float(d["y"])
        self.theta = float(d["theta"])
        self.k = int(d["k"])
        self.action = d["action"]


class Scene:
    """One instance and (optionally) one plan.

    `marks` holds the unsafe cells, {mark index: {(row, col)}}, where one mark
    index lasts `ticks_per_mark` ticks (1 for hybrid, one grid timestep for
    grid). `frames` is the number of ticks to render; the constructors set it.
    """

    def __init__(self, inst, result, marks, ticks_per_mark):
        p = inst.get("params") or {}
        self.name = inst.get("name", "")
        self.map = inst["map"]
        self.nrow, self.ncol = len(self.map), len(self.map[0])
        self.tasks = [tuple(t) for t in inst.get("tasks", [])]
        self.cell_size = float(p.get("cell_size", 1.0))
        self.ticks_per_second = int(p.get("ticks_per_second", 10))
        self.robot_radius = float(p.get("robot_radius", 0.3))
        self.obstacles = [(float(o.get("radius", 0.3)), o.get("states", []))
                          for o in inst.get("dynobst", [])]
        self.marks = marks
        self.ticks_per_mark = ticks_per_mark

        self.success = bool(result.get("success", False))
        # the order this plan served the tasks in
        self.sequence = [int(i) for i in result.get("sequence", [])]
        self.terminal_cause = result.get("terminal_cause", "")
        self.traj = [TickState(d) for d in result.get("trajectory", [])]
        # a plan may start mid-timeline, so its first tick is kept
        self.t0 = self.traj[0].t if self.traj else 0
        # a failed plan stops at its last state
        self.stall = None if self.success or not self.traj else self.traj[-1]
        self.frames = 0

    def at(self, t):
        """Robot state at tick t (held before the start and after the end),
        or None without a plan."""
        if not self.traj:
            return None
        return self.traj[min(max(t - self.t0, 0), len(self.traj) - 1)]

    def obstacles_at(self, t):
        """(x, y, radius) per moving obstacle; the last state is held."""
        return [(float(s[min(t, len(s) - 1)]["x"]),
                 float(s[min(t, len(s) - 1)]["y"]), radius)
                for radius, s in self.obstacles if s]

    def constrained_cells(self, t):
        return self.marks.get(t // self.ticks_per_mark, set())

    def serviced(self, j, t):
        """Task j is served once the robot's service count `k` passes j's
        place in the plan's sequence."""
        st = self.at(t)
        if st is None:
            return False
        place = self.sequence.index(j) if j in self.sequence else j
        return st.k > place


def _last_change(scene, horizon):
    """Last tick at which an obstacle or a mark still changes. Obstacle
    trajectories end with a long stand still, which need not be rendered."""
    last, prev = 0, None
    for t in range(horizon + 1):
        now = (tuple(scene.obstacles_at(t)), frozenset(scene.constrained_cells(t)))
        if prev is not None and now != prev:
            last = t
        prev = now
    return last


def scene_from_dump(dump, env=False):
    """Scene from a hybrid plan dump or a bare hybrid instance.
    env=True drops the plan."""
    inst = dump.get("instance", dump)
    result = {} if env else dump.get("result") or {}
    ncol = len(inst["map"][0])
    marks = {}
    for vid, t in inst.get("node_constraints", []):
        marks.setdefault(int(t), set()).add(divmod(int(vid), ncol))
    scene = Scene(inst, result, marks, ticks_per_mark=1)
    horizon = max([0] + [len(s) - 1 for _, s in scene.obstacles] + list(marks))
    scene.frames = max(scene.t0 + len(scene.traj), _last_change(scene, horizon) + 1)
    return scene


def scene_from_grid(mapfile, instfile, planfile=None, env=False):
    """Scene from a grid instance and, optionally, a grid plan file."""
    inst, intervals = plan_io.read_grid_instance(mapfile, instfile)
    step = round(plan_io.ticks_per_grid_step(inst["params"]))
    if planfile and not env:
        dump = plan_io.grid_plan_to_dump(inst, plan_io.read_grid_plan(planfile))
        last = dump["result"]["end_tick"] // step  # last timestep to draw
    else:
        dump = {"instance": inst}
        # until the marks stop changing: the last finite end, or the start
        # of an interval that never ends
        last = max([0] + [hi if hi < FOREVER else lo
                          for ivs in intervals.values() for lo, hi in ivs])
    marks = {}
    for vid, ivs in intervals.items():
        cell = divmod(int(vid), len(inst["map"][0]))
        for lo, hi in ivs:
            for t in range(lo, min(hi, last) + 1):
                marks.setdefault(t, set()).add(cell)
    scene = Scene(inst, dump.get("result") or {}, marks, ticks_per_mark=step)
    scene.frames = (last + 1) * step
    return scene


# --- view: map units to pixels ---------------------------------------------


class View:
    """Canvas size and the map-to-pixel transform."""

    def __init__(self, scene, px_per_unit=64.0, axes="RU", hud=True):
        self.s = px_per_unit
        self.k = px_per_unit / REF_PX_PER_UNIT
        self.hud_h = int(HUD_H * self.k) if hud else 0
        axes = axes.upper()
        if len(axes) != 2 or axes[0] not in AXIS or axes[1] not in AXIS:
            raise SystemExit("axes: two of U/D/L/R, +x then +y, e.g. RU")
        (ux, uy), (vx, vy) = AXIS[axes[0]], AXIS[axes[1]]
        if ux * vx + uy * vy != 0.0:
            raise SystemExit("axes '%s': x and y must be perpendicular" % axes)
        # rotate/mirror the map [0, w] x [0, h], then shift it onto the canvas
        w = scene.ncol * scene.cell_size * px_per_unit
        h = scene.nrow * scene.cell_size * px_per_unit
        xs = [x * ux + y * vx for x in (0.0, w) for y in (0.0, h)]
        ys = [x * uy + y * vy for x in (0.0, w) for y in (0.0, h)]
        self.matrix = skia.Matrix.MakeAll(ux, vx, -min(xs), uy, vy, -min(ys), 0, 0, 1)
        # h.264 needs even dimensions
        self.width = int(max(xs) - min(xs)) // 2 * 2
        self.height = (int(max(ys) - min(ys)) + self.hud_h) // 2 * 2


# --- drawing ---------------------------------------------------------------


def _fill(color):
    return skia.Paint(AntiAlias=True, Color=color, Style=skia.Paint.kFill_Style)


def _stroke(color, width):
    return skia.Paint(AntiAlias=True, Color=color, StrokeWidth=width,
                      Style=skia.Paint.kStroke_Style)


def _polyline(canvas, pts, s, k, color, dashed=False):
    if len(pts) < 2:
        return
    path = skia.Path()
    path.moveTo(pts[0][0] * s, pts[0][1] * s)
    for x, y in pts[1:]:
        path.lineTo(x * s, y * s)
    paint = _stroke(color, 2.0 * k)
    if dashed:
        paint.setPathEffect(skia.DashPathEffect.Make([6.0 * k, 6.0 * k], 0.0))
    canvas.drawPath(path, paint)


def _arrow(canvas, ox, oy, dx, dy, s, k, color):
    """Arrow from map point (ox, oy) along (dx, dy); returns its tip in px."""
    L, H = AXIS_LEN * s, AXIS_HEAD * s
    tx, ty = ox * s + dx * L, oy * s + dy * L
    paint = _stroke(color, AXIS_WIDTH * k)
    paint.setStrokeCap(skia.Paint.kRound_Cap)
    canvas.drawLine(ox * s, oy * s, tx, ty, paint)
    for sign in (1, -1):
        a = math.atan2(dy, dx) + math.pi + sign * math.pi / 6
        canvas.drawLine(tx, ty, tx + H * math.cos(a), ty + H * math.sin(a), paint)
    return tx, ty


def _disc(canvas, cx, cy, r, k, color):
    canvas.drawCircle(cx, cy, r, _fill(color))
    canvas.drawCircle(cx, cy, r, _stroke(INK, 1.5 * k))


def _cell_rect(scene, s, r, c):
    size = scene.cell_size * s
    return skia.Rect.MakeXYWH(c * size, r * size, size, size)


def draw_frame(canvas, scene, view, t, font, show_constraints=True,
               detail=False, agent_only=False, draw_axes=False, hud=True):
    s, k = view.s, view.k
    canvas.clear(BG)

    # map coordinates from here to canvas.restore()
    canvas.save()
    canvas.concat(view.matrix)

    for r, row in enumerate(scene.map):
        for c, ch in enumerate(row):
            rect = _cell_rect(scene, s, r, c)
            canvas.drawRect(rect, _fill(BG if ch == "." else BLOCKED))
            canvas.drawRect(rect, _stroke(GRID, 1.0 * k))

    if show_constraints:
        for r, c in scene.constrained_cells(t):
            canvas.drawRect(_cell_rect(scene, s, r, c), _fill(CONSTRAINT))

    for j, (r, c) in enumerate(scene.tasks):
        cx, cy = (c + 0.5) * scene.cell_size * s, (r + 0.5) * scene.cell_size * s
        _disc(canvas, cx, cy, 0.3 * scene.cell_size * s, k,
              TASK_DONE if scene.serviced(j, t) else TASK_TODO)

    # --detail: driven part solid, part still ahead dashed
    if detail and not agent_only:
        for _, states in scene.obstacles:
            i = min(t, len(states) - 1)
            pts = [(float(q["x"]), float(q["y"])) for q in states]
            _polyline(canvas, pts[:i + 1], s, k, OBST_TRAIL)
            _polyline(canvas, pts[i:], s, k, OBST_TRAIL, dashed=True)

    for ox, oy, orad in scene.obstacles_at(t):
        _disc(canvas, ox * s, oy * s, orad * s, k, OBSTACLE)

    if scene.traj:
        i = min(max(t - scene.t0, 0), len(scene.traj) - 1)
        pts = [(q.x, q.y) for q in scene.traj]
        _polyline(canvas, pts[:i + 1], s, k, TRAIL)
        if detail:
            _polyline(canvas, pts[i:], s, k, TRAIL, dashed=True)

    st = scene.at(t)
    if st is not None:
        x, y, rr = st.x * s, st.y * s, scene.robot_radius * s
        if st.action == "SERVE":
            canvas.drawCircle(x, y, rr * 1.8, _stroke(TASK_DONE, 3.0 * k))
        _disc(canvas, x, y, rr, k, ROBOT)
        canvas.drawLine(x, y, x + rr * math.cos(st.theta), y + rr * math.sin(st.theta),
                        _stroke(INK, 2.0 * k))

    stalled = scene.stall is not None and t >= scene.stall.t
    if stalled:
        x, y = scene.stall.x * s, scene.stall.y * s
        d = scene.robot_radius * s * 1.8
        paint = _stroke(STALL, 2.5 * k)
        canvas.drawCircle(x, y, d, paint)
        canvas.drawLine(x - d, y - d, x + d, y + d, paint)
        canvas.drawLine(x - d, y + d, x + d, y - d, paint)

    tips = []
    if draw_axes:
        o = AXIS_INSET
        tips = [(_arrow(canvas, o, o, 1.0, 0.0, s, k, AXIS_X_COLOR), "x", AXIS_X_COLOR),
                (_arrow(canvas, o, o, 0.0, 1.0, s, k, AXIS_Y_COLOR), "y", AXIS_Y_COLOR)]

    canvas.restore()

    # text is drawn in screen coordinates so a mirrored axis does not flip it
    label_font = skia.Font(skia.Typeface(None), AXIS_LABEL_PX * k)
    label_font.setEmbolden(True)
    origin = view.matrix.mapXY(AXIS_INSET * s, AXIS_INSET * s)
    for (tx, ty), name, color in tips:
        p = view.matrix.mapXY(tx, ty)
        dx, dy = p.x() - origin.x(), p.y() - origin.y()
        n = math.hypot(dx, dy) or 1.0
        gap = AXIS_LABEL_GAP * k + AXIS_LABEL_PX * k / 2
        canvas.drawSimpleText(name, p.x() + dx / n * gap - label_font.measureText(name) / 2,
                              p.y() + dy / n * gap + AXIS_LABEL_PX * k * 0.35,
                              label_font, _fill(color))

    for j, (r, c) in enumerate(scene.tasks):
        p = view.matrix.mapXY((c + 0.5) * scene.cell_size * s,
                              (r + 0.5) * scene.cell_size * s)
        canvas.drawSimpleText(str(j), p.x() - font.measureText(str(j)) / 2,
                              p.y() + 5 * k, font, _fill(INK))

    if hud:
        _draw_hud(canvas, scene, view, t, st, stalled, font)


def _draw_hud(canvas, scene, view, t, st, stalled, font):
    k, h = view.k, view.height
    canvas.drawRect(skia.Rect.MakeXYWH(0, h - view.hud_h, view.width, view.hud_h),
                    _fill(HUD_BG))
    if st is None:
        text = "t=%.2fs  instance only  |  %s" % (t / scene.ticks_per_second, scene.name)
    else:
        text = "t=%.2fs  served %d/%d  %s  |  %s" % (
            t / scene.ticks_per_second, st.k, len(scene.tasks), st.action, scene.name)
    if stalled:
        text += "  |  FAILED: " + scene.terminal_cause
    # squeeze a line too long for the frame
    tw = font.measureText(text)
    canvas.save()
    if tw > view.width - 16 * k:
        canvas.scale((view.width - 16 * k) / tw, 1.0)
    canvas.drawSimpleText(text, 8 * k, h - 11 * k, font, _fill(INK))
    canvas.restore()


def render(scene, view, out_path, fps, hold_frames=0, quiet=False, **draw_kw):
    """Pipe one raw RGBA frame per tick into ffmpeg; the last is held."""
    surface = skia.Surface(view.width, view.height)
    font = skia.Font(skia.Typeface(None), HUD_FONT_PX * view.k)
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo",
           "-pix_fmt", "rgba", "-s", "%dx%d" % (view.width, view.height),
           "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
           out_path]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    try:
        for t in tqdm(range(scene.frames), unit="frame", disable=quiet, desc=scene.name):
            with surface as canvas:
                draw_frame(canvas, scene, view, t, font, **draw_kw)
            raw = surface.makeImageSnapshot().convert(
                colorType=skia.kRGBA_8888_ColorType,
                alphaType=skia.kUnpremul_AlphaType).tobytes()
            proc.stdin.write(raw * (1 + hold_frames if t == scene.frames - 1 else 1))
    finally:
        proc.stdin.close()
    if proc.wait() != 0:
        raise SystemExit("ffmpeg failed")


# --- command line ----------------------------------------------------------


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="kind", required=True)
    hy = sub.add_parser("hybrid", help="plan JSON from build/hybrid_plan, or a hybrid instance")
    hy.add_argument("plan")
    gr = sub.add_parser("grid", help="plan file from build/api, run_cmp or unsafe")
    gr.add_argument("-m", "--map", required=True, help="MovingAI map file")
    gr.add_argument("-i", "--instance", required=True, help="instance JSON")
    gr.add_argument("-p", "--plan", help="plan file (omit to render the instance only)")

    for p in (hy, gr):
        p.add_argument("-o", "--out", default="plan.mp4")
        p.add_argument("--speedup", type=float, default=3.0,
                       help="times faster than real time (default 3; one grid "
                            "timestep lasts one second)")
        p.add_argument("--fps", type=int, default=0,
                       help="frame rate before --speedup (default: ticks per second)")
        p.add_argument("--px-per-unit", type=float, default=0,
                       help="pixels per cell (default 64 hybrid, 24 grid)")
        p.add_argument("--axes", help="screen direction of +x then +y, two of "
                                      "U/D/L/R (default RU hybrid, RD grid)")
        p.add_argument("--name", help="text in the status line instead of the instance name")
        p.add_argument("--no-cstrs", dest="constraints", action="store_false",
                       help="do not draw the unsafe cells")
        p.add_argument("--env", action="store_true", help="drop the plan, draw the instance only")
        p.add_argument("--no-hud", action="store_true", help="drop the status line")
        p.add_argument("--draw-axes", action="store_true", help="draw x/y arrows at the origin")
        p.add_argument("--detail", action="store_true",
                       help="draw whole paths: done part solid, rest dashed")
        p.add_argument("--agent-only", action="store_true",
                       help="with --detail: the robot's path only")
        p.add_argument("--hold", type=float, default=1.5, help="seconds to hold the last frame")
        p.add_argument("-q", "--quiet", action="store_true")
    args = ap.parse_args(argv)

    if args.kind == "hybrid":
        with open(args.plan) as f:
            scene = scene_from_dump(json.load(f), env=args.env)
        axes, px = args.axes or "RU", args.px_per_unit or 64.0
    else:
        scene = scene_from_grid(args.map, args.instance, args.plan, env=args.env)
        axes, px = args.axes or "RD", args.px_per_unit or 24.0
    if args.name:
        scene.name = args.name
    if not scene.frames:
        raise SystemExit("nothing to render: no plan and no obstacles")

    view = View(scene, px, axes, hud=not args.no_hud)
    fps = max(1, round((args.fps or scene.ticks_per_second) * args.speedup))
    render(scene, view, args.out, fps, hold_frames=int(args.hold * fps),
           quiet=args.quiet, show_constraints=args.constraints, detail=args.detail,
           agent_only=args.agent_only, draw_axes=args.draw_axes, hud=not args.no_hud)
    if not args.quiet:
        print("wrote %s (%d frames @ %d fps)" % (args.out, scene.frames, fps))


if __name__ == "__main__":
    main()
