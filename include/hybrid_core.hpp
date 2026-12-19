#pragma once
// HybridCore, the search both hybrid planners run: a first-order unicycle over
// motion primitives in continuous SE(2), with dynamic-obstacle constraints kept
// on the grid as safe intervals. See CONTEXT.md and docs/adr/0001..0006.
//
// It generates successors; it does not run a search. Task progress is a task
// mask (ADR 0006), and the core has no opinion about which task comes next,
// what the remaining tour costs, or what the frontier keeps. The A* loop lives
// in each planner, written out, so that reading HybridMLA or HybridHPPSIPP
// shows what happens to a label without leaving the file. What they call here:
//
//   root_label(res)           the initial label, or cell < 0 with a reason
//   serve(cur, cid, j, out)   the atomic SERVE successor, or false
//   drive(cur, cid, control)  the MOVE/ROTATE successors of one primitive
//   can_stop / better_partial / task_cell   one-line tests the loop needs
//   open_list()               the f-ordered queue
//   build_trajectory(tail)    the plan, replayed from the label chain
//
// Nothing in this file calls a planner. The dependency runs one way, and both
// planners leave `h` to be filled in by their own heuristic on the way out.
//
// HybridMLA (hybrid_mla.hpp) and HybridHPPSIPP (hybrid_hpp_sipp.hpp) share this
// and nothing else. Neither includes the other: they are two algorithms, not
// one specialised from the other, which is how the grid pair they are aligned
// to is written (`ALGO` in Algo.hpp derives from nothing).
//
// The grid planner in SIPP.hpp is untouched; only its SafeInterval machinery is
// reused.
#include "SIPP.hpp"
#include "dijkstra.hpp"
#include "graph.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace raplab {
namespace hybrid {

using Time = long;
using Cost = long;
using rzq::basic::Grid;
using rzq::basic::GridkConn;
using raplab::search::INFT;
using raplab::search::SafeInterval;
using raplab::search::SafeIntervalManager;

const double TWO_PI = 6.283185307179586476925287;

// The task mask occupies the 12 dominance-key bits that held `k` (ADR 0006), so
// an instance with more tasks than this is rejected at construction.
const int MAX_TASKS = 12;

// How many prune cells one axis of the dominance key can tell apart: each axis
// gets 12 of the key's bits. A map spanning more than this is rejected at
// construction rather than wrapping two distinct states onto one key.
const long PRUNE_CELLS_PER_AXIS = 1L << 12;

// Boundary guard for the prune cell. A coordinate is rounded to this many
// decimals before it is floored into a cell, so a state sitting on a cell
// boundary — 0.25 and 0.25 - 1e-12, say — lands in the same cell whichever
// side of it floating-point noise put it. A numeric guard, not a knob: no
// behaviour depends on its value beyond "boundaries are deterministic".
const double PRUNE_EPS = 1e-9;
inline double round_eps(double v) { return std::round(v / PRUNE_EPS) * PRUNE_EPS; }

// Which cell of side `side` a coordinate is in, with that guard. Every place a
// state is assigned to a cell reads it — the prune cell, the constraint cell,
// the validator and the grid reference — so a state a hair below a boundary is
// in the same cell everywhere. Prune cells nest inside constraint cells only
// while both are assigned the same way. (Range scans over cells, such as a
// capsule's bounding box, are not assignments and keep their plain floor.)
inline long cell_index(double v, double side) {
  return (long)std::floor(round_eps(v / side));
}

typedef uint32_t TaskMask;

inline int popcount(TaskMask m) {
  int n = 0;
  for (; m; m &= m - 1)
    n++;
  return n;
}

// Continuous coordinates use the grid's image convention: x is the column
// direction, y is the row direction (increasing downwards). Cell (row, col)
// covers [col*cs, (col+1)*cs) x [row*cs, (row+1)*cs).
struct Pose {
  double x = 0, y = 0, theta = 0;
};

struct Control {
  double v = 0, w = 0;
};

enum Action { MOVE = 0, ROTATE = 1, WAIT = 2, SERVE = 3 };

inline const char *action_name(int a) {
  switch (a) {
  case MOVE:
    return "MOVE";
  case ROTATE:
    return "ROTATE";
  case WAIT:
    return "WAIT";
  default:
    return "SERVE";
  }
}

inline int action_from_name(const std::string &s) {
  if (s == "MOVE")
    return MOVE;
  if (s == "ROTATE")
    return ROTATE;
  if (s == "WAIT")
    return WAIT;
  return SERVE;
}

inline double norm_angle(double a) {
  a = std::fmod(a, TWO_PI);
  if (a < 0)
    a += TWO_PI;
  return a;
}

// signed shortest angular difference a - b, in (-pi, pi]
inline double angle_diff(double a, double b) {
  double d = norm_angle(a - b);
  if (d > TWO_PI / 2)
    d -= TWO_PI;
  return d;
}

// One RK4 substep of the first-order unicycle. The clock guarantees that one
// substep is exactly one tick, so `dt` is always 1/ticks_per_second.
inline Pose rk4_step(const Pose &p, const Control &u, double dt) {
  double dx[4], dy[4], dth[4];
  double th[4];
  th[0] = p.theta;
  th[1] = p.theta + 0.5 * dt * u.w;
  th[2] = p.theta + 0.5 * dt * u.w; // theta-rate is constant, so k2 == k3
  th[3] = p.theta + dt * u.w;
  for (int i = 0; i < 4; i++) {
    dx[i] = u.v * std::cos(th[i]);
    dy[i] = u.v * std::sin(th[i]);
    dth[i] = u.w;
  }
  Pose out;
  out.x = p.x + dt / 6.0 * (dx[0] + 2 * dx[1] + 2 * dx[2] + dx[3]);
  out.y = p.y + dt / 6.0 * (dy[0] + 2 * dy[1] + 2 * dy[2] + dy[3]);
  out.theta = norm_angle(p.theta + dt / 6.0 * (dth[0] + 2 * dth[1] + 2 * dth[2] + dth[3]));
  return out;
}

// -- geometry ---------------------------------------------------------------
//
// Segment-to-box distance and its parts. They live here rather than in
// hybrid_convert.hpp because both users need them: the offline capsule sweep,
// and the static-clearance predicate below, which is on the solve path.

inline double pt_seg_dist(double px, double py, double x1, double y1, double x2,
                          double y2) {
  double dx = x2 - x1, dy = y2 - y1;
  double len2 = dx * dx + dy * dy;
  double s = (len2 > 0) ? ((px - x1) * dx + (py - y1) * dy) / len2 : 0.0;
  s = s < 0 ? 0 : (s > 1 ? 1 : s);
  double qx = x1 + s * dx, qy = y1 + s * dy;
  return std::sqrt((px - qx) * (px - qx) + (py - qy) * (py - qy));
}

// 0 when the point is inside the box
inline double pt_box_dist(double px, double py, double x0, double y0, double x1,
                          double y1) {
  double dx = std::max(std::max(x0 - px, px - x1), 0.0);
  double dy = std::max(std::max(y0 - py, py - y1), 0.0);
  return std::sqrt(dx * dx + dy * dy);
}

// Liang-Barsky: does the segment touch the axis-aligned box at all?
inline bool seg_box_hit(double x1, double y1, double x2, double y2, double bx0,
                        double by0, double bx1, double by1) {
  double dx = x2 - x1, dy = y2 - y1;
  double p[4] = {-dx, dx, -dy, dy};
  double q[4] = {x1 - bx0, bx1 - x1, y1 - by0, by1 - y1};
  double t0 = 0.0, t1 = 1.0;
  for (int i = 0; i < 4; i++) {
    if (p[i] == 0.0) {
      if (q[i] < 0)
        return false; // parallel to this slab and outside it
    } else {
      double r = q[i] / p[i];
      if (p[i] < 0) {
        if (r > t1)
          return false;
        if (r > t0)
          t0 = r;
      } else {
        if (r < t0)
          return false;
        if (r < t1)
          t1 = r;
      }
    }
  }
  return true;
}

// Distance from a segment to an axis-aligned box. Once they are disjoint the
// closest pair involves a vertex of one and the other, so the six vertex
// distances cover it; the overlap case is why the hit test comes first.
inline double seg_box_dist(double x1, double y1, double x2, double y2,
                           double bx0, double by0, double bx1, double by1) {
  if (seg_box_hit(x1, y1, x2, y2, bx0, by0, bx1, by1))
    return 0.0;
  double d = std::min(pt_box_dist(x1, y1, bx0, by0, bx1, by1),
                      pt_box_dist(x2, y2, bx0, by0, bx1, by1));
  d = std::min(d, pt_seg_dist(bx0, by0, x1, y1, x2, y2));
  d = std::min(d, pt_seg_dist(bx1, by0, x1, y1, x2, y2));
  d = std::min(d, pt_seg_dist(bx0, by1, x1, y1, x2, y2));
  d = std::min(d, pt_seg_dist(bx1, by1, x1, y1, x2, y2));
  return d;
}

// Static clearance (ADR 0003 amendment 1): the reference point must stay
// further than `clear` from every blocked cell and from the region outside the
// map. Tested over the swept chord between two consecutive ticks rather than at
// the samples themselves, so nothing slips through between them. A degenerate
// segment (a == b) is the point test.
//
// Heading-independent, because the footprint is a bounding circle, and it
// touches no safe interval, so the interval abstraction ADR 0003 protects is
// untouched.
inline bool seg_clear(const std::vector<std::string> &map, double cs,
                      double clear, double ax, double ay, double bx, double by) {
  int nrow = (int)map.size();
  int ncol = nrow ? (int)map[0].size() : 0;
  // derived from the clearance, not a fixed 3x3: `margin` is a run-time knob
  // and can push clearance past one cell. floor+1 rather than ceil so a
  // clearance that is an exact multiple of the cell still scans one cell
  // beyond the ones it can reach.
  int pad = (int)std::floor(clear / cs) + 1;
  int c0 = (int)std::floor(std::min(ax, bx) / cs) - pad;
  int c1 = (int)std::floor(std::max(ax, bx) / cs) + pad;
  int r0 = (int)std::floor(std::min(ay, by) / cs) - pad;
  int r1 = (int)std::floor(std::max(ay, by) / cs) + pad;
  for (int r = r0; r <= r1; r++) {
    for (int c = c0; c <= c1; c++) {
      // off-map counts as blocked: letting the footprint hang over the edge is
      // the same bug in another coordinate
      bool blocked =
          r < 0 || r >= nrow || c < 0 || c >= ncol || map[(size_t)r][(size_t)c] != '.';
      if (!blocked)
        continue;
      if (seg_box_dist(ax, ay, bx, by, c * cs, r * cs, (c + 1) * cs,
                       (r + 1) * cs) <= clear)
        return false;
    }
  }
  return true;
}

// Everything physical is given in seconds/units; ticks are derived. This is
// what makes `ticks_per_second` a pure resolution knob.
struct Params {
  long ticks_per_second = 10;
  double cell_size = 1.0;
  double v_max = 1.0;
  // omega_max is sized from the turning radius, in cells: r = v_max / w_max.
  // 1.91 cells makes one primitive turn exactly 30 degrees at these defaults,
  // so headings sit on a 15-degree lattice and three in-place rotations make a
  // right-angle turn exactly.
  double turn_radius_cells = 1.9;
  int n_omega = 5;            // cruise tier: odd, so omega = 0 is included
  bool rotation_tier = true;  // in-place rotation (0, +/- omega_max)
  // A cruise primitive covers v_max * primitive_seconds units. It must be at
  // least one prune cell across, or a straight run inside a single cell is
  // dominated by its own parent and the search cannot advance. Necessary, not
  // sufficient: a diagonal heading spends only d/sqrt(2) of that reach on each
  // axis and still loses the occasional primitive — the accepted lossiness of
  // the dominance rule (ADR 0001), whose knob is `spatial_resolution`.
  // Checked at construction, so a primitive shorter than a prune cell is a
  // rejected instance rather than a search that silently cannot advance.
  double primitive_seconds = 1.0;
  double service_seconds = 1.0;
  double robot_radius = 0.3; // bounding circle, so collision is
                             // heading-independent (ADR 0003)
  int n_theta = 24;          // prune cells per revolution: Δθ = 2π / n_theta
  // The prune cell's side, in world units. Duplicate detection is Hybrid A*'s:
  // two states in one spatial_resolution x spatial_resolution x (2pi/n_theta)
  // cell are the same state, and the earlier one is kept. Independent of
  // `cell_size` and of the map — `cell_size` describes the environment and is
  // never read by the search; this describes the search (ADR 0003 amendment 2).
  // Lowering it only splits cells, so it can lose no solution the coarser
  // setting found; what it buys is motion primitives shorter than a constraint
  // cell. A constraint cell must be a whole number of prune cells across, so
  // prune cells nest inside constraint cells: `SafeInterval::key` is an index
  // local to its constraint cell, and nesting is what keeps it unambiguous.
  // The search reads it as the nearest exact divisor of `cell_size` (its own
  // copy of these params is snapped at construction; the instance is not).
  double spatial_resolution = 1.0;
  double heurw = 1.0;
  bool stay = true;
  long max_expansions = 2000000;
  // To the planner this is the clearance the reference point keeps from the
  // static map, and nothing else. The two ground truths a search runs on are
  // separate: dynamic safety is node_constraints, already generated and read as
  // they are (ADR 0005); static safety is this. Inflation belongs to generating
  // those constraints and never reaches here.
  double margin = 0.1;
  // Tick of the initial label. Nonzero so the generator can plan an obstacle leg
  // that departs mid-timeline with this same planner.
  long start_tick = 0;

  double dt() const { return 1.0 / (double)ticks_per_second; }
  Time sim_steps() const {
    Time n = (Time)std::lround(primitive_seconds * ticks_per_second);
    return n < 1 ? 1 : n;
  }
  Time service_time() const {
    Time n = (Time)std::lround(service_seconds * ticks_per_second);
    return n < 1 ? 1 : n;
  }
  double w_max() const { return v_max / (turn_radius_cells * cell_size); }
  // How far a cruise primitive advances the reference point. Measured off the
  // tick clock rather than `v_max * primitive_seconds`, because `sim_steps`
  // rounds and this is compared against a prune-cell side.
  double primitive_reach() const { return v_max * dt() * (double)sim_steps(); }
  // Static clearance (ADR 0003 amendment 1): how far the reference point must
  // keep from every blocked cell and from the region outside the map.
  // `robot_radius` is the physical property, `margin` the tunable knob.
  double clearance() const { return robot_radius + margin; }
  // How far from the cell centre the SERVE action may leave the reference
  // point. Derived, not authored (ADR 0004): rotate and drive durations round
  // to whole ticks, so the robot stops half a tick of drive short, plus the
  // lateral miss from rounding the rotation over the longest approach (a cell
  // corner is cell_size/sqrt(2) from the centre).
  double service_tolerance() const {
    return v_max * dt() / 2.0 +
           (cell_size / std::sqrt(2.0)) * (w_max() * dt() / 2.0);
  }
  // ticks to traverse one grid step at full speed; the single unit conversion
  // that turns grid-Dijkstra distances into the search's clock.
  double ticks_per_grid_step() const {
    return cell_size / v_max * (double)ticks_per_second;
  }
};

// A position with no heading: obstacles are discs, so their trajectories are
// strictly space-time (ADR 0005).
struct Vec2 {
  double x = 0, y = 0;
};

// One obstacle's per-tick trajectory: the tick is the array index, states are
// dense from tick 0, and the final position is held forever. Never read by the
// planner — only by the validator's continuous layer and the visualiser.
struct Obstacle {
  double radius = 0.3;
  std::vector<Vec2> states;
};

struct Instance {
  std::string name = "";
  std::string feasible = "unknown"; // "feasible" | "infeasible" | "unknown"
  std::vector<std::string> map;     // rows; '.' free, anything else blocked
  Pose start;
  std::vector<std::vector<int> > tasks;            // {row, col} per task
  std::vector<Obstacle> dynobst;                   // continuous ground truth
  std::vector<std::vector<long> > node_constraints; // {vid, tick} pairs (`ncs`)
  Params params;
};

struct TickState {
  Time t = 0;
  double x = 0, y = 0, theta = 0;
  int k = 0;
  int action = WAIT;
  double v = 0, w = 0;
};

struct PlanResult {
  bool success = false;
  int max_k = 0;
  std::string terminal_cause = "";
  Time end_tick = -1;                 // last tick of the (possibly partial) plan
  // Instance task indices in served order — the visiting order this plan
  // actually realised, one entry per service run. `task_arrival` stays
  // positional: entry i is the arrival of task `sequence[i]`.
  std::vector<int> sequence;
  std::vector<Time> task_arrival;    // tick the i-th service run began
  std::vector<TickState> trajectory; // one entry per tick, ticks 0..end_tick
  long generated = 0, expanded = 0, pruned = 0;
};

// ---------------------------------------------------------------------------

inline GridkConn build_graph(const std::vector<std::string> &map) {
  int nr = (int)map.size();
  int nc = nr ? (int)map[0].size() : 0;
  Grid g(nr, nc, 0);
  for (int r = 0; r < nr; r++)
    for (int c = 0; c < nc; c++)
      g.Set(r, c, map[r][c] == '.' ? 0 : 1);
  std::vector<Grid> cvecs;
  cvecs.push_back(Grid(nr, nc, 1));
  GridkConn out;
  out.Init(g, cvecs);
  return out;
}

// Mirrors GridkConn::v, which needs a graph instance the validator has no
// reason to build.
inline long cell_vid(int row, int col, int ncol) {
  return (long)col + (long)row * ncol;
}

// remark: linear scan over one cell's unsafe intervals. Cells carry a handful
// of them; switch to binary search if profiles say otherwise.
inline bool cell_safe_at(SafeIntervalManager &m, long v, Time t) {
  auto it = m.cstrs.find(v);
  if (it == m.cstrs.end())
    return true;
  for (size_t i = 0; i < it->second.size(); i++)
    if (it->second[i].is_in(t))
      return false;
  return true;
}

struct HNode {
  Pose p;
  Time t = 0;
  TaskMask mask = 0; // tasks serviced so far; a prefix under a fixed sequence
  SafeInterval si;
  long cell = -1;
  Cost g = 0, h = 0;
  int id = 0, pa = -1;
  // the edge that produced this node, replayed to rebuild the trajectory
  int action = WAIT;
  Control u; // the primitive's control; for SERVE, the rotation control
  Time wait = 0; // ticks held at the parent pose before departing
  Time dur = 0;  // ticks of the primitive (or service_time for SERVE)
  Time rot = 0, drv = 0; // SERVE only: ticks spent rotating, then driving
  int task = -1;         // SERVE only: the instance task index this run served
};

// The five things a planner supplies to `run` are named in this file's header
// comment. Nothing here knows which planner it is running.
struct HybridCore {
  Instance inst;
  Params prm;
  GridkConn graph;
  SafeIntervalManager sim;
  std::vector<Control> controls;

  int nrow = 0, ncol = 0;
  Time T = 1, service_ticks = 1;

  // grid distances from every task, by Dijkstra over the static map. Both
  // planners' heuristics are built out of these and nothing else.
  std::vector<std::unordered_map<long, long> > dist;

  std::vector<HNode> nodes;

  // ADR 0002's decision, made switchable so the re-entry tour can be shown to
  // be the discriminator it claims to be: with this off the key carries no task
  // progress at all — the k-less key the ADR rejects — and that instance must
  // stop being solvable. Nothing but those regression tests writes it, one per
  // planner.
  bool mask_in_key = true;

  explicit HybridCore(const Instance &instance)
      : inst(instance), prm(instance.params), graph(build_graph(instance.map)),
        sim(instance.node_constraints) {
    if ((int)instance.tasks.size() > MAX_TASKS) {
      std::ostringstream os;
      os << "instance has " << instance.tasks.size() << " tasks, but the task mask in the "
         << "dominance key holds at most " << MAX_TASKS
         << "; more would collide silently (ADR 0006)";
      throw std::invalid_argument(os.str());
    }
    if (prm.service_tolerance() + prm.robot_radius > prm.cell_size / 2.0)
      throw std::invalid_argument(
          "misconfigured instance: service_tolerance + robot_radius exceeds cell_size / 2, "
          "so a serviced robot's footprint cannot fit inside the task cell");
    if (!(prm.spatial_resolution > 0.0))
      throw std::invalid_argument(
          "misconfigured instance: spatial_resolution must be a positive size, in world units");
    // A whole number of prune cells to the constraint cell, which is what
    // "prune cells nest inside constraint cells" requires (ADR 0003 amendment
    // 2). `SafeInterval::key` is an index into its own constraint cell's
    // interval list, so a prune cell straddling two of them would put interval
    // 0 of one and interval 0 of the other on the same dominance key: different
    // deadlines, same state. Nothing downstream could detect that, so it is
    // refused here.
    double per_cell = prm.cell_size / prm.spatial_resolution;
    long prune_per_constraint_cell = (long)std::floor(per_cell + 0.5);
    if (prune_per_constraint_cell < 1) {
      std::ostringstream os;
      os << "misconfigured instance: a prune cell of " << prm.spatial_resolution
         << " is larger than the constraint cell of " << prm.cell_size
         << "; spatial_resolution must be at most cell_size";
      throw std::invalid_argument(os.str());
    }
    if (std::fabs(per_cell - (double)prune_per_constraint_cell) > 1e-5) {
      std::ostringstream os;
      os << "misconfigured instance: the constraint cell of " << prm.cell_size << " is "
         << per_cell << " prune cells across, which is not a whole number, so a prune "
         << "cell would straddle two constraint cells and their safe-interval indices "
         << "would collide; cell_size / spatial_resolution must be a positive integer";
      throw std::invalid_argument(os.str());
    }
    // Read as the nearest exact divisor, so `0.333333` means a third of a cell
    // and prune-cell boundaries fall exactly on constraint-cell boundaries
    // rather than a few millionths off. The instance's own value is untouched;
    // this is the search's copy.
    prm.spatial_resolution = prm.cell_size / (double)prune_per_constraint_cell;
    // The assumption this replaces used to be a comment nobody enforced: a
    // straight run that stays inside one prune cell arrives later than its own
    // parent at the same key and is discarded, so the search cannot advance.
    // Equality passes: a reach of exactly one cell side still lands the far end
    // in the next cell, which is what the shipped defaults rely on.
    if (prm.primitive_reach() < prm.spatial_resolution) {
      std::ostringstream os;
      os << "misconfigured instance: a cruise primitive reaches "
         << prm.primitive_reach() << " units but a prune cell is " << prm.spatial_resolution
         << " across, so a straight run would be dominated by its own parent; "
         << "raise primitive_seconds or lower spatial_resolution";
      throw std::invalid_argument(os.str());
    }
    nrow = graph.GetGridRow();
    ncol = graph.GetGridCol();
    // Each cell axis gets 12 key bits, and the map spans ncol/nrow constraint
    // cells of `prune_per_constraint_cell` prune cells each — exact, by the check above.
    long cx = (long)ncol * prune_per_constraint_cell, cy = (long)nrow * prune_per_constraint_cell;
    if (cx > PRUNE_CELLS_PER_AXIS || cy > PRUNE_CELLS_PER_AXIS) {
      std::ostringstream os;
      os << "instance spans " << cx << "x" << cy << " prune cells, but each key axis "
         << "holds at most " << PRUNE_CELLS_PER_AXIS
         << "; more would collide silently. Raise spatial_resolution";
      throw std::invalid_argument(os.str());
    }
    T = prm.sim_steps();
    service_ticks = prm.service_time();
    build_controls();
    build_dist();
  }

  // -- geometry ------------------------------------------------------------

  int row_of(double y) const { return (int)cell_index(y, prm.cell_size); }
  int col_of(double x) const { return (int)cell_index(x, prm.cell_size); }

  // The prune cell's two spatial axes: a pure function of the coordinate and
  // the cell side. No `cell_size`, no map width, no lookup — the prune cell is
  // where two states become one, and it shares nothing with the constraint
  // grid. The coordinate is rounded to PRUNE_EPS before the floor, so a state
  // on a cell boundary is assigned to one side of it deterministically.
  long prune_cx(double x) const { return cell_index(x, prm.spatial_resolution); }
  long prune_cy(double y) const { return cell_index(y, prm.spatial_resolution); }

  bool in_bounds(int r, int c) const {
    return r >= 0 && r < nrow && c >= 0 && c < ncol;
  }

  // constraint cell of a continuous point, or -1 if off-map / blocked
  long cell_of(const Pose &p) {
    int r = row_of(p.y), c = col_of(p.x);
    if (!in_bounds(r, c))
      return -1;
    if (graph.GetGridValue(graph.v(r, c)) != 0)
      return -1;
    return graph.v(r, c);
  }

  // Static clearance over the swept chord between two consecutive ticks. A
  // pose closer than this to a wall is not a state, whatever its cell says, so
  // `cell_of` stays a pure cell lookup and this is a separate predicate — it
  // needs two poses and cannot live there.
  bool clear_seg(const Pose &a, const Pose &b) const {
    return seg_clear(inst.map, prm.cell_size, prm.clearance(), a.x, a.y, b.x, b.y);
  }
  bool clear_pose(const Pose &a) const { return clear_seg(a, a); }

  // The prune cell's heading axis, with the same boundary guard.
  int prune_ctheta(double th) const {
    int b = (int)std::floor(round_eps(norm_angle(th) / TWO_PI * prm.n_theta));
    if (b < 0)
      b = 0;
    if (b >= prm.n_theta)
      b = prm.n_theta - 1;
    return b;
  }

  // (task mask, prune cell, safe interval) — ADR 0001/0002/0006 — packed into
  // one integer so the frontier can be a hash map. The prune cell's three
  // sides are independent knobs: x and y at `spatial_resolution`, theta at
  // `n_theta`. The mask gets the 12 top bits, which is why MAX_TASKS is 12.
  // A planner whose dominance is not per-mask passes 0 and keeps the task set
  // out of the key, as the grid joint algorithm's `L2K` does.
  //
  // `ikey` is `SafeInterval::key`, an index local to the pose's constraint
  // cell. It is unambiguous here only because prune cells nest inside
  // constraint cells, which is why the constructor insists on it.
  uint64_t prune_key(TaskMask mask, const Pose &p, int ikey) const {
    if (!mask_in_key)
      mask = 0;
    return ((uint64_t)prune_cx(p.x) & 0xFFF) | (((uint64_t)prune_cy(p.y) & 0xFFF) << 12) |
           (((uint64_t)prune_ctheta(p.theta) & 0xFF) << 24) |
           (((uint64_t)ikey & 0xFFFFF) << 32) | (((uint64_t)mask & 0xFFF) << 52);
  }

  // -- control set ---------------------------------------------------------

  void build_controls() {
    controls.clear();
    double wm = prm.w_max();
    int n = prm.n_omega < 1 ? 1 : prm.n_omega;
    // cruise tier: full speed, bounded turn
    if (n == 1) {
      Control c;
      c.v = prm.v_max;
      c.w = 0;
      controls.push_back(c);
    } else {
      for (int i = 0; i < n; i++) {
        Control c;
        c.v = prm.v_max;
        c.w = -wm + 2.0 * wm * i / (n - 1);
        controls.push_back(c);
      }
    }
    // rotation tier: in-place turn. Safe wherever standing is safe, because
    // collision is heading-independent (ADR 0003).
    //
    // remark: for an in-place turn to survive dominance, one rotation
    // primitive must cross a theta bin, i.e. w_max * primitive_seconds >
    // 2*pi/n_theta. The defaults satisfy this; instances that lower
    // primitive_seconds must raise n_theta or they lose the rotation tier.
    if (prm.rotation_tier) {
      Control r;
      r.v = 0;
      r.w = wm;
      controls.push_back(r);
      r.w = -wm;
      controls.push_back(r);
    }
  }

  // -- heuristic input -----------------------------------------------------

  // The grid distances both planners build their bounds from. What each does
  // with them — an exact suffix over a given order, an MST over the unserved
  // set — is the planner's, not the core's.
  void build_dist() {
    size_t n = inst.tasks.size();
    dist.assign(n, std::unordered_map<long, long>());
    for (size_t j = 0; j < n; j++) {
      long v = graph.v(inst.tasks[j][0], inst.tasks[j][1]);
      rzq::search::DijkstraScan dij;
      dij.SetGraphPtr(&graph);
      dij.Search(v, 0);
      dist[j] = dij.GetDistMap();
    }
  }

  // -- successors ------------------------------------------------------------
  //
  // The core generates successors and nothing else. It never calls a planner:
  // the dependency runs one way, planner -> core. `h` is left 0 on everything
  // returned here, because the remaining-cost estimate is the planner's and the
  // core has no opinion about it. The search loop that consumes these lives in
  // each planner's `run`, where it can be read start to finish.

  int new_node(const HNode &n) {
    HNode copy = n;
    copy.id = (int)nodes.size();
    nodes.push_back(copy);
    return copy.id;
  }

  long task_cell(size_t j) {
    return graph.v(inst.tasks[j][0], inst.tasks[j][1]);
  }

  // The `stay` goal test: with `stay` on, a plan must end in an interval that
  // never closes, so the robot can remain where it finished.
  bool can_stop(const HNode &n) const { return !prm.stay || n.si.tr >= INFT; }

  // Which of two labels is the better partial plan to report if the search
  // never reaches a goal: more tasks served, then earlier.
  bool better_partial(const HNode &n, const HNode &bp) const {
    int nk = popcount(n.mask), bk = popcount(bp.mask);
    return nk > bk || (nk == bk && n.t < bp.t);
  }

  // The initial label, with `h` unset. On refusal it comes back with cell < 0
  // and `res.terminal_cause` explaining which refusal it was — both are the
  // instance's, decided before any search happens.
  HNode root_label(PlanResult &res) {
    HNode none;
    none.cell = -1;

    long scell = cell_of(inst.start);
    if (scell < 0 || !clear_pose(inst.start)) {
      res.terminal_cause = "start_blocked";
      return none;
    }
    // Visitable (CONTEXT.md): the held service position sits within
    // service_tolerance of the task's centre, so a centre closer than
    // clearance + service_tolerance to a wall has no legal hold. Checked for
    // every task here rather than discovered as a search that cannot succeed.
    for (size_t j = 0; j < inst.tasks.size(); j++) {
      Pose c;
      c.x = (inst.tasks[j][1] + 0.5) * prm.cell_size;
      c.y = (inst.tasks[j][0] + 0.5) * prm.cell_size;
      if (!seg_clear(inst.map, prm.cell_size,
                     prm.clearance() + prm.service_tolerance(), c.x, c.y, c.x, c.y)) {
        res.terminal_cause = "task_blocked";
        return none;
      }
    }

    const Time t0 = prm.start_tick;
    std::vector<SafeInterval> sis = sim.find_safe_intvs(scell, t0, t0 + 1);
    for (size_t i = 0; i < sis.size(); i++) {
      if (sis[i].tl <= t0 && t0 < sis[i].tr) {
        HNode n;
        n.p = inst.start;
        n.t = t0;
        n.mask = 0;
        n.si = sis[i];
        n.cell = scell;
        n.g = t0;
        n.pa = -1;
        n.action = WAIT;
        return n;
      }
    }
    res.terminal_cause = "start_blocked";
    return none;
  }

  // The SERVE action (ADR 0004): from any pose inside the task's cell, rotate
  // to face the cell centre, drive to it, hold for service_time. One atomic
  // successor into `out`, with that task added to the mask; false if the action
  // cannot be taken from here.
  //
  // Atomic because emitting the centred pose as its own label under the
  // unchanged mask would drop it in the same dominance bucket as the faster
  // edge-grazing label that reached the cell, and it would be pruned.
  //
  // It never waits: standing in the task cell means the label's interval *is*
  // that cell's interval, so waiting cannot reach the cell's next interval
  // without leaving, and delaying inside the current one only pushes the end
  // later. If the interval cannot cover the action, the robot leaves and
  // comes back.
  bool serve(const HNode &cur, int cid, int j, HNode &out) {
    double cx = (inst.tasks[j][1] + 0.5) * prm.cell_size;
    double cy = (inst.tasks[j][0] + 0.5) * prm.cell_size;
    double dx = cx - cur.p.x, dy = cy - cur.p.y;
    double d = std::sqrt(dx * dx + dy * dy);

    Pose p = cur.p;
    Control ru; // rotation control; zero when already close enough to hold
    Time rot = 0, drv = 0;
    if (d > prm.service_tolerance()) {
      // The rotation is locomotion, not a service requirement: a unicycle moves
      // only along its heading. The held heading is whatever the drive left.
      double dth = angle_diff(std::atan2(dy, dx), cur.p.theta);
      ru.v = 0;
      ru.w = (dth >= 0) ? prm.w_max() : -prm.w_max();
      rot = (Time)std::lround(std::fabs(dth) / (prm.w_max() * prm.dt()));
      drv = (Time)std::lround(d / (prm.v_max * prm.dt()));
      Control du;
      du.v = prm.v_max;
      du.w = 0;
      // the rotation is genuinely free: v = 0 leaves x and y fixed through RK4,
      // and the label's own pose already has clearance
      for (Time s = 0; s < rot; s++)
        p = rk4_step(p, ru, prm.dt());
      // the drive is not. The clearance-legal region inside a cell is not
      // convex once a diagonal neighbour is blocked, so a straight line between
      // two legal points of the cell can still cut the corner: same predicate
      // as a primitive's samples.
      for (Time s = 0; s < drv; s++) {
        Pose prev = p;
        p = rk4_step(p, du, prm.dt());
        if (!clear_seg(prev, p))
          return false;
      }
    }

    // All of it or none of it — a shortened hold is not a service. Rotation is
    // in place and the drive is a straight line between two points of a convex
    // square cell, so the whole action stays in the task cell and one test
    // covers it: the label's own interval must cover the closed range
    // [t, t + rot + drv + service_time]. The robot is still standing in the
    // cell on the last tick and intervals are half-open, so `>=` would leave it
    // there one tick after the cell turns unsafe.
    Time total = rot + drv + service_ticks;
    if (cur.si.tr <= cur.t + total)
      return false;

    out = cur;
    out.p = p;
    out.t = cur.t + total;
    out.mask = cur.mask | ((TaskMask)1 << j);
    out.g = out.t;
    out.h = 0;
    out.pa = cid;
    out.action = SERVE;
    out.u = ru;
    out.wait = 0;
    out.dur = service_ticks;
    out.rot = rot;
    out.drv = drv;
    out.task = j;
    return true;
  }

  // The MOVE / ROTATE successors of one control: the primitive integrated once,
  // then one successor per safe interval of the destination cell it can depart
  // into. Empty when the primitive is unusable at all — it leaves the map or
  // breaches static clearance somewhere along the chord.
  std::vector<HNode> drive(const HNode &cur, int cid, const Control &u) {
    std::vector<HNode> out;
    // integrate once from the label's continuous state; the samples are reused
    // for every candidate departure time.
    std::vector<Pose> samples;
    samples.reserve((size_t)T);
    std::vector<long> cells;
    cells.reserve((size_t)T);
    Pose p = cur.p;
    for (Time i = 0; i < T; i++) {
      Pose prev = p;
      p = rk4_step(p, u, prm.dt());
      // static clearance over the chord, so the reference point cannot cut a
      // corner between two samples; a breach anywhere makes the whole primitive
      // unusable, exactly as an off-map sample did
      if (!clear_seg(prev, p))
        return out;
      long c = cell_of(p);
      if (c < 0)
        return out; // static map: the whole primitive is unusable
      samples.push_back(p);
      cells.push_back(c);
    }
    long dest = cells.back();

    Time tl = cur.t + T;
    Time tr = cur.si.tr + T;
    std::vector<SafeInterval> ivs = sim.find_safe_intvs(dest, tl, tr);
    for (size_t i = 0; i < ivs.size(); i++) {
      SafeInterval iv = ivs[i];
      if (!iv.is_overlapped(tl, tr))
        continue;
      Time nt = std::max(iv.tl, tl);
      Time dep = nt - T;
      // every RK4 sample is checked at its own tick; no retry at a later
      // departure if one is unsafe.
      bool ok = true;
      for (Time s = 0; s < T && ok; s++)
        ok = cell_safe_at(sim, cells[(size_t)s], dep + s + 1);
      if (!ok)
        continue;

      HNode n;
      n.p = samples.back();
      n.t = nt;
      n.mask = cur.mask;
      n.si = iv;
      n.cell = dest;
      n.g = nt;
      n.h = 0;
      n.pa = cid;
      n.action = (u.v > 0) ? MOVE : ROTATE;
      n.u = u;
      n.wait = dep - cur.t;
      n.dur = T;
      out.push_back(n);
    }
    return out;
  }

  // -- open list -------------------------------------------------------------
  //
  // Ordered by f = g + h, ties to the larger g, which is the deeper label.
  // Holds node ids; the nodes themselves live in `nodes` and may move as it
  // grows, so the comparator reaches them through the vector.

  struct ByF {
    std::vector<HNode> *nodes;
    bool operator()(int a, int b) const {
      const HNode &x = (*nodes)[a], &y = (*nodes)[b];
      Cost fa = x.g + x.h, fb = y.g + y.h;
      if (fa != fb)
        return fa > fb;
      return x.g > y.g;
    }
  };
  typedef std::priority_queue<int, std::vector<int>, ByF> Queue;

  Queue open_list() {
    ByF cmp;
    cmp.nodes = &nodes;
    return Queue(cmp);
  }
  // -- result --------------------------------------------------------------

  void build_trajectory(int tail, PlanResult &res) {
    std::vector<int> chain;
    for (int id = tail; id >= 0; id = nodes[id].pa)
      chain.push_back(id);
    std::reverse(chain.begin(), chain.end());

    Pose p = nodes[chain[0]].p;
    Time t = nodes[chain[0]].t;
    int k = popcount(nodes[chain[0]].mask);
    res.trajectory.clear();
    res.task_arrival.clear();
    res.sequence.clear();

    for (size_t i = 1; i < chain.size(); i++) {
      const HNode &n = nodes[chain[i]];
      // every action departs after its own wait, SERVE included — its wait is
      // always 0, but replaying it here keeps `t` on the node's clock whatever
      // an edge records.
      for (Time s = 0; s < n.wait; s++)
        res.trajectory.push_back(mk_tick(t + s, p, k, WAIT, Control()));
      t += n.wait;
      if (n.action == SERVE) {
        // rotate and drive are tagged ROTATE and MOVE; SERVE is the held ticks
        // only, which keeps the validator's service rules working unchanged.
        Control du;
        du.v = prm.v_max;
        du.w = 0;
        for (Time s = 0; s < n.rot; s++) {
          res.trajectory.push_back(mk_tick(t + s, p, k, ROTATE, n.u));
          p = rk4_step(p, n.u, prm.dt());
        }
        t += n.rot;
        for (Time s = 0; s < n.drv; s++) {
          res.trajectory.push_back(mk_tick(t + s, p, k, MOVE, du));
          p = rk4_step(p, du, prm.dt());
        }
        t += n.drv;
        res.task_arrival.push_back(t);
        res.sequence.push_back(n.task);
        for (Time s = 0; s < n.dur; s++)
          res.trajectory.push_back(mk_tick(t + s, p, k, SERVE, Control()));
        t += n.dur;
        k = popcount(n.mask);
        continue;
      }
      for (Time s = 0; s < n.dur; s++) {
        res.trajectory.push_back(mk_tick(t + s, p, k, n.action, n.u));
        p = rk4_step(p, n.u, prm.dt());
      }
      t += n.dur;
    }
    res.trajectory.push_back(mk_tick(t, p, k, WAIT, Control()));
    res.end_tick = t;
  }

  static TickState mk_tick(Time t, const Pose &p, int k, int a, const Control &u) {
    TickState s;
    s.t = t;
    s.x = p.x;
    s.y = p.y;
    s.theta = p.theta;
    s.k = k;
    s.action = a;
    s.v = u.v;
    s.w = u.w;
    return s;
  }
};

} // namespace hybrid
} // namespace raplab
