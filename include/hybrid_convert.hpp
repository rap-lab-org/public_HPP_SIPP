#pragma once
// Offline conversion from continuous obstacle trajectories (`dynobst`) to grid
// space-time constraints (`node_constraints`), plus the load-time check that an
// instance's constraints are a superset of what its trajectories imply.
//
// Nothing here is on the solve path: the planner reads only node_constraints
// (ADR 0005). The rule is defined on the trajectory alone, no dynamics
// involved — consecutive states (x1,y1,t) and (x2,y2,t+1) mean the straight
// segment between them is occupied for the whole interval, so it is inflated by
// R into a capsule and every covered cell is marked at both endpoint ticks
// (ADR 0003). Marking both ends is what makes interval openness irrelevant.
#include "hybrid_core.hpp"
#include <set>
#include <sstream>
#include <utility>

namespace raplab {
namespace hybrid {

// -- conversion -------------------------------------------------------------
//
// The segment/box geometry this file's capsule sweep runs on lives in
// hybrid_core.hpp, which the static-clearance predicate on the solve path also
// needs.

typedef std::set<std::pair<long, Time> > MarkSet;

// Every free cell whose square is within R of the segment, at both ticks.
inline void mark_capsule(MarkSet &out, const Vec2 &a, const Vec2 &b, double R,
                         Time t1, Time t2, const std::vector<std::string> &map,
                         double cs) {
  int nrow = (int)map.size();
  int ncol = nrow ? (int)map[0].size() : 0;
  int c0 = (int)std::floor((std::min(a.x, b.x) - R) / cs);
  int c1 = (int)std::floor((std::max(a.x, b.x) + R) / cs);
  int r0 = (int)std::floor((std::min(a.y, b.y) - R) / cs);
  int r1 = (int)std::floor((std::max(a.y, b.y) + R) / cs);
  if (c0 < 0) c0 = 0;
  if (r0 < 0) r0 = 0;
  if (c1 >= ncol) c1 = ncol - 1;
  if (r1 >= nrow) r1 = nrow - 1;
  for (int r = r0; r <= r1; r++) {
    for (int c = c0; c <= c1; c++) {
      if (map[r][c] != '.')
        continue; // a blocked cell is already unreachable; marking it is noise
      if (seg_box_dist(a.x, a.y, b.x, b.y, c * cs, r * cs, (c + 1) * cs,
                       (r + 1) * cs) > R)
        continue;
      long v = cell_vid(r, c, ncol);
      out.insert(std::make_pair(v, t1));
      out.insert(std::make_pair(v, t2));
    }
  }
}

// The derived marks for a whole set of trajectories. `agent_radius` is the
// caller's parameter — the robot's for the final bake, another obstacle's when
// generating trajectories — and R = r_obstacle + agent_radius + margin.
//
// remark: "held forever" is emitted only out to the longest trajectory, since
// `[vid, tick]` cannot express an unbounded mark. A plan that waits past that
// horizon and then walks over a resting obstacle is caught by the validator's
// continuous layer, which does hold the final position forever.
inline std::vector<std::vector<long> >
convert_dynobst(const std::vector<Obstacle> &obs, double agent_radius,
                double margin, const std::vector<std::string> &map,
                double cell_size) {
  MarkSet marks;
  Time horizon = 0;
  for (size_t i = 0; i < obs.size(); i++)
    if (!obs[i].states.empty())
      horizon = std::max(horizon, (Time)obs[i].states.size() - 1);

  for (size_t i = 0; i < obs.size(); i++) {
    const std::vector<Vec2> &st = obs[i].states;
    if (st.empty())
      continue;
    double R = obs[i].radius + agent_radius + margin;
    Time last = (Time)st.size() - 1;
    for (Time t = 0; t <= horizon; t++) {
      Time tn = std::min(t + 1, horizon);
      // past its own last state the obstacle holds, so the segment degenerates
      // to a point and the mark is the resting disc
      mark_capsule(marks, st[(size_t)std::min(t, last)],
                   st[(size_t)std::min(tn, last)], R, t, tn, map, cell_size);
    }
  }

  std::vector<std::vector<long> > out;
  out.reserve(marks.size());
  for (MarkSet::const_iterator it = marks.begin(); it != marks.end(); ++it) {
    std::vector<long> m(2);
    m[0] = it->first;
    m[1] = it->second;
    out.push_back(m);
  }
  return out;
}

// The final robot bake: R = dynobst radius + robot_radius + margin.
inline std::vector<std::vector<long> > derived_marks(const Instance &inst) {
  return convert_dynobst(inst.dynobst, inst.params.robot_radius,
                         inst.params.margin, inst.map, inst.params.cell_size);
}

// `node_constraints` unioned with the derived marks; existing marks (manually
// authored hazards) are never destroyed.
inline std::vector<std::vector<long> >
bake_constraints(const Instance &inst, double agent_radius) {
  MarkSet all;
  for (size_t i = 0; i < inst.node_constraints.size(); i++)
    all.insert(std::make_pair(inst.node_constraints[i][0],
                              (Time)inst.node_constraints[i][1]));
  std::vector<std::vector<long> > derived = convert_dynobst(
      inst.dynobst, agent_radius, inst.params.margin, inst.map,
      inst.params.cell_size);
  for (size_t i = 0; i < derived.size(); i++)
    all.insert(std::make_pair(derived[i][0], (Time)derived[i][1]));

  std::vector<std::vector<long> > out;
  out.reserve(all.size());
  for (MarkSet::const_iterator it = all.begin(); it != all.end(); ++it) {
    std::vector<long> m(2);
    m[0] = it->first;
    m[1] = it->second;
    out.push_back(m);
  }
  return out;
}

// -- load-time alignment ----------------------------------------------------

// The derived marks the instance's `node_constraints` fail to cover. Empty is
// the only acceptable answer; extras in the instance are legal manual hazards.
inline std::vector<std::vector<long> > missing_marks(const Instance &inst) {
  MarkSet have;
  for (size_t i = 0; i < inst.node_constraints.size(); i++)
    have.insert(std::make_pair(inst.node_constraints[i][0],
                               (Time)inst.node_constraints[i][1]));
  std::vector<std::vector<long> > derived = derived_marks(inst);
  std::vector<std::vector<long> > out;
  for (size_t i = 0; i < derived.size(); i++)
    if (!have.count(std::make_pair(derived[i][0], (Time)derived[i][1])))
      out.push_back(derived[i]);
  return out;
}

// How many missing marks the error names before it stops. A stale bake misses a
// handful and every one of them is worth printing — they are the only thing
// that says which part of which trajectory went unbaked. An instance whose
// params were edited away from the ones it was generated at misses thousands,
// and printing those buries the sentence that says what to do.
const size_t ALIGNMENT_ERROR_MARKS = 20;

inline std::string alignment_error(const Instance &inst,
                                   const std::vector<std::vector<long> > &missing) {
  std::ostringstream os;
  os << "instance '" << inst.name << "': node_constraints do not cover "
     << missing.size() << " mark(s) derived from dynobst (R = radius + "
     << inst.params.robot_radius << " + " << inst.params.margin
     << "); re-bake with hybrid_convert. Missing [vid, tick]:";
  size_t n = std::min(missing.size(), ALIGNMENT_ERROR_MARKS);
  for (size_t i = 0; i < n; i++)
    os << " [" << missing[i][0] << "," << missing[i][1] << "]";
  if (n < missing.size())
    os << " ... and " << (missing.size() - n) << " more";
  return os.str();
}

} // namespace hybrid
} // namespace raplab
