#pragma once
// The two reported diagnostics: success rate over the instances that declare
// themselves feasible, and the grid-reference arrival ratio. Both are numbers
// in the output and nothing else — no test asserts a threshold on them, and no
// threshold exists to assert until the first distributions do (PRD).
#include "hybrid_core.hpp"
#include <cmath>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace raplab {
namespace hybrid {

// The tick the last service completes, or -1 when nothing was serviced. Not
// `end_tick`: under `stay` the plan carries on past the last service to
// somewhere it may hold forever. This is the point both sides of every arrival
// comparison are read at.
inline Time plan_arrival(const Instance &inst, const PlanResult &res) {
  if (res.task_arrival.empty())
    return -1;
  return res.task_arrival.back() + inst.params.service_time();
}

// What the grid planner arrives at on the same instance, converted to ticks.
// The grid planner runs on its own clock, one cell per timestep, and v_max is
// one cell per grid timestep — that is the unit alignment the comparison rests
// on, and `ticks_per_grid_step` is the whole of it. So the tour is run leg by
// leg through the untouched grid SIPP, on the per-tick constraints folded into
// timesteps, and the answer is multiplied back up. Returns -1 when the grid
// planner cannot finish the tour.
//
// remark: this is a reference, not a bound, and it leans both ways. The fold is
// conservative — a cell blocked at any tick of a timestep is blocked for the
// whole timestep, the only reading available at one cell per timestep — while
// the grid planner keeps its own `can_service` interval-width check, the slack
// ADR 0004 declines to copy, so it can service where the hybrid planner has to
// wait. A 4-connected grid also cannot cut a corner the way a continuous plan
// does, so a ratio below 1 is a normal reading on an open map.
inline Time grid_reference_arrival(const Instance &inst) {
  long step = (long)std::lround(inst.params.ticks_per_grid_step());
  if (step < 1)
    step = 1;
  std::set<std::pair<long, Time> > folded;
  for (size_t i = 0; i < inst.node_constraints.size(); i++)
    folded.insert(std::make_pair(inst.node_constraints[i][0],
                                 (Time)inst.node_constraints[i][1] / step));
  std::vector<std::vector<long> > ncs;
  ncs.reserve(folded.size());
  for (std::set<std::pair<long, Time> >::const_iterator it = folded.begin();
       it != folded.end(); ++it) {
    std::vector<long> m(2);
    m[0] = it->first;
    m[1] = (long)it->second;
    ncs.push_back(m);
  }

  GridkConn graph = build_graph(inst.map);
  raplab::search::SIPP sipp(&graph, ncs);
  int r = (int)cell_index(inst.start.y, inst.params.cell_size);
  int c = (int)cell_index(inst.start.x, inst.params.cell_size);
  long cur = graph.v(r, c);
  // durations round up, so the fold never shortens one
  Time service = (inst.params.service_time() + step - 1) / step;
  Time t = (inst.params.start_tick + step - 1) / step;
  for (size_t j = 0; j < inst.tasks.size(); j++) {
    long goal = graph.v(inst.tasks[j][0], inst.tasks[j][1]);
    Cost arrive = sipp.run(cur, goal, t);
    if (arrive < 0)
      return -1;
    t = (Time)arrive + service;
    cur = goal;
  }
  return t * step;
}

// One instance's numbers, plus the running success rate over the instances that
// declared themselves feasible.
struct Metrics {
  int known_feasible = 0, solved = 0;
  std::ostringstream rows;

  void add(const Instance &inst, const PlanResult &res) {
    if (inst.feasible == "feasible") {
      known_feasible++;
      solved += res.success ? 1 : 0;
    }
    Time arrival = plan_arrival(inst, res);
    Time ref = grid_reference_arrival(inst);
    rows << "  " << pad(inst.name.empty() ? "(unnamed)" : inst.name) << " declared="
         << pad(inst.feasible, 11) << " success=" << (res.success ? "yes" : "no ")
         << " arrival=";
    if (arrival < 0)
      rows << "none"; // nothing was serviced, so there is no arrival to report
    else
      rows << arrival << "t";
    rows << " grid_ref=";
    if (ref < 0)
      rows << "none ratio=n/a\n";
    else if (!res.success || arrival < 0 || ref <= 0)
      rows << ref << "t ratio=n/a\n";
    else {
      std::ostringstream v;
      v.precision(3);
      v << std::fixed << (double)arrival / (double)ref;
      rows << ref << "t ratio=" << v.str() << "\n";
    }
  }

  // `rate` is off for a single instance, where a success rate is just its
  // success flag written as a fraction.
  std::string report(bool rate = true) const {
    std::ostringstream os;
    os << "metrics (reported, never asserted)\n" << rows.str();
    if (!rate)
      return os.str();
    os << "  known-feasible success rate: " << solved << "/" << known_feasible;
    if (known_feasible > 0)
      os << " (" << (100.0 * solved / known_feasible) << "%)";
    os << "\n";
    return os.str();
  }

  static std::string pad(const std::string &s, size_t n = 16) {
    return s.size() >= n ? s : s + std::string(n - s.size(), ' ');
  }
};

} // namespace hybrid
} // namespace raplab
