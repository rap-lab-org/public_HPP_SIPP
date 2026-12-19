#pragma once
// The visiting sequence the MLA planner consumes (PRD #8, ADR 0006). The
// planner takes an ordered task list and nothing else; producing that order is
// this file's job: LKH over grid Dijkstra distances, an open path from the
// start cell through every task, which is what the grid comparison program
// already runs ahead of its own fixed-sequence planner. Instance files are
// unchanged — the order is a code-level input and a result-level output.
#include "baselines/utils.hpp"
#include "hybrid_core.hpp"
#include <cmath>
#include <unordered_map>
#include <vector>

namespace raplab {
namespace hybrid {

// Authored task indices in the order LKH visits them. Falls back to the
// authored order when there is nothing to order (0 or 1 tasks) or when a task
// is unreachable on the static map: an unreachable task makes the tour
// infeasible whatever the order, and the planner reports that failure far
// better than a TSP solver can.
inline std::vector<int> lkh_sequence(const Instance &inst) {
  size_t n = inst.tasks.size();
  std::vector<int> authored(n);
  for (size_t i = 0; i < n; i++)
    authored[i] = (int)i;
  if (n < 2)
    return authored;

  GridkConn graph = build_graph(inst.map);
  long start = graph.v((int)cell_index(inst.start.y, inst.params.cell_size),
                       (int)cell_index(inst.start.x, inst.params.cell_size));
  std::vector<long> locs(n);
  baseline::DistTable alldist;
  for (size_t i = 0; i < n; i++) {
    locs[i] = graph.v(inst.tasks[i][0], inst.tasks[i][1]);
    rzq::search::DijkstraScan dij;
    dij.SetGraphPtr(&graph);
    dij.Search(locs[i], 0);
    alldist[locs[i]] = dij.GetDistMap();
  }
  // Every entry the distance matrix reads must exist; a Dijkstra map holds only
  // what it reached.
  for (size_t i = 0; i < n; i++) {
    const std::unordered_map<long, long> &d = alldist[locs[i]];
    if (d.find(start) == d.end())
      return authored;
    for (size_t j = 0; j < n; j++)
      if (d.find(locs[j]) == d.end())
        return authored;
  }

  std::vector<long> tour = baseline::gen_tsp_seq(&graph, start, locs, alldist);
  // vids back to task indices; two tasks on one cell take the lowest unused
  std::vector<int> order;
  std::vector<bool> used(n, false);
  for (size_t i = 0; i < tour.size(); i++)
    for (size_t j = 0; j < n; j++)
      if (!used[j] && locs[j] == tour[i]) {
        used[j] = true;
        order.push_back((int)j);
        break;
      }
  return order.size() == n ? order : authored;
}

// The instance the planner is handed: the same problem with its task list in
// visiting order. Everything else is untouched, the `feasible` declaration
// included — that declaration refers to the authored order, which is why
// anything feeding the known-feasible success rate runs authored order.
inline Instance reorder_tasks(const Instance &inst, const std::vector<int> &order) {
  Instance out = inst;
  out.tasks.clear();
  for (size_t i = 0; i < order.size(); i++)
    out.tasks.push_back(inst.tasks[(size_t)order[i]]);
  return out;
}

} // namespace hybrid
} // namespace raplab
