#pragma once
// HybridMLA, the fixed-sequence hybrid planner (aligned to Multi-Label A*): it
// is given the visiting order and plans the tour as one search. See CONTEXT.md
// and docs/adr/0001..0006.
//
// It owns a `HybridCore` and supplies the five things the core asks of a
// planner. Task progress in the search state is a task mask (ADR 0006), not the
// integer sequence position; under a fixed sequence the mask is always a
// prefix, so SERVE takes task `popcount(mask)` and the behaviour is what ADR
// 0002's `k` gave.
//
// It knows nothing about HybridHPPSIPP and HybridHPPSIPP knows nothing about
// it. Neither header includes the other.
#include "hybrid_core.hpp"
#include <unordered_map>
#include <vector>

namespace raplab {
namespace hybrid {

struct HybridMLA {
  HybridCore core;

  // (task mask, prune cell, interval) -> earliest arrival. Exactly
  // one label per key, which is ADR 0001's rule.
  std::unordered_map<uint64_t, Cost> front;
  // remaining-tour constant per sequence position: the legs and services still
  // owed after task k, over the order this instance was handed
  std::vector<double> suffix;

  explicit HybridMLA(const Instance &instance) : core(instance) {
    build_suffix();
  }

  // -- the search ----------------------------------------------------------
  //
  // A* over labels, ordered by arrival + the remaining-tour bound. Written out
  // here rather than shared, so what happens to a label is readable without
  // leaving this file: it is popped, checked against the frontier, tested for
  // the goal, then expanded into a SERVE successor and one per control. What
  // the core supplies is the expansion itself — `serve` and `drive` — and it
  // never calls back into this file.

  PlanResult run() {
    PlanResult res;
    core.nodes.clear();
    front.clear();

    HNode root = core.root_label(res);
    if (root.cell < 0)
      return res; // start_blocked / task_blocked, already named in res
    root.h = hval_mask(root.mask, root.p.x, root.p.y);
    admit(root);
    int rid = core.new_node(root);
    res.generated = 1;

    HybridCore::Queue open = core.open_list();
    open.push(rid);

    const int ntasks = (int)core.inst.tasks.size();
    int best_partial = rid, goal = -1;

    while (!open.empty()) {
      int cid = open.top();
      open.pop();
      // copied, because `core.nodes` may reallocate while generating successors
      HNode cur = core.nodes[cid];

      if (stale(cur))
        continue;

      if (popcount(cur.mask) == ntasks && core.can_stop(cur)) {
        goal = cid;
        res.terminal_cause = "goal_reached";
        res.success = true;
        break;
      }
      res.expanded++;
      if (res.expanded > core.prm.max_expansions) {
        res.terminal_cause = "expansion_limit";
        break;
      }

      // SERVE: the mask is a prefix, so the only servable task is the one its
      // popcount names, and only while standing in that task's cell.
      int j = popcount(cur.mask);
      if (j < ntasks && cur.cell == core.task_cell((size_t)j)) {
        HNode n;
        if (core.serve(cur, cid, j, n))
          offer(open, n, res, best_partial);
      }

      // MOVE / ROTATE: one primitive per control, one successor per safe
      // interval of the cell it lands in.
      for (size_t ci = 0; ci < core.controls.size(); ci++) {
        std::vector<HNode> succ = core.drive(cur, cid, core.controls[ci]);
        for (size_t i = 0; i < succ.size(); i++)
          offer(open, succ[i], res, best_partial);
      }
    }

    if (goal < 0 && res.terminal_cause.empty())
      res.terminal_cause = "open_exhausted";

    int tail = (goal >= 0) ? goal : best_partial;
    res.max_k = popcount(core.nodes[tail].mask);
    core.build_trajectory(tail, res);
    return res;
  }

  // One successor: score it, offer it to the frontier, keep it only if the
  // frontier admits it.
  void offer(HybridCore::Queue &open, HNode &n, PlanResult &res, int &best_partial) {
    n.h = hval_mask(n.mask, n.p.x, n.p.y);
    if (!admit(n)) {
      res.pruned++;
      return;
    }
    int id = core.new_node(n);
    res.generated++;
    open.push(id);
    if (core.better_partial(n, core.nodes[best_partial]))
      best_partial = id;
  }

  // -- heuristic -----------------------------------------------------------

  void build_suffix() {
    size_t n = core.inst.tasks.size();
    suffix.assign(n, 0.0);
    if (n == 0)
      return;
    double conv = core.prm.ticks_per_grid_step();
    suffix[n - 1] = (double)core.service_ticks;
    for (int k = (int)n - 2; k >= 0; k--) {
      long vk = core.graph.v(core.inst.tasks[k][0], core.inst.tasks[k][1]);
      std::unordered_map<long, long>::const_iterator it = core.dist[k + 1].find(vk);
      double leg = (it == core.dist[k + 1].end()) ? (double)INFT : it->second * conv;
      suffix[k] = leg + (double)core.service_ticks + suffix[k + 1];
    }
  }

  // Remaining time in ticks from sequence position k at continuous (x, y).
  // Public: the unit conversion from grid steps to ticks lives here and is the
  // single place a `ticks_per_second`-sized error could hide.
  Cost hval(int k, double x, double y) {
    if (k >= (int)core.inst.tasks.size())
      return 0;
    Pose p;
    p.x = x;
    p.y = y;
    long v = core.cell_of(p);
    if (v < 0)
      return INFT;
    std::unordered_map<long, long>::const_iterator it = core.dist[k].find(v);
    if (it == core.dist[k].end())
      return INFT;
    double h = it->second * core.prm.ticks_per_grid_step() + suffix[k];
    if (h >= (double)INFT)
      return INFT;
    return (Cost)std::lround(h * core.prm.heurw);
  }

  // The core calls the heuristic on the task mask; under a fixed sequence the
  // mask is a prefix, so its popcount is the sequence position (ADR 0006).
  Cost hval_mask(TaskMask m, double x, double y) { return hval(popcount(m), x, y); }

  // -- dominance -----------------------------------------------------------
  //
  // Exactly one earliest-arrival label per (mask, prune cell, interval).

  void clear_frontier() { front.clear(); }

  uint64_t state_key(const HNode &n) {
    return core.prune_key(n.mask, n.p, n.si.key);
  }

  // Is a popped label already beaten by something kept at its state? Only
  // strictly better labels count, or a label would discard itself.
  bool stale(const HNode &cur) {
    std::unordered_map<uint64_t, Cost>::const_iterator it = front.find(state_key(cur));
    return it != front.end() && it->second < cur.g;
  }

  // Record `n` in the frontier and say whether it survives dominance.
  bool admit(const HNode &n) {
    uint64_t key = state_key(n);
    std::unordered_map<uint64_t, Cost>::iterator it = front.find(key);
    if (it != front.end() && it->second <= n.g)
      return false;
    front[key] = n.g;
    return true;
  }

  // -- servicing -----------------------------------------------------------

  // Which tasks SERVE may take from this label. Fixed sequence: the mask is a
  // prefix, so it is the one task its popcount names, and only when the robot
  // stands in that task's cell.
  std::vector<int> servable_tasks(const HNode &cur) {
    std::vector<int> out;
    int j = popcount(cur.mask);
    if (j < (int)core.inst.tasks.size() &&
        cur.cell == core.graph.v(core.inst.tasks[(size_t)j][0],
                                 core.inst.tasks[(size_t)j][1]))
      out.push_back(j);
    return out;
  }
};

} // namespace hybrid
} // namespace raplab
