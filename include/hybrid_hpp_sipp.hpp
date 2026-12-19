#pragma once
// HybridHPPSIPP, the joint hybrid planner: it plans the visiting sequence and
// the paths together, in one search. See CONTEXT.md and docs/adr/0006.
//
// This file is deliberately written in ALGO's terms (include/Algo.hpp,
// source/Algo.cpp), the grid joint algorithm it is aligned to, so the two can
// be read side by side. What is named after what:
//
//   ALGO                        here
//   b_Label                     HNode (the core's label type, shared with MLA)
//   l.tasks (TaskSet)           l.mask (TaskMask); is_subset is the same sense
//   l.t / l.tb / l.sid / l.v    l.t / l.si.tr / l.si.key / l.p
//   _LabelDom(la, lb, weak)     _LabelDom(la, lb, weak), a direct port
//   FrontierTree                Frontier, with the same Check/Filter/Add/Update
//   b_alpha, FKey, L2K(l)       b_alpha, FKey, L2K(l)
//   _open, _lo, numt            _open, _lo, numt
//   _is_target                  _is_target, vertex -> task index
//   _InitSearch / _Expand       _InitSearch / _Expand
//   _FrontierCheck              _FrontierCheck
//   _UpdateFrontier             _UpdateFrontier
//   MSTHeuristic / _MST         MSTHeuristic / _MST
//   TaskDone()                  TaskDone(l)
//
// Three procedures cannot follow ALGO without changing what this planner
// returns; each is marked "differs from ALGO" where it happens:
//   1. ALGO checks and updates the frontier only when a label is popped. This
//      one also checks on generation, so an unpromising label is never pushed.
//   2. ALGO chains SERVE onto the move that arrives at a target. Here SERVE is
//      its own atomic action from a label already standing in the cell, because
//      it has to rotate and drive to the cell centre (ADR 0004).
//   3. ALGO discards an all-served label that cannot stay put. Here it is
//      expanded, so the robot can drive somewhere it is allowed to stop.
//
// It does not derive from HybridMLA and does not include it. The two are
// separate algorithms, as ALGO and the grid MLA are.
#include "hybrid_core.hpp"
#include <algorithm>
#include <unordered_map>
#include <vector>

namespace raplab {
namespace hybrid {

// TaskVec::is_subset's sense: is `a` a subset of `b`?
inline bool mask_is_subset(TaskMask a, TaskMask b) { return (a & b) == a; }

// ALGO::_LabelDom, ported line for line. Is `la` (weakly) dominating `lb`?
//   - strong: la strictly dominates lb
//   - weak:   la dominates lb, or la == lb
// `t` is the arrival time at a state, which is also what a hybrid label's `g`
// holds — every label the core generates sets g = t.
inline bool _LabelDom(const HNode &la, const HNode &lb, bool weak) {
  if (la.t == lb.t && la.mask == lb.mask)
    return weak;
  if (la.t <= lb.t)
    return mask_is_subset(lb.mask, la.mask);
  return false;
}

struct HybridHPPSIPP {
  // ALGO's L2K return type: the key a frontier is stored under.
  typedef uint64_t FKey;

  // ALGO's FrontierTree over hybrid labels: the labels surviving at one state,
  // as an antichain under _LabelDom. Kept as a flat vector rather than a tree
  // because a hybrid state holds a handful of labels, not enough for the
  // ordered scan FrontierTree uses to pay for itself.
  struct Frontier {
    std::vector<HNode> b_labels;

    // Is `newl` dominated by something already here? ALGO calls this with
    // weak = true only; see divergence 1 in this file's header.
    bool Check(const HNode &newl, bool weak) const {
      for (size_t i = 0; i < b_labels.size(); i++)
        if (_LabelDom(b_labels[i], newl, weak))
          return true;
      return false;
    }

    // Drop everything `l` dominates.
    void Filter(const HNode &l) {
      size_t w = 0;
      for (size_t i = 0; i < b_labels.size(); i++)
        if (!_LabelDom(l, b_labels[i], true))
          b_labels[w++] = b_labels[i];
      b_labels.resize(w);
    }

    void Add(const HNode &l) { b_labels.push_back(l); }
    void Update(const HNode &l) {
      Filter(l);
      Add(l);
    }
  };

  HybridCore core;

  // the frontiers, one per state — ALGO's b_alpha
  std::unordered_map<FKey, Frontier> b_alpha;
  // vertex -> the task sited there, ALGO's _is_target
  std::unordered_map<long, int> _is_target;
  // number of tasks, ALGO's numt
  int numt = 0;
  // every task serviced; ALGO gets this from TaskSet::is_all
  TaskMask all_tasks = 0;

  // grid distance in steps between each pair of tasks; INFT when unreachable.
  // ALGO recomputes these out of _dijks4Targets inside _MST; they are hoisted
  // here because _MST is called once per expansion.
  std::vector<std::vector<double> > task_dist;
  // mask -> the part of the heuristic that depends on the unserved set alone
  std::unordered_map<TaskMask, Cost> mst_memo;

  explicit HybridHPPSIPP(const Instance &instance) : core(instance) {
    numt = (int)core.inst.tasks.size();
    for (int i = 0; i < numt; i++)
      all_tasks |= (TaskMask)1 << i;
    for (int i = 0; i < numt; i++)
      _is_target[core.task_cell((size_t)i)] = i;
    task_dist.assign((size_t)numt, std::vector<double>((size_t)numt, (double)INFT));
    for (int i = 0; i < numt; i++)
      for (int j = 0; j < numt; j++) {
        long vj = core.task_cell((size_t)j);
        std::unordered_map<long, long>::const_iterator it = core.dist[(size_t)i].find(vj);
        if (it != core.dist[(size_t)i].end())
          task_dist[(size_t)i][(size_t)j] = (double)it->second;
      }
  }

  // -- state and dominance ---------------------------------------------------

  // With the mask out of the key (the ADR 0002 regression switch) every label
  // looks like it has serviced the same tasks, so subset dominance collapses to
  // one earliest-arrival label per state — the k-less key the ADR rejects.
  TaskMask keymask(TaskMask m) const { return core.mask_in_key ? m : 0; }

  // ALGO's L2K = sid << 32 | v: the safe interval and the vertex, and nothing
  // else. The task set is not in the key — it is in the label, and the frontier
  // compares it. Where the grid algorithm has a vertex this has a prune cell,
  // whose heading axis a grid algorithm has no counterpart for.
  FKey L2K(const HNode &l) {
    return core.prune_key(0, l.p, l.si.key);
  }

  // The label as the frontier compares it. _LabelDom reads `t` and `mask` and
  // nothing else, so those are the only two fields carried, with `keymask`
  // applied so nothing below has to know about the regression switch.
  HNode as_stored(const HNode &l) {
    HNode out;
    out.t = l.t;
    out.mask = keymask(l.mask);
    return out;
  }

  // ALGO's _FrontierCheck: is `l` dominated at its own state?
  //
  // differs from ALGO: called at two points, not one. On generation `weak` is
  // true, which is ALGO's call exactly. On pop it must be false, because by
  // then `l` has already been entered into the frontier by its own generation
  // and weak dominance would have it discard itself.
  bool _FrontierCheck(const HNode &l, bool weak) {
    std::unordered_map<FKey, Frontier>::const_iterator it = b_alpha.find(L2K(l));
    return it != b_alpha.end() && it->second.Check(as_stored(l), weak);
  }

  // ALGO's _UpdateFrontier: filter what `l` dominates, then add it.
  void _UpdateFrontier(const HNode &l) { b_alpha[L2K(l)].Update(as_stored(l)); }

  // ALGO's b_Label::TaskDone. Reads the label's real task set, not `keymask`'s
  // view of it: the regression switch hides progress from the frontier, never
  // from the goal test.
  bool TaskDone(const HNode &l) const { return popcount(l.mask) == numt; }

  // -- the search ------------------------------------------------------------
  //
  // ALGO::Search. Written out here rather than shared with the fixed-sequence
  // planner, so what happens to a label is readable without leaving this file.
  // The core supplies the expansion — `serve` and `drive` — and never calls
  // back into this file.

  PlanResult run() {
    PlanResult res;
    core.nodes.clear();
    b_alpha.clear();

    // ### init ###
    HybridCore::Queue _open = core.open_list();
    int lo_id = _InitSearch(res, _open);
    if (lo_id < 0)
      return res; // start_blocked / task_blocked, already named in res

    int best_partial = lo_id, goal = -1;

    // ### main search loop ###
    while (!_open.empty()) {
      // ## select label l, lowest f ##
      int lid = _open.top();
      _open.pop();
      // copied, because core.nodes may reallocate while generating successors
      HNode l = core.nodes[lid];

      if (TaskDone(l)) {
        // differs from ALGO: ALGO drops an all-served label that cannot stay
        // put (`if (_param.stay && l.tb != MOSIPP_MAX_TIME) continue;`). Here
        // it falls through and is expanded, so the robot can drive on to
        // somewhere it is allowed to stop.
        if (core.can_stop(l)) {
          goal = lid;
          res.terminal_cause = "goal_reached";
          res.success = true;
          break;
        }
      }

      // ## dominance check ##
      if (_FrontierCheck(l, false))
        continue;

      res.expanded++;
      if (res.expanded > core.prm.max_expansions) {
        res.terminal_cause = "expansion_limit";
        break;
      }

      // ## expand label l ##
      _Expand(l, lid, _open, res, best_partial);
    } // end while

    if (goal < 0 && res.terminal_cause.empty())
      res.terminal_cause = "open_exhausted";

    // ### post-process the results ###
    int tail = (goal >= 0) ? goal : best_partial;
    res.max_k = popcount(core.nodes[tail].mask);
    core.build_trajectory(tail, res);
    return res;
  }

  // ALGO::_InitSearch: build the initial label `_lo` and put it in _open.
  // Returns its id, or -1 with res.terminal_cause set if the instance refuses
  // to be planned at all.
  int _InitSearch(PlanResult &res, HybridCore::Queue &_open) {
    HNode _lo = core.root_label(res);
    if (_lo.cell < 0)
      return -1;
    _lo.h = MSTHeuristic(_lo);
    _UpdateFrontier(_lo);
    int id = core.new_node(_lo);
    res.generated = 1;
    _open.push(id);
    return id;
  }

  // ALGO::_Expand. Two kinds of successor, in this order:
  //
  //   SERVE   any unserved task whose cell the robot is standing in. This is
  //           where the visiting order comes from — the search branches on it
  //           here instead of being handed one.
  //   MOVE /  one motion primitive per control, and one successor per safe
  //   ROTATE  interval of the cell it lands in.
  //
  // differs from ALGO: ALGO builds the serving label l3 by chaining service
  // onto the move label l2 that arrives at the target. Here SERVE is atomic
  // and starts from a label already in the cell, because it must rotate and
  // drive to the cell centre first (ADR 0004).
  void _Expand(const HNode &l, int lid, HybridCore::Queue &_open, PlanResult &res,
               int &best_partial) {
    std::unordered_map<long, int>::const_iterator tgt = _is_target.find(l.cell);
    if (tgt != _is_target.end() && !(l.mask & ((TaskMask)1 << tgt->second))) {
      HNode l2;
      if (core.serve(l, lid, tgt->second, l2))
        _AddOpen(l2, _open, res, best_partial);
    }

    for (size_t ci = 0; ci < core.controls.size(); ci++) {
      std::vector<HNode> l2all = core.drive(l, lid, core.controls[ci]);
      for (size_t i = 0; i < l2all.size(); i++)
        _AddOpen(l2all[i], _open, res, best_partial);
    }
  }

  // One successor: score it, and add it to _open unless the frontier already
  // dominates it.
  //
  // differs from ALGO: ALGO pushes every generated label and only checks the
  // frontier on pop. Checking here as well keeps a label that is already beaten
  // out of _open entirely; `res.pruned` counts those.
  void _AddOpen(HNode &l2, HybridCore::Queue &_open, PlanResult &res,
                int &best_partial) {
    l2.h = MSTHeuristic(l2);
    if (_FrontierCheck(l2, true)) {
      res.pruned++;
      return;
    }
    _UpdateFrontier(l2);
    int id = core.new_node(l2);
    res.generated++;
    _open.push(id);
    if (core.better_partial(l2, core.nodes[best_partial]))
      best_partial = id;
  }

  // -- heuristic -------------------------------------------------------------

  // ALGO::MSTHeuristic: grid distance to the nearest unserved task, plus an MST
  // over the unserved tasks' pairwise grid distances, plus the service time
  // still owed — all converted to ticks. ALGO applies `_param.heurw` at the
  // call site; it is applied here so the rounding to whole ticks happens once.
  Cost MSTHeuristic(const HNode &l) {
    TaskMask tasks = all_tasks & ~l.mask;
    if (!tasks)
      return 0;
    Pose p = l.p;
    long v = core.cell_of(p);
    if (v < 0)
      return INFT;
    double nearest = (double)INFT;
    for (int j = 0; j < numt; j++) {
      if (!(tasks & ((TaskMask)1 << j)))
        continue;
      std::unordered_map<long, long>::const_iterator it = core.dist[(size_t)j].find(v);
      if (it != core.dist[(size_t)j].end())
        nearest = std::min(nearest, (double)it->second);
    }
    Cost rest = _MST(tasks);
    if (nearest >= (double)INFT || rest >= INFT)
      return INFT;
    double h = nearest * core.prm.ticks_per_grid_step() + (double)rest;
    if (h >= (double)INFT)
      return INFT;
    return (Cost)std::lround(h * core.prm.heurw);
  }

  // ALGO::_MST: minimum spanning tree over the unserved tasks, in ticks, plus
  // their service time. Prim over at most MAX_TASKS nodes, so the quadratic
  // scan is the whole algorithm. Memoized on the task set, which ALGO does not
  // need because it carries mstWeight on the label.
  Cost _MST(TaskMask tasks) {
    std::unordered_map<TaskMask, Cost>::const_iterator memo = mst_memo.find(tasks);
    if (memo != mst_memo.end())
      return memo->second;
    std::vector<int> idx;
    for (int j = 0; j < numt; j++)
      if (tasks & ((TaskMask)1 << j))
        idx.push_back(j);
    double total = 0;
    std::vector<bool> in(idx.size(), false);
    std::vector<double> best(idx.size(), (double)INFT);
    in[0] = true;
    for (size_t i = 1; i < idx.size(); i++)
      best[i] = task_dist[(size_t)idx[0]][(size_t)idx[i]];
    for (size_t added = 1; added < idx.size(); added++) {
      size_t pick = idx.size();
      for (size_t i = 0; i < idx.size(); i++)
        if (!in[i] && (pick == idx.size() || best[i] < best[pick]))
          pick = i;
      if (pick == idx.size() || best[pick] >= (double)INFT) {
        total = (double)INFT; // an unserved task is unreachable from the rest
        break;
      }
      in[pick] = true;
      total += best[pick];
      for (size_t i = 0; i < idx.size(); i++)
        if (!in[i])
          best[i] = std::min(best[i], task_dist[(size_t)idx[pick]][(size_t)idx[i]]);
    }
    Cost out = INFT;
    if (total < (double)INFT) {
      double t = total * core.prm.ticks_per_grid_step() +
                 (double)core.service_ticks * (double)idx.size();
      out = t >= (double)INFT ? INFT : (Cost)std::lround(t);
    }
    mst_memo[tasks] = out;
    return out;
  }
};

} // namespace hybrid
} // namespace raplab
