#pragma once
// Independent trajectory validator. It re-derives the trajectory from the
// claimed controls and reads the instance directly, never the planner's search
// structures — a plan must not be certified by the same approximations that
// produced it.
//
// It checks static-map safety, dynamics replay, sequence-ordered servicing at
// speed 0, and two layers of obstacle safety. The decisive one is continuous:
// the plan is replayed against the `dynobst` trajectories themselves, which is
// the backstop ADR 0003 calls for against holes in the grid approximation. On
// top of it sits a literal reading of `node_constraints` — the only gate a
// manual-only instance has, and one that reaches the `ncs` input without going
// through SafeIntervalManager or the planner's interval arithmetic, which is
// where the interval bugs live.
#include "hybrid_core.hpp"
#include <sstream>
#include <string>
#include <vector>

namespace raplab {
namespace hybrid {

typedef std::vector<std::string> Violations;

inline Violations validate(const Instance &inst, const PlanResult &res) {
  Violations bad;
  const Params &prm = inst.params;
  const std::vector<TickState> &tr = res.trajectory;
  const double eps = 1e-6;
  const Time service_ticks = prm.service_time();
  int nrow = (int)inst.map.size();
  int ncol = nrow ? (int)inst.map[0].size() : 0;

  if (tr.empty()) {
    bad.push_back("trajectory is empty");
    return bad;
  }

  std::ostringstream os;
  if (std::fabs(tr[0].x - inst.start.x) > eps ||
      std::fabs(tr[0].y - inst.start.y) > eps ||
      std::fabs(angle_diff(tr[0].theta, inst.start.theta)) > eps) {
    bad.push_back("trajectory does not begin at the instance start pose");
  }

  for (size_t i = 0; i < tr.size(); i++) {
    const TickState &s = tr[i];
    // one entry per tick, contiguous
    if (s.t != tr[0].t + (Time)i) {
      os.str("");
      os << "tick " << s.t << " at index " << i << ": trajectory is not one entry per tick";
      bad.push_back(os.str());
      break;
    }
    // action / control agreement
    bool zero = (s.v == 0.0 && s.w == 0.0);
    if ((s.action == WAIT || s.action == SERVE) && !zero) {
      os.str("");
      os << "tick " << s.t << ": " << action_name(s.action) << " with non-zero control";
      bad.push_back(os.str());
    }
    if (s.action == ROTATE && (s.v != 0.0 || s.w == 0.0)) {
      os.str("");
      os << "tick " << s.t << ": ROTATE is not an in-place turn";
      bad.push_back(os.str());
    }
    if (s.action == MOVE && s.v <= 0.0) {
      os.str("");
      os << "tick " << s.t << ": MOVE at zero speed";
      bad.push_back(os.str());
    }
    if (std::fabs(s.v) > prm.v_max + eps || std::fabs(s.w) > prm.w_max() + eps) {
      os.str("");
      os << "tick " << s.t << ": control outside the declared limits";
      bad.push_back(os.str());
    }
  }

  // static clearance (ADR 0003 amendment 1): the reference point must stay
  // further than robot_radius + margin from every blocked cell and from the
  // region outside the map, over the swept chord between consecutive ticks
  // rather than at the samples. This mirrors the planner's predicate — both read the same
  // unmoving map, so there is nothing to be independent of, and what it catches
  // is a trajectory built wrong rather than a hole in an approximation.
  const double clear = prm.clearance();
  for (size_t i = 0; i < tr.size(); i++) {
    size_t j = (i + 1 < tr.size()) ? i + 1 : i;
    if (seg_clear(inst.map, prm.cell_size, clear, tr[i].x, tr[i].y, tr[j].x, tr[j].y))
      continue;
    os.str("");
    os << "tick " << tr[i].t << ": the reference point's swept path comes within " << clear
       << " of a blocked cell or the map edge, between (" << tr[i].x << ","
       << tr[i].y << ") and (" << tr[j].x << "," << tr[j].y << ")";
    bad.push_back(os.str());
  }

  // dynamics replay: every state must follow from the previous one under RK4
  for (size_t i = 0; i + 1 < tr.size(); i++) {
    Pose p;
    p.x = tr[i].x;
    p.y = tr[i].y;
    p.theta = tr[i].theta;
    Control u;
    u.v = tr[i].v;
    u.w = tr[i].w;
    Pose q = rk4_step(p, u, prm.dt());
    if (std::fabs(q.x - tr[i + 1].x) > 1e-9 || std::fabs(q.y - tr[i + 1].y) > 1e-9 ||
        std::fabs(angle_diff(q.theta, tr[i + 1].theta)) > 1e-9) {
      os.str("");
      os << "tick " << tr[i].t << ": state does not follow from the claimed control";
      bad.push_back(os.str());
    }
  }

  // sequence-ordered servicing: contiguous runs of SERVE, each exactly
  // service_time ticks, held at one pose at speed 0 inside the task's cell. The
  // task a run belongs to is the one the result's own `sequence` names — the
  // instance's task order is not assumed, so a plan whose order was discovered
  // rather than given can be validated the same way.
  int served = 0;
  std::vector<bool> seen((size_t)inst.tasks.size(), false);
  for (size_t i = 0; i < tr.size();) {
    if (tr[i].action != SERVE) {
      i++;
      continue;
    }
    size_t j = i;
    while (j < tr.size() && tr[j].action == SERVE)
      j++;
    Time len = (Time)(j - i);
    if (served >= (int)inst.tasks.size()) {
      bad.push_back("more service runs than tasks");
      break;
    }
    if (served >= (int)res.sequence.size()) {
      os.str("");
      os << "service run " << served << " has no entry in the reported sequence";
      bad.push_back(os.str());
      break;
    }
    int task = res.sequence[(size_t)served];
    if (task < 0 || task >= (int)inst.tasks.size()) {
      os.str("");
      os << "reported sequence entry " << served << " is not a task index: " << task;
      bad.push_back(os.str());
      break;
    }
    if (seen[(size_t)task]) {
      os.str("");
      os << "task " << task << " appears twice in the reported sequence";
      bad.push_back(os.str());
    }
    seen[(size_t)task] = true;
    if (len != service_ticks) {
      os.str("");
      os << "task " << task << ": service run is " << len << " ticks, expected " << service_ticks;
      bad.push_back(os.str());
    }
    for (size_t m = i; m < j; m++) {
      if (std::fabs(tr[m].x - tr[i].x) > eps || std::fabs(tr[m].y - tr[i].y) > eps) {
        os.str("");
        os << "task " << task << ": robot moved during service";
        bad.push_back(os.str());
        break;
      }
    }
    int r = (int)cell_index(tr[i].y, prm.cell_size);
    int c = (int)cell_index(tr[i].x, prm.cell_size);
    if (r != inst.tasks[(size_t)task][0] || c != inst.tasks[(size_t)task][1]) {
      os.str("");
      os << "service run " << served << " is at cell (" << r << "," << c
         << ") but the reported sequence puts task " << task << " there, at ("
         << inst.tasks[(size_t)task][0] << "," << inst.tasks[(size_t)task][1] << ")";
      bad.push_back(os.str());
    }
    // the held pose is the task cell's centre within service_tolerance, which
    // is what keeps the footprint inside the cell (ADR 0004)
    double cx = (inst.tasks[(size_t)task][1] + 0.5) * prm.cell_size;
    double cy = (inst.tasks[(size_t)task][0] + 0.5) * prm.cell_size;
    double dev = std::sqrt((tr[i].x - cx) * (tr[i].x - cx) + (tr[i].y - cy) * (tr[i].y - cy));
    if (dev > prm.service_tolerance() + eps) {
      os.str("");
      os << "task " << task << ": serviced at (" << tr[i].x << "," << tr[i].y << "), "
         << dev << " from the cell centre, tolerance " << prm.service_tolerance();
      bad.push_back(os.str());
    }
    if (tr[i].k != served) {
      os.str("");
      os << "task " << task << ": sequence position is " << tr[i].k << " during service run "
         << served;
      bad.push_back(os.str());
    }
    if (j < tr.size() && tr[j].k != served + 1) {
      os.str("");
      os << "task " << task << ": sequence position did not advance after service";
      bad.push_back(os.str());
    }
    served++;
    i = j;
  }
  if ((int)res.sequence.size() != served) {
    os.str("");
    os << "result reports a sequence of " << res.sequence.size()
       << " tasks but the trajectory services " << served;
    bad.push_back(os.str());
  }
  if (served != res.max_k) {
    os.str("");
    os << "result reports max_k=" << res.max_k << " but the trajectory services " << served
       << " tasks";
    bad.push_back(os.str());
  }
  if (res.success && served != (int)inst.tasks.size())
    bad.push_back("result reports success but not every task is serviced");

  // k is monotone non-decreasing and only steps at a service boundary
  for (size_t i = 0; i + 1 < tr.size(); i++) {
    if (tr[i + 1].k == tr[i].k)
      continue;
    if (tr[i + 1].k != tr[i].k + 1 || tr[i].action != SERVE) {
      os.str("");
      os << "tick " << tr[i].t << ": sequence position changed outside a service run";
      bad.push_back(os.str());
    }
  }

  // continuous-motion layer (ADR 0005): replay against the obstacle
  // trajectories themselves, not the grid constraints they were baked into, so
  // a plan is never certified by the approximations that produced it. The final
  // state is held forever, which is more than the marks can express.
  //
  // remark: sampled at tick boundaries, as the spec asks, so it would miss a
  // pair passing through each other inside one tick. Both move at most
  // v_max * dt = one tenth of a cell per tick here; swap the point distance for
  // a segment-to-segment one if an instance ever moves an obstacle faster than
  // the robot's own step.
  for (size_t o = 0; o < inst.dynobst.size(); o++) {
    const Obstacle &ob = inst.dynobst[o];
    if (ob.states.empty())
      continue;
    double clearance = prm.robot_radius + ob.radius;
    for (size_t i = 0; i < tr.size(); i++) {
      size_t idx = tr[i].t < 0 ? 0 : (size_t)tr[i].t;
      if (idx >= ob.states.size())
        idx = ob.states.size() - 1;
      const Vec2 &c = ob.states[idx];
      double d = std::sqrt((tr[i].x - c.x) * (tr[i].x - c.x) +
                           (tr[i].y - c.y) * (tr[i].y - c.y));
      if (d <= clearance + eps) {
        os.str("");
        os << "tick " << tr[i].t << ": obstacle " << o << " at (" << c.x << ","
           << c.y << ") is " << d << " from the robot, needs more than "
           << clearance;
        bad.push_back(os.str());
      }
    }
  }

  // dynamic-obstacle constraints: the authored `ncs` cells must be free at the
  // ticks the robot occupies them. Kept as the only gate for manual-only
  // instances, which have no trajectory to replay against.
  if (!inst.node_constraints.empty()) {
    for (size_t i = 0; i < tr.size(); i++) {
      int r = (int)cell_index(tr[i].y, prm.cell_size);
      int c = (int)cell_index(tr[i].x, prm.cell_size);
      if (r < 0 || r >= nrow || c < 0 || c >= ncol)
        continue;
      long v = cell_vid(r, c, ncol);
      for (size_t m = 0; m < inst.node_constraints.size(); m++) {
        if (inst.node_constraints[m][0] == v && inst.node_constraints[m][1] == tr[i].t) {
          os.str("");
          os << "tick " << tr[i].t << ": cell (" << r << "," << c << ") is under constraint";
          bad.push_back(os.str());
        }
      }
    }
  }

  return bad;
}

} // namespace hybrid
} // namespace raplab
