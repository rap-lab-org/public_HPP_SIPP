#pragma once
// The plan-dump schema: the only contract between the C++ planner and any
// downstream consumer (the Skia visualiser included).
#include "hybrid_core.hpp"
#include "json/json.hpp"
#include <fstream>
#include <stdexcept>

namespace raplab {
namespace hybrid {

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Pose, x, y, theta)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Control, v, w)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(
    Params, ticks_per_second, cell_size, v_max, turn_radius_cells, n_omega,
    primitive_seconds, service_seconds, robot_radius, rotation_tier, n_theta,
    spatial_resolution, heurw, stay, max_expansions, margin, start_tick)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Vec2, x, y)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Obstacle, radius, states)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Instance, name, feasible, map,
                                                start, tasks, dynobst,
                                                node_constraints, params)

inline void to_json(nlohmann::json &j, const TickState &s) {
  j = nlohmann::json{{"t", s.t},   {"x", s.x},
                     {"y", s.y},   {"theta", s.theta},
                     {"k", s.k},   {"action", action_name(s.action)},
                     {"v", s.v},   {"w", s.w}};
}

inline void from_json(const nlohmann::json &j, TickState &s) {
  j.at("t").get_to(s.t);
  j.at("x").get_to(s.x);
  j.at("y").get_to(s.y);
  j.at("theta").get_to(s.theta);
  j.at("k").get_to(s.k);
  s.action = action_from_name(j.at("action").get<std::string>());
  j.at("v").get_to(s.v);
  j.at("w").get_to(s.w);
}

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(PlanResult, success, max_k,
                                                terminal_cause, end_tick,
                                                sequence, task_arrival,
                                                trajectory, generated, expanded,
                                                pruned)

// A plan dump carries the instance it was produced from, so a consumer needs
// this one file and nothing else.
inline nlohmann::json plan_to_json(const Instance &inst, const PlanResult &res) {
  nlohmann::json j;
  j["schema"] = "hybrid-sipp-plan/1";
  j["instance"] = inst;
  j["result"] = res;
  return j;
}

inline void plan_from_json(const nlohmann::json &j, Instance &inst, PlanResult &res) {
  inst = j.at("instance").get<Instance>();
  res = j.at("result").get<PlanResult>();
}

inline Instance load_instance(const std::string &path) {
  std::ifstream in(path.c_str());
  if (!in)
    throw std::runtime_error("cannot open instance file: " + path);
  nlohmann::json j;
  in >> j;
  return j.get<Instance>();
}

inline void dump_plan(const std::string &path, const Instance &inst,
                      const PlanResult &res) {
  std::ofstream out(path.c_str());
  if (!out)
    throw std::runtime_error("cannot write plan file: " + path);
  out << plan_to_json(inst, res).dump(2) << std::endl;
}

} // namespace hybrid
} // namespace raplab
