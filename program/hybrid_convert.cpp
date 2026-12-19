// Offline converter: instance JSON in -> the same JSON with the marks derived
// from `dynobst` unioned into `node_constraints` (ADR 0005).
//
// The inflation radius is the caller's: `agent_radius` defaults to the
// instance's robot_radius (the final bake) and is passed explicitly when
// generating one obstacle's trajectory around the already-placed ones.
#include "hybrid_convert.hpp"
#include "hybrid_io.hpp"
#include <cstdio>
#include <cstdlib>

using namespace raplab::hybrid;

int main(int argc, char **argv) {
  if (argc < 3) {
    std::fprintf(stderr,
                 "usage: %s <in.json> <out.json> [agent_radius]\n"
                 "  agent_radius defaults to params.robot_radius; margin comes "
                 "from params.\n",
                 argv[0]);
    return 2;
  }
  Instance inst;
  try {
    inst = load_instance(argv[1]);
  } catch (const std::exception &e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 2;
  }
  double agent_radius =
      (argc > 3) ? std::atof(argv[3]) : inst.params.robot_radius;

  size_t before = inst.node_constraints.size();
  inst.node_constraints = bake_constraints(inst, agent_radius);

  std::ofstream out(argv[2]);
  if (!out) {
    std::fprintf(stderr, "cannot write %s\n", argv[2]);
    return 2;
  }
  out << nlohmann::json(inst).dump(1) << std::endl;
  std::fprintf(stderr, "%s: %d obstacle(s), agent_radius=%.3f margin=%.3f, "
                       "%d -> %d marks\n",
               inst.name.c_str(), (int)inst.dynobst.size(), agent_radius,
               inst.params.margin, (int)before,
               (int)inst.node_constraints.size());
  return 0;
}
