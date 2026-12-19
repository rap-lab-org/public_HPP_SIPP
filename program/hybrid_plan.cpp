// Driver: instance JSON in -> plan-dump JSON out.
//
//   hybrid_plan [--authored|--seq 1,2,3|--joint] [--margin M] [--sr S]
//               <instance.json> <plan.json>  plan one instance, dump the plan
//   hybrid_plan --metrics [--margin M] [--sr S] <instance.json>...
//                                             run a set, report the metrics
//
// `--margin` plans at another static clearance and `--sr` at another prune-cell
// size. Both are planner knobs: neither touches node_constraints,
// which are fixed once generated (ADR 0005).
//
// The visiting sequence is produced here, not authored: by default LKH over
// grid Dijkstra distances, `--authored` for the instance's own task order,
// `--seq` for one named on the command line, and `--joint` for none of them —
// HybridHPPSIPP discovers the order in the search. An instance's `feasible`
// declaration refers to its authored sequence, so metrics mode always runs
// authored order, and any run of another order is reported as `unknown` — it
// never counts against a feasibility declaration.
//
// Both modes end with the reported metrics — the known-feasible success rate
// and the grid-reference arrival ratio. They are numbers, not gates: the exit
// code is the validator's.
#include "hybrid_convert.hpp"
#include "hybrid_hpp_sipp.hpp"
#include "hybrid_io.hpp"
#include "hybrid_metrics.hpp"
#include "hybrid_mla.hpp"
#include "hybrid_sequence.hpp"
#include "hybrid_validate.hpp"
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

using namespace raplab::hybrid;

// "1,2,0" -> {1, 2, 0}. Anything unparsable comes back as an out-of-range
// index, which the permutation check below rejects with the instance in hand.
static std::vector<int> parse_seq(const std::string &s) {
  std::vector<int> out;
  std::istringstream in(s);
  std::string tok;
  while (std::getline(in, tok, ','))
    if (!tok.empty())
      out.push_back(std::atoi(tok.c_str()));
  return out;
}

static bool is_permutation_of(const std::vector<int> &seq, size_t n) {
  if (seq.size() != n)
    return false;
  std::vector<bool> seen(n, false);
  for (size_t i = 0; i < seq.size(); i++) {
    if (seq[i] < 0 || (size_t)seq[i] >= n || seen[(size_t)seq[i]])
      return false;
    seen[(size_t)seq[i]] = true;
  }
  return true;
}

// Returns the number of validator violations, or -1 if the instance could not
// be run at all. `seq`, when non-empty, is the visiting order to plan.
static int run_one(const std::string &path, const std::string &out, bool verbose,
                   bool authored, bool joint, const std::vector<int> &seq,
                   const double *margin, const double *sr, Metrics &m) {
  Instance inst;
  try {
    inst = load_instance(path);
  } catch (const std::exception &e) {
    std::fprintf(stderr, "%s\n", e.what());
    return -1;
  }
  // Before any search: the constraints the planner is about to read must cover
  // everything the instance's own trajectories imply (ADR 0005). Extras are
  // legal manual hazards; missing marks mean a stale bake. This judges the file
  // by the margin the file was baked at, which is why it runs before --margin
  // is applied: node_constraints are fixed once generated, so nothing at run
  // time re-derives them or asks whether they would hold at some other margin.
  std::vector<std::vector<long> > missing = missing_marks(inst);
  if (!missing.empty()) {
    std::fprintf(stderr, "%s\n", alignment_error(inst, missing).c_str());
    return -1;
  }
  // --margin is a planner knob. The constraints stay exactly as baked; the only
  // thing it moves is the margin term of static clearance, the planner-side
  // geometric test against the static map. The dump carries this instance, so
  // it records the value the plan was actually made under.
  if (margin)
    inst.params.margin = *margin;
  // --sr is the same kind of knob, one step further in: it moves only the
  // prune cell — the size at which two states count as the same for dominance
  // (ADR 0001). It is not the constraint grid and changes no safe interval.
  if (sr)
    inst.params.spatial_resolution = *sr;

  // Construction is where the instance's own configuration is checked — the
  // task count against the dominance key's mask width (ADR 0006), the service
  // tolerance against the cell — so its refusal is a structured failure of this
  // run, not a crash.
  // The planner always plans the task list it is given in order, so a produced
  // sequence is a reordered task list. Only the order changes; the instance
  // written into the plan dump stays the authored one, and the result's
  // `sequence` is mapped back to authored task indices so the dump is
  // self-describing and the validator can check service order against it.
  std::vector<int> identity;
  for (size_t i = 0; i < inst.tasks.size(); i++)
    identity.push_back((int)i);

  std::vector<int> order;
  if (joint) {
    order = identity; // the joint planner produces its own order
  } else if (!seq.empty()) {
    if (!is_permutation_of(seq, inst.tasks.size())) {
      std::fprintf(stderr,
                   "--seq must name each of the instance's %d task indices exactly once\n",
                   (int)inst.tasks.size());
      return -1;
    }
    order = seq;
  } else if (authored) {
    order = identity;
  } else {
    order = lkh_sequence(inst);
  }
  Instance planned = reorder_tasks(inst, order);

  PlanResult res;
  try {
    if (joint) {
      // the joint planner discovers the order, so it is handed the instance as
      // authored and `order` stays the identity that maps its result back
      HybridHPPSIPP planner(inst);
      res = planner.run();
    } else {
      HybridMLA planner(planned);
      res = planner.run();
    }
  } catch (const std::exception &e) {
    std::fprintf(stderr, "%s\n", e.what());
    return -1;
  }
  for (size_t i = 0; i < res.sequence.size(); i++)
    res.sequence[i] = order[(size_t)res.sequence[i]];

  if (!out.empty())
    dump_plan(out, inst, res);
  Violations bad = validate(inst, res);
  // The grid reference runs the tour the planner actually planned. The
  // `feasible` declaration does not survive reordering — it is a claim about
  // the authored sequence — so any other order is reported as `unknown` and
  // never counts towards the known-feasible success rate.
  Instance reported = planned;
  if (order != identity || (joint && res.sequence != identity))
    reported.feasible = "unknown";
  m.add(reported, res);

  if (verbose) {
    std::printf("instance     : %s (declared %s)\n", inst.name.c_str(), inst.feasible.c_str());
    std::printf("success      : %s\n", res.success ? "yes" : "no");
    std::printf("terminal     : %s\n", res.terminal_cause.c_str());
    std::printf("max_k        : %d / %d\n", res.max_k, (int)inst.tasks.size());
    std::printf("sequence     :");
    for (size_t i = 0; i < res.sequence.size(); i++)
      std::printf(" %d", res.sequence[i]);
    std::printf("\n");
    std::printf("end_tick      : %ld ticks (%.3f s)\n", res.end_tick,
                (double)res.end_tick / inst.params.ticks_per_second);
    std::printf("counters     : generated=%ld expanded=%ld pruned=%ld\n", res.generated,
                res.expanded, res.pruned);
    std::printf("violations   : %d\n", (int)bad.size());
    for (size_t i = 0; i < bad.size(); i++)
      std::printf("  - %s\n", bad[i].c_str());
  }
  return (int)bad.size();
}

int main(int argc, char **argv) {
  bool suite = false, authored = false, joint = false;
  std::vector<int> seq;
  double margin = 0;
  bool has_margin = false;
  double sr = 0;
  bool has_sr = false;
  std::vector<std::string> args;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--metrics")
      suite = true;
    else if (a == "--authored")
      authored = true;
    else if (a == "--joint")
      joint = true;
    else if (a == "--seq" && i + 1 < argc)
      seq = parse_seq(argv[++i]);
    else if (a == "--margin" && i + 1 < argc) {
      margin = std::atof(argv[++i]);
      has_margin = true;
    } else if (a == "--sr" && i + 1 < argc) {
      sr = std::atof(argv[++i]);
      has_sr = true;
    } else
      args.push_back(a);
  }
  const double *marginp = has_margin ? &margin : NULL;
  const double *srp = has_sr ? &sr : NULL;
  // metrics mode runs one order over a set — the authored one, which is what
  // the feasibility declarations are claims about — so neither a named order
  // nor a discovered one belongs in it.
  if ((suite ? args.empty() : args.size() < 2) || (suite && (!seq.empty() || joint))) {
    std::fprintf(stderr,
                 "usage: %s [--authored|--seq 1,2,0|--joint] [--margin M] "
                 "[--sr S] <instance.json> <plan.json>\n"
                 "       %s --metrics [--margin M] [--sr S] <instance.json>...\n"
                 "\n"
                 "  --margin    plan at this `margin` instead of the instance's.\n"
                 "              It moves static clearance only: node_constraints\n"
                 "              are fixed once generated and are read exactly as\n"
                 "              baked, whatever this says.\n"
                 "  --sr        plan at this `spatial_resolution` instead of the\n"
                 "              instance's: the prune cell's side in world units,\n"
                 "              e.g. 0.25. Lowering it splits cells, so it only\n"
                 "              weakens dominance, and it is what makes a motion\n"
                 "              primitive shorter than one constraint cell usable.\n"
                 "  --authored  plan the instance's own task order instead of the\n"
                 "              LKH order (metrics mode always uses it)\n"
                 "  --joint     plan with HybridHPPSIPP, which discovers the\n"
                 "              visiting order instead of being given one. Not\n"
                 "              available in metrics mode either.\n"
                 "  --seq       plan this order: the instance's task indices,\n"
                 "              comma-separated, each exactly once. Not available\n"
                 "              in metrics mode, which runs one order over a set.\n",
                 argv[0], argv[0]);
    return 2;
  }

  Metrics m;
  int violations = 0, failed = 0;
  if (suite) {
    // the success rate counts instances against their `feasible` declaration,
    // which is a claim about their authored sequence
    for (size_t i = 0; i < args.size(); i++) {
      int v = run_one(args[i], "", false, true, false, std::vector<int>(), marginp, srp, m);
      if (v < 0)
        failed++;
      else
        violations += v;
    }
  } else {
    int v = run_one(args[0], args[1], true, authored, joint, seq, marginp, srp, m);
    if (v < 0)
      return 2;
    violations = v;
  }
  std::printf("%s", m.report(suite).c_str());
  if (failed)
    return 2;
  return violations ? 1 : 0;
}
