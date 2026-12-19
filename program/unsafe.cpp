#include "Algo_util.hpp"
#include "CLI11.hpp"
#include "baselines/MLAstar.hpp"
#include "baselines/common.hpp"
#include "baselines/utils.hpp"
#include <fstream>
#include <string>

namespace baseline {

bool validate(const vector<STState> &path, SafeIntervalManager &sim, GRID *g) {
  for (const auto &v : path) {
    VID key = v.v;
    if (sim.cstrs.find(key) == sim.cstrs.end())
      continue;
    for (const auto &l : sim.cstrs.at(key)) {
      if (l.tl <= v.t && v.t < l.tr) {
        cerr << "Violate constraint at loc " << v.v << " (" << g->y(v.v) << ","
             << g->x(v.v) << "), time " << v.t << endl;
        return false;
      }
    }
  }
  return true;
}

void exec(const string &mapfile, const string &infile, const string &outfile) {

  auto t_tot_start = std::chrono::steady_clock::now();
  rzq::basic::GridkConn g(mapfile);
  std::vector<rzq::search::DataEntry> data_entries;
  rzq::search::load_and_parse_json(infile, data_entries);

  string mapname = get_filename(mapfile);
  string instname = get_filename(infile);

  Seq seq = Seq::TSP;
  for (int i = 0; i < data_entries.size(); i++) {
    std::vector<std::vector<long>> node_constraints =
        data_entries[i].node_constraints;
    map<int, int> target_id;
    for (int j = 0; j < data_entries[i].targetSet.size(); j++)
      target_id[data_entries[i].targetSet[j]] = j;
    std::vector<long> targets = data_entries[i].targetSet;
    long vo = data_entries[i].source;
    vector<STState> plan;
    auto res = execute_policy(&g, node_constraints, vo, targets, plan);
    res.map = mapname;
    res.inst = instname;
    res.writeRow(cout);
    if (res.status == Status::OK) {
      auto sim = SafeIntervalManager(node_constraints);
      assert(validate(plan, sim, &g));
    }
    ofstream fout(outfile);
    res.writeHeader(fout);
    res.writeRow(fout);
    write_plan(fout, g, targets, plan, target_id);
  }
}

} // namespace baseline

int main(int argc, char **argvs) {
  using namespace std;
  string mapfile, infile, outfile, seq = "tsp";

  CLI::App cli{""};
  cli.add_option("-m", mapfile, "mapfile")->required();
  cli.add_option("-i", infile, "instance file")->required();
  cli.add_option("-o", outfile, "output file")->required();
  cli.allow_extras();
  CLI11_PARSE(cli, argc, argvs);

  baseline::TLIMIT = 120;
  baseline::exec(mapfile, infile, outfile);
  return 0;
}
