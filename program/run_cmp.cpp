#include "Algo_util.hpp"
#include "baselines/common.hpp"
// #include "baselines/MLAstar.hpp"
#include "CLI11.hpp"
#include "baselines/utils.hpp"
#include <fstream>
#include <string>

namespace baseline {
void solve(const string &mapfile, const string &infile, const string &outfile,
           const string &algo, int hw) {

  auto t_tot_start = std::chrono::steady_clock::now();
  rzq::basic::GridkConn g(mapfile);
  std::vector<rzq::search::DataEntry> data_entries;
  rzq::search::load_and_parse_json(infile, data_entries);

  string mapname = get_filename(mapfile);
  string instname = get_filename(infile);

  Seq seq;
  if (algo == "tsp")
    seq = Seq::TSP;
  else if (algo == "greedy")
    seq = Seq::GREEDY;
  else {
    assert(false);
    cerr << "Unknow cateory: " << algo << " not in [tsp, greedy]" << endl;
  }

  for (int i = 0; i < data_entries.size(); i++) {
    std::vector<std::vector<long>> node_constraints =
        data_entries[i].node_constraints;
    map<int, int> target_id;
    for (int j = 0; j < data_entries[i].targetSet.size(); j++)
      target_id[data_entries[i].targetSet[j]] = j;
    std::vector<long> targets = data_entries[i].targetSet;
    long vo = data_entries[i].source;
    vector<STState> plan;
    auto res = run_fix_seq(&g, node_constraints, vo, targets, seq, plan, hw);
    res.map = mapname;
    res.inst = instname;
    res.writeRow(cout);
    if (res.status != Status::OK) {
      continue;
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
  int hw = 1;

  CLI::App cli{""};
  cli.add_option("-m", mapfile, "mapfile")->required();
  cli.add_option("-i", infile, "instance file")->required();
  cli.add_option("-o", outfile, "output file")->required();
  cli.add_option("-s", seq, "sequence strategy (tsp,greedy)");
  cli.add_option("-w", hw, "heuristic inflation factor");
  cli.allow_extras();
  CLI11_PARSE(cli, argc, argvs);

  baseline::TLIMIT = 120;
  baseline::solve(mapfile, infile, outfile, seq, hw);
  return 0;
}
