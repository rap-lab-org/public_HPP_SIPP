#include "Algo.hpp"
#include "Algo_util.hpp"
#include "CLI11.hpp"
#include "api_util.hpp"
#include "baselines/common.hpp"
#include "json/json.hpp"
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <string>
using namespace std;

namespace api {

ostream &operator<<(ostream &os, const APIResult &res) {
  for (const auto &state : res.plan) {
    os << state.r << " " << state.c << " " << state.t << " "
       << desc.find(state.a)->second << endl;
  }
  return os;
}

void solve(const string &mapfile, const string &infile, const string &outfile,
           const AlgoParam &param) {
  auto t_tot_start = std::chrono::steady_clock::now();
  // APIResult API_res;
  // res.plan = {
  //     {1, 1, 0, WAIT},     // start at (1, 1) at time 0, wait
  //     {1, 1, 10, MOVE},    // wait for 10s, then move
  //     {2, 1, 11, SERVE},   // reach (2, 1), then execute task
  //     {2, 1, 12.5, MOVE},  // finish task, then move
  //     {2, 2, 13.5, SERVE}, // reach (2, 2), then execute task
  //     {2, 2, 15.5, FINISH} // finish task, all done
  // };
  // fout << res << endl;
  // fout.close();

  string mapname = baseline::get_filename(mapfile);
  string instname = baseline::get_filename(infile);

  rzq::basic::GridkConn g(mapfile);
  std::vector<std::vector<long>> edge_constraints = {};
  std::vector<rzq::search::DataEntry> data_entries;
  rzq::search::load_and_parse_json(infile, data_entries);
  for (int i = 0; i < data_entries.size(); i++) {
    std::vector<std::vector<long>> node_constraints =
        data_entries[i].node_constraints;
    std::vector<long> target = data_entries[i].targetSet;
    long vo = data_entries[i].source;
    rzq::search::ALGOResult res;
    api::APIResult api_res;
    rzq::search::RunALGOGrid(g, vo, node_constraints, edge_constraints, &res,
                             &api_res, target, param);
    auto t_tot_tend = std::chrono::steady_clock::now();
    res.rt_tot =
        std::chrono::duration<double>(t_tot_tend - t_tot_start).count();
    ofstream fout(outfile);

		res.map = mapname;
		res.inst = instname;
    res.writeHeader(fout);
    res.writeRow(fout);
    fout << api_res << endl;

		res.writeRow(cout);
  }
}
} // namespace api

int main(int argc, char **argvs) {
  CLI::App cli{""};
  string mapfile, infile, outfile, heur = "MST";
  double heurw = 1.0, tlimit = 120.0;
  bool lazy = true, stay = false, fcheck = true;
  cli.add_option("-m", mapfile, "mapfile")->required();
  cli.add_option("-i", infile, "instance file")->required();
  cli.add_option("-o", outfile, "output file")->required();
  cli.add_option("-w", heurw, "subopt bound");
  cli.add_option("-T,--timelimit", tlimit, "runtime limit");
  cli.add_option("-H,--heuristic", heur, "heuristic (MST,DP,CHF,ZERO)");
  cli.add_flag("--lazy,!--nolazy", lazy, "using lazy heuristic");
  cli.allow_extras();
  CLI11_PARSE(cli, argc, argvs);

  api::AlgoParam param(heurw, stay, lazy, fcheck, tlimit, heur);
  api::solve(mapfile, infile, outfile, param);
  return 0;
}
