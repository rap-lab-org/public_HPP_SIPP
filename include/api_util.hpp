#pragma once
#include "json/json.hpp"
#include <fstream>
#include <map>
#include <string>
#include <vector>
using namespace std;
using json = nlohmann::json;

namespace api {
enum Actions { MOVE, WAIT, SERVE, FINISH };
static const map<int, string> desc = {
    {MOVE, "MOVE"}, {WAIT, "WAIT"}, {SERVE, "SERVE"}, {FINISH, "FINISH"}};

struct State {
  // the workspace is a gridmap
  // row, col
  int r, c;
  double t; // time
  Actions a;
};

struct APIResult {
  vector<State> plan;
  vector<long> ordered_tasks; // the id of tasks in execution order
};

enum HeurType { LKH, MST, DP, CHF, ZERO };

struct AlgoParam {
  float heurw = 1.0;       // heuristic inflation
  bool stay = false;       // whether stay at the target location forever
  bool lazy_heur = true;   // whether use  frontier check
  bool fcheck = true;      // whether use  frontier check
  float timelimit = 100.0; // time limit in seconds
  HeurType htype = HeurType::MST;

  static HeurType str2type(string heur) {
    HeurType htype;
    if (heur == "LKH") {
      htype = HeurType::LKH;
    } else if (heur == "MST") {
      htype = HeurType::MST;
    } else if (heur == "DP") {
      htype = HeurType::DP;
    } else if (heur == "CHF") {
      htype = HeurType::CHF;
    } else if (heur == "ZERO") {
      htype = HeurType::ZERO;
    } else {
      throw runtime_error("unknown heuristic type");
    }
    return htype;
  }

  AlgoParam() {}
  AlgoParam(string paramfile) {

    ifstream fin(paramfile);
    json root = json::parse(fin);
    heurw = root["heurw"];
    stay = root["stay"];
    lazy_heur = root["lazy_heur"];
    fcheck = root["fcheck"];
    timelimit = root["timelimit"];
    htype = AlgoParam::str2type(root["heur"]);
  }
  AlgoParam(float _hw, bool _stay, bool _lazy, bool _fcheck, float tl,
            string heur)
      : heurw(_hw), stay(_stay), lazy_heur(_lazy), fcheck(_fcheck),
        timelimit(tl) {
    htype = AlgoParam::str2type(heur);
  }
};

} // namespace api
