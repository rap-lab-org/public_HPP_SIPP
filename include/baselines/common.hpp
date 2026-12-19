#pragma once
#include "SIPP.hpp"
#include "dijkstra.hpp"
#include "graph.hpp"
#include <vector>

namespace baseline {
using namespace std;
using GRID = rzq::basic::GridkConn;
using Time = long;
using Cost = long;
using VID = long;
using ID = int;
using CSTR = vector<vector<long>>;
using SIPP = raplab::search::SIPP;
using DistTable = unordered_map<VID, unordered_map<VID, Cost>>;
using Dijkstra = rzq::search::DijkstraScan;
const Time INFT = numeric_limits<Time>::max() / 2;
struct STState {
  VID v;
  Time t;
  int i; // towards the i-th target of the sequence
};

inline std::string get_filename(std::string path) {
  auto pos = path.find_last_of("/");
  if (pos == std::string::npos) {
    return "";
  } else
    return path.substr(pos + 1, path.length());
}

inline std::string get_dir(std::string path) {
  auto pos = path.find_last_of("/");
  if (pos == std::string::npos) {
    return "";
  } else
    return path.substr(0, pos);
}

inline std::string remove_suffix(std::string str, std::string suf) {
  return str.substr(0, str.length() - suf.length());
}

} // namespace baseline
