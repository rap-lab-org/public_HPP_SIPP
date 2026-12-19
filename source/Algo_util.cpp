#include "Algo_util.hpp"
#include "json/json.hpp"
#include <algorithm>
#include <fstream>
#include <string>
using json = nlohmann::json;
namespace rzq {
namespace search {
bool b_Label::TaskDone() { return tasks.is_all_true(); };

std::ostream &operator<<(std::ostream &os, const ALGOResult &res) {
  os << "Targets:{";
  for (auto ii : res.targets) {
    os << ii << ",";
  }
  os << "}" << std::endl;
  os << "ALGO-Result:{success:" << int(res.success)
     << ", n_solutions:" << res.costs.size()
     << ", n_generated:" << res.n_generated << ", n_expanded:" << res.n_expanded
     << ", rt_initHeu:" << res.rt_initHeu << ", rt_search:" << res.rt_search
     << "; solutions:{";
  for (auto ii : res.paths) {
    os << ",id(" << ii.first << "),cost=" << res.costs.at(ii.first)
       << ",nodes{";
    for (auto k : ii.second) {
      os << k << ",";
    }
    os << "},time{";
    for (auto k : res.times.at(ii.first)) {
      os << k << ",";
    }
    os << "}";
  }
  os << "}}";
  os << std::endl;
  return os;
};

std::ostream &operator<<(std::ostream &os, const b_Label &l) {
  std::string s;
  s = "{id:" + std::to_string(l.id) + ",sid:" + std::to_string(l.sid) +
      ",v:" + std::to_string(l.v) + ",t:" + std::to_string(l.t) +
      ",tb:" + std::to_string(l.tb) + ",g:" + l.g.ToStr() +
      ",f:" + l.f.ToStr() + "}" + "tasks: " + l.tasks.str();
  os << s;
  return os;
};

void ALGOResult::writeRow(std::ostream &out) {
  // write the value of fields in a format like: "100,100,0.2,109,..."
  out << map << "," << inst << "," << n_generated << "," << n_expanded << ","
      << rt_initHeu << "," << rt_search << "," << rt_tot << "," << totalCost
      << "," << n_pruned << "," << n_heur << std::endl;
}

void ALGOResult::writeHeader(std::ostream &out) {
  out << "map,inst,n_gen,n_expd,rt_init,rt_search,rt_tot,cost,n_pruned,n_heur"
      << std::endl;
}

void load_and_parse_json(const std::string &file_name,
                         std::vector<DataEntry> &data_entries) {
  std::ifstream file(file_name);
  json root = json::parse(file);
  auto &data = root["data"];
  for (const auto &entry : data) {
    DataEntry data_entry;
    data_entry.source = entry["source"];
    auto &targetSet = entry["targetSet"];
    for (const auto &target : targetSet) {
      data_entry.targetSet.push_back(target);
      // std::cout << target << " ";
    }
    // std::cout << std::endl;

    const auto &nodeConstraints = entry["node_constraints"];
    for (auto it = nodeConstraints.begin(); it != nodeConstraints.end(); ++it) {
      long nodeId = std::stol(it.key()); // 节点ID
      for (auto tupleIt = it->begin(); tupleIt != it->end(); ++tupleIt) {
        long tl = tupleIt->front();
        long tr = tupleIt->back();
        for (long v = tl; v <= tr; v++) {
          data_entry.node_constraints.push_back({nodeId, v});
        }
      }
    }
    data_entries.push_back(data_entry);
  }
}
} // end namespace search
} // end namespace rzq
