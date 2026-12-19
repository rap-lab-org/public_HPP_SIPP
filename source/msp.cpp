#include "msp.hpp"

namespace rzq {
namespace search {

MinimumSpanningTreeHeuristic::MinimumSpanningTreeHeuristic() : _grid(nullptr) {}

MinimumSpanningTreeHeuristic::~MinimumSpanningTreeHeuristic() {}

void MinimumSpanningTreeHeuristic::SetGraphPtr(rzq::basic::GridkConn *g) {
  _grid = g;
}

long CalculateMSTWithPrim(
    const std::vector<long> &unfinishedTargets,
    const std::unordered_map<long, std::unordered_map<long, long>>
        &allDistMaps) {
  if (unfinishedTargets.size() == 0) {
    return 0;
  }
  /*
   * MST heuristic for TSP, where the agent starts from `l.v` and visits all
   * vertices in `unfinishedTargets` Procedures: Step 1. Compute MST for
   * `unfinishedTargets`; Step 2. Connect `l.v` to the MST by using the minimum
   * edge;
   * */
  std::set<long> inMST;
  std::unordered_map<long, long> parentMap;
  std::priority_queue<std::pair<long, long>, std::vector<std::pair<long, long>>,
                      std::greater<std::pair<long, long>>>
      pq;

  // Step 1
  pq.push({0, unfinishedTargets.front()});
  long totalWeight = 0;
  while (!pq.empty() && inMST.size() < unfinishedTargets.size()) {
    auto c = pq.top();
    auto cost = c.first;
    auto u = c.second;
    pq.pop();

    if (inMST.insert(u).second) {
      totalWeight += cost;
      for (long target : unfinishedTargets) {
        if (inMST.find(target) == inMST.end()) {
          long weightToTarget =
              (allDistMaps.find(target) != allDistMaps.end() &&
               allDistMaps.at(target).find(u) != allDistMaps.at(target).end())
                  ? allDistMaps.at(target).at(u)
                  : std::numeric_limits<long>::max();
          pq.push({weightToTarget, target});
          parentMap[target] = u;
        }
      }
    }
  }
  return totalWeight;
}

long MinimumSpanningTreeHeuristic::GetCost(long u, std::vector<long> b_vec) {
  std::string str = b2str(b_vec);
  auto it = _u2h[str].find(u);
  return it != _u2h[str].end() ? it->second : std::numeric_limits<long>::max();
}

std::unordered_map<long, long>
MinimumSpanningTreeHeuristic::GetHeuristicMap(std::vector<long> b_vec) {
  std::string str = b2str(b_vec);
  return _u2h[str];
}

std::string b2str(const std::vector<long> &b_vec) {
  std::string str;
  for (long i : b_vec) {
    str += static_cast<char>(i);
  }
  return str;
}

} // namespace search
} // namespace rzq
