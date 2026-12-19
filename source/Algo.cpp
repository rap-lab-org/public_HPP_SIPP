#include "Algo.hpp"
#include "Algo_util.hpp"
#include "LKHmain.hpp"
#include "SIPP.hpp"
#include "api_util.hpp"
#include "christofide.hpp"
#include "dijkstra.hpp"
#include "gb_string.h"
#include "graph.hpp"
#include "msp.hpp"
#include "taskset.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace rzq {
namespace search {

///////////////////////////////////////////////////////
/// FrontierLinear
FrontierLinear::FrontierLinear() { return; };

FrontierLinear::~FrontierLinear() { return; };

bool FrontierLinear::Check(const b_Label &newl) {
  for (const auto &iter : b_labels) {
    // is iter.second weakly dom newl
    if (_LabelDom(iter.second, newl, true))
      return true;
  }
  return false;
}

void FrontierLinear::Update(b_Label &l) {
  Filter(l);
  Add(l);
  return;
};

void FrontierLinear::Add(const b_Label &l) {
  this->b_labels[l.id] = l;
  return;
};

void FrontierLinear::Filter(b_Label &l) {
  unordered_set<long> deletedKeys;
  for (const auto &iter : b_labels) {
    // if l strongly dom iter.second
    if (_LabelDom(l, iter.second, false)) {
      // newLabels.erase(iter.first);
      deletedKeys.insert(iter.first);
    }
  }
  for (auto k : deletedKeys)
    b_labels.erase(k);
  return;
};

///////////////////////////////////////////////////////
/// FrontierTree

FrontierTree::FrontierTree() { return; };

FrontierTree::~FrontierTree() { return; };

bool FrontierTree::Check(const b_Label &newl) {
  if (b_labels.empty())
    return false;
  auto key = make_pair(newl.t + 1, -1);
  // any labels from it_ub cannot dominate newl
  auto it_ub = b_labels.upper_bound(key);
  for (auto it = b_labels.begin(); it != it_ub; ++it) {
    if (_LabelDom(it->second, newl, true))
      return true;
  }

  // Verify postcondition debug only
  if (DEBUG_FCHECK) {
    for (auto it = it_ub; it != b_labels.end(); ++it) {
      assert(_LabelDom(it->second, newl, true) == false);
    }
  }
  return false;
}

void FrontierTree::Update(b_Label &l) {
  Filter(l);
  Add(l);
  return;
};

void FrontierTree::Add(const b_Label &l) {
  // this->b_labels[l.id] = l;
  auto key = make_pair(l.t, l.id);
  b_labels[key] = l;
  return;
};

void FrontierTree::Filter(b_Label &l) {
  vector<Key> deleted;
  deleted.reserve(1 << 5);
  auto key = make_pair(l.t, -1);
  // every label before &it cannot be filtered
  auto it = b_labels.lower_bound(key);

  // Verify precondion, dbg only
  if (DEBUG_FCHECK) {
    for (auto it0 = b_labels.begin(); it0 != it; ++it0) {
      assert(_LabelDom(l, it0->second, false) == false);
    }
  }

  while (it != b_labels.end()) {
    // if l is strongly dominate it->second
    if (_LabelDom(l, it->second, false)) {
      deleted.push_back(it->first);
    }
    ++it;
  }
  for (const auto &key : deleted)
    b_labels.erase(key);
  // for (const auto &iter : b_labels) {
  //   // if l strongly dom iter.second
  //   if (_LabelDom(l, iter.second, false)) {
  //     // newLabels.erase(iter.first);
  //     deletedKeys.insert(iter.first);
  //   }
  // }
  // for (auto k : deletedKeys)
  //   b_labels.erase(k);
  // return;
};

///////////////////////////////////////////////////////

bool _LabelDom(const b_Label &la, const b_Label &lb, bool weak) {
  // assert (false);
  // is la (weak)dom lb?
  // - strong: la strictly dom lb
  // - weak dom: la dom lb or la == lb
  if (la.t == lb.t && la.tasks == lb.tasks) {
    // la == lb, depends on whether it is a "weak dominance"
    return weak;
  }
  if (la.t <= lb.t) {
    return lb.tasks.is_subset(la.tasks);
  }
  return false;
}

/////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////

ALGO::ALGO(const vector<vector<long>> &ncs) : si_mgr(ncs) {};

ALGO::~ALGO() {};

void ALGO::SetGraphPtr(basic::GridkConn *g) {
  _graph = g;
  // _sss.SetGraphPtr(g);
};

bool ALGO::FindSafeItv(long nid, long t, long *ta, long *tb, long *skey) {
  auto intvs = si_mgr.find_safe_intvs(nid, t, t + 1);
  for (auto &intv : intvs)
    if (intv.is_overlapped(t, t + 1)) {
      *ta = intv.tl;
      *tb = intv.tr - 1;
      *skey = intv.key;
      return true;
    }
  return false;
}

std::vector<b_Label> ALGO::GetSuccBLabels(const b_Label &cur, long nxt) {
  if (DEBUG_MOSIPP >= 3) {
    std::cout << "[DEBUG] >>>>>>> SIPPStateSpace::_GetSuccItv with input "
              << cur.v << ", " << nxt << ", " << cur.t << ", " << cur.tb
              << std::endl;
  }
  std::vector<b_Label> out;
  std::vector<long> tas, tbs;
  auto w = _graph->GetCost(cur.v, nxt)[0];
  long tl = cur.t + w, tr = cur.tb + w;
  auto intvs = si_mgr.find_safe_intvs(nxt, tl, tr + 1);
  for (auto &intv : intvs)
    if (intv.is_overlapped(tl, tr + 1)) {
      long nxt_t = max(intv.tl, tl);
      assert(nxt_t <= intv.tr - 1);
      out.emplace_back(-1, intv.key, nxt, basic::CostVector(),
                       basic::CostVector(), nxt_t, intv.tr - 1, cur.tasks);
    }
  return out;
};

string ALGO::writeLKHparam(const DistMap &allDistMaps, const long cur,
                           TaskSet &b_vec) {
  std::stringstream buffer;
  // cur: 0
  // dummy: 1
  // unvisited targets: 2..
  static const long LKHInf = 99999;
  // 1. allcoate memory:
  //  cur vertex: 0, dummy vertex: 1, targets: [2..t+1]
  _lkhmatrix.clear();
  _lkhmatrix.resize(numt + 2);
  for (int i = 0; i < numt + 2; i++)
    _lkhmatrix[i].resize(numt + 2);
  // 2. prefill values:
  //  - dummy to cur is 0
  _lkhmatrix[1][0] = 0;
  //  - dummy to others are inf
  for (int i = 1; i < numt + 2; i++) {
    _lkhmatrix[1][i] = LKHInf;
  }
  //  - cur to dummy is inf
  _lkhmatrix[0][1] = LKHInf;
  //  - other to dummy are 0
  for (int i = 2; i < numt + 2; i++) {
    _lkhmatrix[i][1] = 0;
  }
  _lkhtargets.clear();
  // preconditon ( in function initLKHHeu):
  // 1. cur to dummy is inf
  // 2. dummy to cur is 0
  // 3. dummy to others are inf
  // 4. others to dummy are 0
  int tid = 2;
  for (int i = 0; i < _target.size(); i++)
    if (b_vec.get(i) == false) {
      // cur to targets
      _lkhmatrix[0][tid] = allDistMaps.at(_target[i]).at(cur);
      // target to cur
      _lkhmatrix[tid][0] = allDistMaps.at(_target[i]).at(cur);
      _lkhtargets.push_back(_target[i]);
      ++tid;
    }
  int dimension = tid;
  for (int i = 2; i < dimension; i++) {
    for (int j = 2; j < dimension; j++) {
      if (j == i)
        _lkhmatrix[i][j] = 0;
      else {
        _lkhmatrix[i][j] =
            allDistMaps.at(_lkhtargets[i - 2]).at(_lkhtargets[j - 2]);
      }
    }
  }
  // write file
  buffer << "NAME : test_tsp_file\n";
  buffer << "COMMENT : file for LKH test\n";
  buffer << "TYPE : ATSP\n";

  // Determining the dimension
  // +2 means adding current node and dummy node.

  buffer << "DIMENSION : " << dimension << "\n";
  buffer << "EDGE_WEIGHT_TYPE : EXPLICIT\n";
  buffer << "EDGE_WEIGHT_FORMAT : FULL_MATRIX\n";
  buffer << "EDGE_WEIGHT_SECTION\n";
  // Writing the distance matrix
  for (int i = 0; i < dimension; ++i) {
    for (int j = 0; j < dimension; ++j) {
      buffer << _lkhmatrix[i][j] << " ";
    }
    buffer << "\n";
  }
  return buffer.str();
}

bool ALGO::writeTSPFile(const DistMap &allDistMaps, const long cur,
                        TaskSet &b_vec, const std::string &filename) {
  std::ofstream outfile(filename);
  if (!outfile.is_open()) {
    std::cerr << "Error: Could not open the file!" << std::endl;
    return false;
  }

  // cur: 0
  // dummy: 1
  // unvisited targets: 2..
  static const long LKHInf = 99999;
  // 1. allcoate memory:
  //  cur vertex: 0, dummy vertex: 1, targets: [2..t+1]
  _lkhmatrix.clear();
  _lkhmatrix.resize(numt + 2);
  for (int i = 0; i < numt + 2; i++)
    _lkhmatrix[i].resize(numt + 2);
  // 2. prefill values:
  //  - dummy to cur is 0
  _lkhmatrix[1][0] = 0;
  //  - dummy to others are inf
  for (int i = 1; i < numt + 2; i++) {
    _lkhmatrix[1][i] = LKHInf;
  }
  //  - cur to dummy is inf
  _lkhmatrix[0][1] = LKHInf;
  //  - other to dummy are 0
  for (int i = 2; i < numt + 2; i++) {
    _lkhmatrix[i][1] = 0;
  }
  _lkhtargets.clear();
  // preconditon ( in function initLKHHeu):
  // 1. cur to dummy is inf
  // 2. dummy to cur is 0
  // 3. dummy to others are inf
  // 4. others to dummy are 0
  int tid = 2;
  for (int i = 0; i < _target.size(); i++)
    if (b_vec.get(i) == false) {
      // cur to targets
      _lkhmatrix[0][tid] = allDistMaps.at(_target[i]).at(cur);
      // target to cur
      _lkhmatrix[tid][0] = allDistMaps.at(_target[i]).at(cur);
      // dummy to target
      // _lkhmatrix[1][tid] = LKHInf;
      // target to dummy
      // _lkhmatrix[tid][1] = 0;
      // map <tid> to _target[i] for retriving tsp tour
      _lkhtargets.push_back(_target[i]);
      ++tid;
    }
  int dimension = tid;
  for (int i = 2; i < dimension; i++) {
    for (int j = 2; j < dimension; j++) {
      if (j == i)
        _lkhmatrix[i][j] = 0;
      else {
        _lkhmatrix[i][j] =
            allDistMaps.at(_lkhtargets[i - 2]).at(_lkhtargets[j - 2]);
      }
    }
  }
  // write file
  outfile << "NAME : test_tsp_file\n";
  outfile << "COMMENT : file for LKH test\n";
  outfile << "TYPE : ATSP\n";

  // Determining the dimension
  // +2 means adding current node and dummy node.

  outfile << "DIMENSION : " << dimension << "\n";
  outfile << "EDGE_WEIGHT_TYPE : EXPLICIT\n";
  outfile << "EDGE_WEIGHT_FORMAT : FULL_MATRIX\n";
  outfile << "EDGE_WEIGHT_SECTION\n";
  // Writing the distance matrix
  for (int i = 0; i < dimension; ++i) {
    for (int j = 0; j < dimension; ++j) {
      outfile << _lkhmatrix[i][j] << " ";
    }
    outfile << "\n";
  }
  outfile.close();
  return true;
}

void ALGO::init_dp() {
  dp.resize(1 << numt);
  for (auto &v : dp) {
    v.resize(numt);
    fill(v.begin(), v.end(), raplab::search::INFT);
  }
  queue<pair<int, long>> q;
  for (int i = 0; i < numt; i++) {
    dp[1 << i][i] = 0;
    q.push(make_pair(i, 1 << i));
  }
  while (!q.empty()) {
    auto cur = q.front();
    q.pop();
    auto cv = cur.first;
    auto cm = cur.second;
    auto rest = ((1 << numt) - 1) - cm;
    // cout << "(" << cv << "," << cm << "): " << dp[cm][cv] << endl;
    while (rest) {
      auto lb = rest & (-rest);
      auto j = __builtin_ctz(lb);

      if (dp[cm | lb][j] >
          dp[cm][cv] + _dijks4Targets[_target[cv]][_target[j]]) {
        dp[cm | lb][j] = dp[cm][cv] + _dijks4Targets[_target[cv]][_target[j]];
        q.push(make_pair(j, cm | lb));
      }
      rest -= lb;
    }
  }
}

// InitHeu只负责计算好targets的dijksMap，作为algo的成员变量存储起来。
ALGO::DistMap ALGO::InitHeu(const std::vector<long> &targets) {
  auto tstart = std::chrono::steady_clock::now(); // 开始计时
  DistMap allDistMaps;
  for (long target : _target) {
    DijkstraScan dijks;
    dijks.SetGraphPtr(_graph);
    dijks.Search(target, 0); // Assume 0 is some default parameter
    allDistMaps[target] = dijks.GetDistMap();
  }
  _dijks4Targets = allDistMaps;
  if (_param.htype == api::HeurType::DP)
    init_dp();
  auto tend = std::chrono::steady_clock::now(); // 结束计时
  _res.rt_initHeu +=
      std::chrono::duration<double>(tend - tstart).count(); // 计算运行时间

  // FOR TESTING.
  //            rzq::basic::CostVector test_b_vec(0,17);
  //            writeTSPFile(allDistMaps, 1293, test_b_vec, "test_tsp_file");
  return allDistMaps;
}

int ALGO::Search(long vo, long vo_ta, long vo_tb, double time_limit) {
  // ### init heu ###
  // 初始没有任务被完成，因此传入全为0的b_vec.
  InitHeu(rzq::basic::CostVector(0, _target.size()));
  int retFlag = _InitSearch(vo, vo_ta, vo_tb);
  if (retFlag == 0) {
    // this can happen for MO-CBS-TSD usage.
    _res = search::ALGOResult();
    api_res = api::APIResult();
    return 0;
  }
  // ### init ###
  auto tstart = std::chrono::steady_clock::now(); // heuristic computation time
                                                  // is not counted.
  if (DEBUG_MOSIPP > 0) {
    std::cout << "[DEBUG] Init, _lo = " << _lo << std::endl;
  }

  bool timeout = false;

  // ### main search loop ###
  while (!_open.empty()) {
    // ## select label l, lexicographic order ##

    // pseudocode line5. Main search loop.
    b_Label l = b_label[_open.begin()->second];
    _open.erase(_open.begin());

    // pseudo line7-8.
    if (l.TaskDone()) {
      // require to stay forever
      // but the current location is not safe
      // then discard this label
      if (_param.stay && l.tb != MOSIPP_MAX_TIME)
        continue;
      _res.success = true;
      _AddSols(l);
      // ### post-process the results ###
      auto tend = std::chrono::steady_clock::now();
      _res.rt_search = std::chrono::duration<double>(tend - tstart).count();
      _PostProcRes();
      return true;
    }
    if (DEBUG_MOSIPP > 0) {
      std::cout << "[DEBUG] ### Pop l = " << l << std::endl;
    }

    // ## lazy dominance check ##

    // pseudocode line10. Pruned by label dominance.
    if (_param.fcheck && _FrontierCheck(l)) {
      _res.n_pruned++;
      if (DEBUG_MOSIPP > 1) {
        std::cout << "[DEBUG] Frontier-check, dom, cont..." << std::endl;
      }
      continue;
    }

    // pseudocode line18. To filter other labels.
    _UpdateFrontier(l);
    if (DEBUG_MOSIPP > 1) {
      std::cout << "[DEBUG] ### Exp. " << l << std::endl;
    }

    auto tnow = std::chrono::steady_clock::now();
    auto time_passed = std::chrono::duration<double>(tnow - tstart).count();
    if (time_passed > time_limit) {
      if (DEBUG_MOSIPP > 1) {
        std::cout << "[DEBUG] ### MOSIPP - TIMEOUT !! " << l << std::endl;
      }
      timeout = true;
      break;
    }

    // ## expand label l ##
    _Expand(l);

  } // end while

  if (DEBUG_MOSIPP > 1) {
    std::cout << "[DEBUG] ### MOSIPP - Exit while loop" << std::endl;
  }

  // timeout, no success.
  _res.success = !timeout;
  auto tend = std::chrono::steady_clock::now();
  _res.rt_search = std::chrono::duration<double>(tend - tstart).count();

  // ### post-process the results ###
  _PostProcRes();

  if (DEBUG_MOSIPP > 1) {
    std::cout << "[DEBUG] ### MOSIPP - Exit Search()" << std::endl;
  }

  return int(_res.success); // TODO, extend to more return flags.
};

extern "C" {
gbString gb_make_string(char const *str);
}

long ALGO::_LKH3(long v, TaskSet &b_vec, DistMap &allDistMaps) {

  _res.n_heur++;

  string param = "PROBLEM_FILE = :stdin:\nRUNS = 10\nTRACE_LEVEL = "
                 "0\nMOVE_TYPE = 5\nPATCHING_C = 3\nPATCHING_A = 2";
  string problem = writeLKHparam(allDistMaps, v, b_vec);
  gbString parm_cstr = gb_make_string(param.c_str());
  gbString prob_cstr = gb_make_string(problem.c_str());
  int toursize;
  int *tour;
  auto lb = lkh::ElkaiSolveProblem(parm_cstr, prob_cstr, &toursize, &tour);
  if (lb > 0) {
    return lb;
  } else {
    return _MST(b_vec, allDistMaps);
  }
}

long ALGO::_LKH(long v, TaskSet &b_vec, DistMap &allDistMaps) {

  _res.n_heur++;
  writeTSPFile(allDistMaps, v, b_vec, "LKH_Heur.tsp");
  system("./LKH ./LKH.par > LKH.log");
  long cost = getTourLength("LKH_Heur.tour");
  if (cost > 0) {
    double gap = getGap("LKH.log");
    cost = long(cost * (1.0 - gap / 100.0));
    return cost;
  } else {
    return _MST(b_vec, allDistMaps);
  }
}

basic::CostVector ALGO::LKHHeuristic(b_Label &l, TaskSet &b_vec,
                                     DistMap &allDistMaps) {
  if (l.tasks.is_all_true())
    return basic::CostVector({0});
  long best = raplab::search::INFT;
  int cnt = 0;
  for (int i = 0; i < numt; i++)
    if (l.tasks.get(i) == false) {
      // long cost = _LKH(_target[i], l.tasks, allDistMaps);
      long cost = _LKH3(_target[i], l.tasks, allDistMaps);
      l.subf[i] = cost;
      best = min(best, cost + allDistMaps[_target[i]][l.v]);
      cnt++;
    }
  long heur = best + cnt * l.ServiceCost;
  return basic::CostVector({heur});
};

basic::CostVector ALGO::LazyHeuristic(b_Label &l, TaskSet &tasks,
                                      DistMap &allDistMaps) {
  if (l.tasks.is_all_true())
    return basic::CostVector({0});
  long best = raplab::search::INFT;
  int cnt = 0;
  for (int i = 0; i < numt; i++)
    if (l.tasks.get(i) == false) {
      long f = l.subf[i] + allDistMaps[_target[i]][l.v];
      best = min(best, f);
      cnt++;
    }
  long heur = best + cnt * l.ServiceCost;
  return basic::CostVector({heur});
}

basic::CostVector ALGO::Heuristic(b_Label &l, TaskSet &tasks,
                                  DistMap &allDistMaps) {
  basic::CostVector res;
  switch (_param.htype) {
  case api::HeurType::MST:
    res = MSTHeuristic(l, tasks, allDistMaps);
    break;
  case api::HeurType::LKH:
    res = LKHHeuristic(l, tasks, allDistMaps);
    break;
  case api::HeurType::DP:
    res = DPHeuristic(l, tasks, allDistMaps);
    break;
  case api::HeurType::CHF:
    res = ChristofideHeur(l, tasks, allDistMaps);
    break;
  case api::HeurType::ZERO:
    res = basic::CostVector({0});
    break;
  }
  return res;
}

basic::CostVector ALGO::DPHeuristic(b_Label &l, TaskSet &b_vec,
                                    DistMap &allDistMaps) {
  if (b_vec.is_all_true())
    return basic::CostVector({0});
  _res.n_heur++;
  auto out = basic::CostVector(0, _graph->GetCostDim());
  int mask = 0, cnt = 0;
  for (int i = 0; i < numt; ++i) {
    if (b_vec.get(i) == false) {
      mask |= 1 << i;
      cnt++;
    }
  }
  long best = cnt ? raplab::search::INFT : 0;
  for (int i = 0; i < numt; i++)
    if (mask & (1 << i)) {
      l.subf[i] = dp[mask][i];
      long ci = dp[mask][i] + allDistMaps[_target[i]][l.v];
      if (ci < best) {
        best = ci;
      }
    }
  out[0] = best + cnt * l.ServiceCost;
  return out;
}

long ALGO::_MST(TaskSet &tasks, DistMap &allDistMaps) {
  _res.n_heur++;
  // unserviced target set
  std::vector<long> tset;
  for (int i = 0; i < _target.size(); ++i)
    if (tasks.get(i) == false) {
      tset.push_back(_target[i]);
    }
  long totalWeight = CalculateMSTWithPrim(tset, allDistMaps);
  return totalWeight;
}

basic::CostVector ALGO::MSTHeuristic(b_Label &l, TaskSet &b_vec,
                                     DistMap &allDistMaps) {
  if (b_vec.is_all_true())
    return basic::CostVector({0});
  auto out = basic::CostVector(0, _graph->GetCostDim());
  long totalWeight = _MST(b_vec, allDistMaps);
  long best = raplab::search::INFT;
  int cnt = 0;
  for (int i = 0; i < numt; i++)
    if (b_vec.get(i) == false) {
      l.subf[i] = totalWeight;
      best = min(best, totalWeight + allDistMaps[_target[i]][l.v]);
      cnt++;
    }
  // take the service cost time into account
  out[0] = best + cnt * l.ServiceCost;
  return out;
};

basic::CostVector ALGO::ChristofideHeur(b_Label &l, TaskSet &b_vec,
                                        DistMap &allDistMaps) {
  if (l.tasks.is_all_true())
    return basic::CostVector({0});
  long best = raplab::search::INFT;
  int cnt = 0;
  for (int i = 0; i < numt; i++)
    if (l.tasks.get(i) == false) {
      long cost = _Christofide(_target[i], l.tasks, allDistMaps);
      cost = long(floor(cost * 2.0 / 3.0));
      l.subf[i] = cost;
      best = min(best, cost + allDistMaps[_target[i]][l.v]);
      cnt++;
    }
  long heur = best + cnt * l.ServiceCost;
  return basic::CostVector({heur});
}

long ALGO::_Christofide(long v, TaskSet &tasks, DistMap &allDistMaps) {
  _res.n_heur++;
  using Mat = raplab::heuristic::Mat;
  vector<long> nodes = {v};
  Mat mat;
  for (int i = 0; i < numt; i++)
    if (tasks.get(i) == false && _target[i] != v) {
      nodes.push_back(_target[i]);
    }
  if (nodes.size() == 1) {
    return 0;
  }
  for (int i = 0; i < nodes.size(); i++) {
    mat.push_back(vector<long>(nodes.size(), 0));
  }
  for (int i = 0; i < nodes.size(); i++) {
    for (int j = i + 1; j < nodes.size(); j++) {
      mat[i][j] = allDistMaps[nodes[j]][nodes[i]];
      mat[j][i] = mat[i][j];
    }
  }
  vector<int> hpath;
  long res = raplab::heuristic::christofides(mat, hpath);

  // Debug
  // {
  //   // init_dp();
  //   // int mask = 0, vi = -1;
  //   // for (int i = 0; i < numt; i++) {
  //   //   if (tasks.get(i) == false)
  //   //     mask |= 1 << i;
  //   //   if (_target[i] == v)
  //   //     vi = i;
  //   // }
  //   // assert(vi != -1);
  //   // long dp_res = dp[mask][vi];
  // long lkh_res = _LKH(v, tasks, allDistMaps);
  //   if (res*2 > lkh_res*3) {
  //     hpath.clear();
  // 	for (auto vs: mat) {
  // 		for (auto v: vs) cout << v << " ";
  // 		cout << endl;
  // 	}
  //     raplab::heuristic::christofides(mat, hpath);
  //     assert(false);
  //   }
  //   assert(res*2 <= lkh_res*3);
  // }

  return res;
}

ALGOResult ALGO::GetResult() const { return _res; };

api::APIResult ALGO::GetAPIResult() const { return api_res; }

void ALGO::SetTarget(std::vector<long> &target_vec) {
  _target.resize(target_vec.size());
  _is_target.reserve(target_vec.size());
  numt = target_vec.size();
  for (size_t ii = 0; ii < target_vec.size(); ii++) {
    _target[ii] = target_vec[ii];
    _is_target.insert({target_vec[ii], ii});
  }
  if (_target.size() == 0) {
    std::cout << "[WARNING] ALGO::SetTarget, No target!" << std::endl;
  }

  return;
};

////////////// Protected //////////////

long ALGO::_GenLabelId() { return _label_id_gen++; };

bool ALGO::_FrontierCheck(b_Label &l) {

  // if l.v does not reach the goal v_d, need to augment the vector to consider
  // time step.

  // ss is of the format of : [0] is the long type of vertex, [1] is ta, and [2]
  // is tb.
  //  auto ss = _L2S(l); // _State2String(_Label2State(l));
  auto ss = L2K(l);
  if (b_alpha.find(ss) == b_alpha.end()) {
    return false;
  }
  return b_alpha[ss].Check(l);
};

bool ALGO::_BuildPath(long lid, std::vector<long> *path,
                      std::vector<long> *times) {
  std::vector<long> out, out2;
  if (DEBUG_MOSIPP) {
    std::cout << "## _BuildPath first label = " << b_label[lid] << std::endl;
  }
  out.push_back(b_label[lid].v);
  out2.push_back(b_label[lid].t);
  while (_parent.find(lid) != _parent.end()) {
    if (DEBUG_MOSIPP) {
      std::cout << "## _BuildPath label = " << b_label[_parent[lid]]
                << std::endl;
    }
    out.push_back(b_label[_parent[lid]].v);
    out2.push_back(b_label[_parent[lid]].t);
    lid = _parent[lid];
  }
  path->clear();
  times->clear();
  for (size_t i = 0; i < out.size(); i++) {
    path->push_back(out[out.size() - 1 - i]);
    times->push_back(out2[out2.size() - 1 - i]);
  }
  return true;
};

bool ALGO::_BuildState(long lid, api::APIResult &res) {
  auto temp_g = *_graph;
  res.plan.clear();
  res.ordered_tasks.clear();
  while (_parent.find(lid) != _parent.end()) {
    api::State state;
    state.t = b_label[lid].g[0];
    state.c = temp_g.x(b_label[lid].v);
    state.r = temp_g.y(b_label[lid].v);
    // 判断位置是否发生变化
    if ((temp_g.x(b_label[lid].v) != temp_g.x(b_label[_parent[lid]].v) ||
         temp_g.y(b_label[lid].v) != temp_g.y(b_label[_parent[lid]].v)) &&
        b_label[lid].tasks == b_label[_parent[lid]].tasks) {
      state.a = api::MOVE;
    } else if (b_label[lid].tasks != b_label[_parent[lid]].tasks) {
      state.a = api::SERVE;
      res.ordered_tasks.push_back(b_label[lid].v);
    } else if (b_label[lid].g[0] != b_label[_parent[lid]].g[0]) {
      state.a = api::WAIT;
    } else if (b_label[lid].TaskDone()) {
      state.a = api::FINISH;
    }
    res.plan.push_back(state);
    lid = _parent[lid];
  }
  if (!res.plan.empty())
    reverse(res.plan.begin(), res.plan.end());
  if (!res.ordered_tasks.empty())
    reverse(res.ordered_tasks.begin(), res.ordered_tasks.end());
  return true;
}

bool ALGO::_use_lazy_heur(const b_Label &pre, const b_Label &cur) {
  return _param.lazy_heur && pre.tasks == cur.tasks;
  // auto pc = _graph->GetCost(pre.v, cur.v)[0];
  // auto ct = _dijks4Targets[pre.mstNxtT][cur.v];
  // auto pt = _dijks4Targets[pre.mstNxtT][pre.v];
  // if (_param.lazy_heur && pc + ct == pt)
  //   return true;
  // return false;
}

void ALGO::_Expand(b_Label &l) {
  //                std::cout << "expand!" << std::endl;
  _res.n_expanded++;
  std::unordered_set<long> succs = _graph->GetSuccs(l.v);

  for (const auto &u : succs) { // loop over vertices
    if (DEBUG_MOSIPP > 0) {
      std::cout << "\t[DEBUG] >>>> Loop auto u : succs, u = " << u << std::endl;
    }
    std::vector<long> tas, tbs;
    // auto l2all = _sss.GetSuccBLabels(l.v, u, l.t, l.tb, l.b_vector);
    auto l2all = GetSuccBLabels(l, u);
    for (auto l2 : l2all) {

      // get wait time and cost, generate new labels
      long waitTime = l2.t - l.t - _graph->GetCost(l.v, l2.v)[0]; // wait time
      l2.id = _GenLabelId();
      l2.g = l.g + _graph->GetCost(l.v, l2.v) + (_GetWaitCost(l.v) * waitTime);

      if (_param.lazy_heur) {
        copy(begin(l.subf), end(l.subf), begin(l2.subf));
        l2.f =
            l2.g + LazyHeuristic(l2, l2.tasks, _dijks4Targets) * _param.heurw;
        // l2.mstNxtT = l.mstNxtT;
        // l2.mstWeight = l.mstWeight - _graph->GetCost(l.v, l2.v);
        // l2.f = l2.g + l2.mstWeight * _param.heurw;
      } else {
        l2.f = l2.g + Heuristic(l2, l2.tasks, _dijks4Targets) * _param.heurw;
      }

      b_label[l2.id] = l2;
      _parent[l2.id] = l.id;
      _res.n_generated++;
      if (DEBUG_MOSIPP > 0) {
        std::cout << "[DEBUG] \t>>> Loop v= " << u << " gen l2 = " << l2
                  << std::endl;
      }
      if (DEBUG_MOSIPP > 0) {
        std::cout << "[DEBUG] \t>>>  Add to open..." << std::endl;
      }
      //                        _res.n_generated++;
      _open.insert(std::make_pair(l2.f, l2.id));
      // 以上为不执行任务的label，这是一定可以产生的.
      // 以下是若时间允许且l2为target时，则执行任务的label.
      // g[0]表示时间.

      // 判断l2对应节点是否为target.
      if (_is_target.find(l2.v) != _is_target.end()) {
        long index = _is_target.find(l2.v)->second;
        if (l2.g[0] + l2.ServiceCost <= l2.tb && l2.tasks.get(index) == false) {
          b_Label l3 = l2;
          l3.id = _GenLabelId();
          l3.g[0] = l2.g[0] + l2.ServiceCost;
          l3.tasks.set(index, true);
          l3.f = l3.g + Heuristic(l3, l3.tasks, _dijks4Targets) * _param.heurw;
          l3.t += l3.ServiceCost;
          l3.serveFlag = true;
          b_label[l3.id] = l3;
          // pseudocode line27. _parent is used to restore the path.
          _parent[l3.id] = l.id;
          _res.n_generated++;
          // 以下检验l3.
          if (DEBUG_MOSIPP > 0) {
            std::cout << "[DEBUG] \t>>> Loop v= " << u << " gen l3 = " << l3
                      << std::endl;
          }
          if (DEBUG_MOSIPP > 0) {
            std::cout << "[DEBUG] \t>>>  Add to open..." << std::endl;
          }
          //                                _res.n_generated++;
          _open.insert(std::make_pair(l3.f, l3.id));
        }
      }
      //                        std::cout << "execution++" << std::endl;
    } // end for l2,l3.
  } // end for u
  return;
};

int ALGO::_InitSearch(long vo, long vo_ta, long vo_tb) {
  // _sss.init_cache();
  _vo = vo;

  basic::CostVector zero_vec;
  zero_vec.resize(_graph->GetCostDim(), 0);

  TaskSet init_tasks(numt);
  //                init_b_vector[vo] = 1; //默认出发点的任务已完成.
  // about starting label.
  if ((vo_ta == -1) && (vo_tb == -1)) {
    long tta, ttb, skey;
    bool ret_flag = FindSafeItv(vo, 0, &tta, &ttb, &skey);
    if (!ret_flag) {
      std::cout << "[ERROR] MOSIPP::_InitSearch, fail to find start interval "
                   "for input, vo="
                << vo << "itv[" << vo_ta << "," << vo_tb << "]" << std::endl;
      throw std::runtime_error("[ERROR] MOSIPP::_InitSearch, fail to find "
                               "start interval for input !");
    }
    // pseudocode line1.
    _lo = b_Label(_GenLabelId(), skey, vo, zero_vec, zero_vec, tta, ttb,
                  init_tasks); // initial label.
    _lo.f = Heuristic(_lo, init_tasks, _dijks4Targets) * _param.heurw;
  } else {
    std::cout << "[ERROR] MOSIPP::_InitSearch, unacceptable input, vo=" << vo
              << "itv[" << vo_ta << "," << vo_tb << "]" << std::endl;
    throw std::runtime_error(
        "[ERROR] MOSIPP::_InitSearch, unacceptable input!");
  }
  b_label[_lo.id] = _lo;
  _res.n_generated++;

  // pseudocode line2.
  _open.insert(std::make_pair(_lo.f, _lo.id));
  return 1;
};

// State is a CostVector type where [0] is the long type of vertex, [1] is ta,
// and [2] is tb.
basic::CostVector ALGO::_Label2State(const b_Label &l) {
  auto out = basic::CostVector(0, 3);
  long ta = -1, tb = -1, skey;
  auto ret_flag = FindSafeItv(l.v, l.t, &ta, &tb, &skey);

  if (!ret_flag) {
    std::cout << "[ERROR] MOSIPP::_Label2State, input label " << l
              << " overlaps with obstacles." << std::endl;
    throw std::runtime_error(
        "[ERROR] MOSIPP::_Label2State, input label overlaps with obstacles !?");
  }

  out[0] = l.v;
  out[1] = skey;
  return out;
};

std::string ALGO::_State2String(const basic::CostVector &g) const {
  std::string out;
  for (int i = 0; i < g.size(); i++) {
    out += std::to_string(g[i]);
    if (i != g.size() - 1) {
      out += ",";
    }
  }
  return out;
};

basic::CostVector ALGO::_GetWaitCost(long u) const { return c_wait; };
// TODO: _UpdateFrontier_LinearSearch. _UpdateFrontier_LinearMap.
void ALGO::_UpdateFrontier(b_Label &l) {
  // auto s = _L2S(l);
  auto s = L2K(l);
  /**
   * 把下面的if判断去掉了，意义在于可以重复访问同一个节点。
   */
  if (b_alpha.find(s) == b_alpha.end()) {
    if (DEBUG_MOSIPP > 2) {
      std::cout << "[DEBUG] new Frontier for label " << l << std::endl;
    }
    // _alpha[s] = new Frontier;
    b_alpha[s] = Frontier();
  }

  if (DEBUG_MOSIPP > 2) {
    std::cout << "[DEBUG] new Frontier for label " << l << std::endl;
  }
  // _alpha[s] = new Frontier;
  //                b_alpha[s] = FrontierLinear();
  //                b_alpha[s].SetWaitCost(_wait_cvec);
  b_alpha[s].Update(l); // AugVec(l));
};

void ALGO::_AddSols(const b_Label &l) {

  // filter sol, not necessary in this impl.
  std::vector<long> new_sol_id;
  for (auto lid : _sol_label_ids) {
    // EpsDominance true => l dominates all labels in sol_label_ids.
    // if (EpsDominance(l.g, b_label[lid].g, l.b_vector, b_label[lid].b_vector))
    // {
    if (_LabelDom(b_label.at(lid), l, true)) {
      continue;
    } else {
      new_sol_id.push_back(lid);
    }
  }

  // if at least one of the solutions in original sol_label_ids pruned by l, add
  // l into the sol_labels_ids.
  if (new_sol_id.size() < _sol_label_ids.size()) {
    _sol_label_ids = new_sol_id;
  }

  // add sol
  _sol_label_ids.push_back(l.id);
  return;
};

void ALGO::_PostProcRes() {
  // ### post-process the results ###
  if (_sol_label_ids.size() > 0) {
    for (auto lid : _sol_label_ids) {
      _res.paths[lid] = std::vector<long>();
      _res.times[lid] = std::vector<long>();
      bool ret_flag = _BuildPath(lid, &(_res.paths[lid]), &(_res.times[lid]));
      // when this flag is used, remember to check here for safety.
      _res.costs[lid] = b_label[lid].g;
      _res.totalCost = _res.costs[lid][0];
      _BuildState(lid, api_res);
    }
  }
  return;
}

double ALGO::getGap(const std::string &fname) {
  ifstream file(fname);
  string line;
  double gap = 0.0;
  while (getline(file, line)) {
    if (line.find("Gap.min =") != string::npos) {
      size_t pos = line.find("=");
      if (pos != std::string::npos) {
        size_t end = line.find("%");
        // 提取等号后面的值，并转换为整数
        std::string gapstr = line.substr(pos + 1, end - pos - 1);
        gap = std::stod(gapstr);
        break; // 找到长度后可以退出循环
      }
    }
  }
  return gap;
}

long ALGO::getTourLength(const std::string &filename) {
  std::ifstream file(filename);
  if (!file.is_open()) {
    std::cerr << "Unable to open file: " << filename << std::endl;
    return -1; // 表示错误
  }

  std::string line;
  long length = -1; // 初始化为-1，表示尚未找到长度

  while (std::getline(file, line)) {
    if (line.find("Length =") != std::string::npos) {
      // 找到包含 "Length =" 的行
      size_t pos = line.find("=");
      if (pos != std::string::npos) {
        // 提取等号后面的值，并转换为整数
        std::string lengthStr = line.substr(pos + 1);
        length = std::stol(lengthStr);
        break; // 找到长度后可以退出循环
      }
    }
  }

  file.close();
  return length;
}

long ALGO::getConectedTargets(const string &filename) {
  std::ifstream file(filename);
  if (!file.is_open()) {
    std::cerr << "Unable to open file" << std::endl;
    exit(1);
    return -1;
  }
  std::string line;
  int dimension = 0;
  std::vector<int> tour;
  // 读取文件内容
  while (std::getline(file, line)) {
    if (line.find("DIMENSION") != std::string::npos) {
      // 找到DIMENSION行并提取其数值
      dimension = std::stoi(line.substr(line.find(":") + 1));
    }
    if (line.find("TOUR_SECTION") != std::string::npos) {
      // 找到TOUR_SECTION行，开始读取其后的数值
      while (std::getline(file, line) && line != "-1" && line != "EOF") {
        tour.push_back(std::stoi(line));
      }
    }
  }
  file.close();
  for (int i = 0; i < tour.size(); i++) {
    // 0 is the cur, the corresponding id is 1
    if (tour[i] == 1) {
      assert(i + 1 < tour.size());
      assert(tour[i + 1] >= 3);
      return _lkhtargets[tour[i + 1] - 3];
    }
  }
  throw runtime_error("Cannot find the current node in tour");
  return -1;
}

/////////////////////////////////////////////////////////////////
////////////////// RunALGO /////////////////////
/////////////////////////////////////////////////////////////////

void RunALGOGrid(basic::GridkConn &g, long vo,
                 std::vector<std::vector<long>> &ncs,
                 std::vector<std::vector<long>> &ecs, ALGOResult *res,
                 api::APIResult *api_res, std::vector<long> &targetVec,
                 const api::AlgoParam &param) {
  ALGO algo(ncs);
  algo.SetGraphPtr(&g); // polymorphism
  algo.SetTarget(targetVec);
  algo.setParam(param);
  // for (auto nc: ncs) {
  //     algo.AddNodeCstr(nc[0], nc[1]);
  // }
  int outFlag = algo.Search(vo, -1, -1, param.timelimit);
  *res = algo.GetResult();
  *api_res = algo.GetAPIResult();
  if (!outFlag)
    return;
  for (auto ii : targetVec) {
    res->targets.push_back(ii);
  }
};

} // end namespace search
} // end namespace rzq
