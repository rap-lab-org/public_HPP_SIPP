#include "LKHmain.hpp"
#include "baselines/MLAstar.hpp"
#include "baselines/SEQSIPP.hpp"
#include "baselines/common.hpp"
#include "gb_string.h"
#include <chrono>
#include <map>
#include <set>
#include <sstream>
#include <vector>

namespace baseline {
static const bool DEBUG_UTILS = false;
using namespace std;
// it must be set somewhere
// One copy per translation unit: every user sets and reads it inside its own
// TU, and the plain definition this replaces made a second includer in one
// binary a duplicate-symbol link error.
static double TLIMIT = -1;

enum Status {
  OK,   // find result within time
  FAIL, // cannot find feasible solution
  TLE   // run out of time
};
const map<Status, string> desc = {
    {Status::OK, "OK"}, {Status::FAIL, "FAIL"}, {Status::TLE, "TLE"}};

enum Seq { TSP, GREEDY };

struct ExecutRes {
  string map, inst;
  Status status;
  Cost tsp, tour;

  inline ExecutRes(string map, string inst, Cost tsp, Cost tour)
      : map(map), inst(inst), tsp(tsp), tour(tour) {
    if (tour < 0 && tsp > 0)
      status = Status::FAIL;
    else if (tour < 0 && tsp < 0)
      status = Status::TLE;
    else
      status = Status::OK;
  }

  inline void writeHeader(ostream &out) {
    out << "map,inst,status,tsp,tour" << endl;
  }

  inline void writeRow(ostream &out) {
    out << map << "," << inst << "," << desc.at(status) << "," << tsp << ","
        << tour << endl;
  }
};

struct BaselineRes {
  string map;
  string inst;
  Status status;
  double dijtime;
  double tsptime;
  double searchtime;
  double runtime;
  int expd, gen;
  Cost cost; // cost of the tour

  inline BaselineRes(string map, string inst, Cost c, double rt, double initrt,
                     double tsprt, double searchrt, int expd, int gen)
      : map(map), inst(inst), cost(c), runtime(rt), dijtime(initrt),
        tsptime(tsprt), searchtime(searchrt), expd(expd), gen(gen) {
    if (c < 0 && runtime > TLIMIT)
      status = Status::TLE;
    else if (c < 0)
      status = Status::FAIL;
    else
      status = Status::OK;
  }

  inline void writeHeader(ostream &out) {
    out << "map,inst,expd,gen,cost,runtime,dijtime,tsptime,searchtime,status"
        << endl;
  }

  inline void writeRow(ostream &out) {
    out << map << "," << inst << "," << expd << "," << gen << "," << cost << ","
        << runtime << "," << dijtime << "," << tsptime << "," << searchtime
        << "," << desc.at(status) << endl;
  }
};

extern "C" {
gbString gb_make_string(char const *str);
}
inline vector<VID> gen_tsp_seq(GRID *g, VID vo, vector<VID> &tasklocs,
                               const DistTable &alldist) {

  vector<VID> res = tasklocs;
  int numt = tasklocs.size();

  std::stringstream buffer;
  vector<vector<Cost>> lkhmat;
  // cur: 0
  // dummy: 1
  // unvisited targets: 2..
  static const long LKHInf = 99999;
  // 1. allcoate memory:
  //  cur vertex: 0, dummy vertex: 1, targets: [2..t+1]
  lkhmat.clear();
  lkhmat.resize(numt + 2);
  for (int i = 0; i < numt + 2; i++)
    lkhmat[i].resize(numt + 2);
  // 2. prefill values:
  //  - dummy to cur is 0
  lkhmat[1][0] = 0;
  //  - dummy to others are inf
  for (int i = 1; i < numt + 2; i++) {
    lkhmat[1][i] = LKHInf;
  }
  //  - cur to dummy is inf
  lkhmat[0][1] = LKHInf;
  //  - other to dummy are 0
  for (int i = 2; i < numt + 2; i++) {
    lkhmat[i][1] = 0;
  }
  // preconditon ( in function initLKHHeu):
  // 1. cur to dummy is inf
  // 2. dummy to cur is 0
  // 3. dummy to others are inf
  // 4. others to dummy are 0
  int tid = 2;
  for (int i = 0; i < tasklocs.size(); i++) {
    // cur to targets
    lkhmat[0][tid] = alldist.at(tasklocs[i]).at(vo);
    // target to cur
    lkhmat[tid][0] = alldist.at(tasklocs[i]).at(vo);
    ++tid;
  }
  int dimension = tid;
  for (int i = 2; i < dimension; i++) {
    for (int j = 2; j < dimension; j++) {
      if (j == i)
        lkhmat[i][j] = 0;
      else {
        lkhmat[i][j] = alldist.at(tasklocs[i - 2]).at(tasklocs[j - 2]);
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
      buffer << lkhmat[i][j] << " ";
    }
    buffer << "\n";
  }

  string param = "PROBLEM_FILE = :stdin:\nRUNS = 100\nTRACE_LEVEL = "
                 "0\nMOVE_TYPE = 5\nPATCHING_C = 3\nPATCHING_A = 2";

  if (DEBUG_UTILS) {
    cout << buffer.str() << endl;
    cout << param << endl;
  }

  gbString parm_cstr = gb_make_string(param.c_str());
  gbString prob_cstr = gb_make_string(buffer.str().c_str());
  int toursize;
  int *tour;
  auto lb = lkh::ElkaiSolveProblem(parm_cstr, prob_cstr, &toursize, &tour);

  if (DEBUG_UTILS) {
    cout << "toursize:" << toursize << " tour:";
    for (int i = 0; i < numt + 2; i++)
      cout << " " << tour[i];
    cout << endl;
  }

  res.clear();
  for (int i = 0; i < numt + 2; i++)
    if (tour[i] > 2) {
      res.push_back(tasklocs[tour[i] - 3]);
    }
  if (DEBUG_UTILS) {
    Cost tot = 0;
    for (int i = 0; i < numt; i++) {
      VID pre = i > 0 ? res[i - 1] : vo;
      VID cur = res[i];
      tot += alldist.at(cur).at(pre);
    }
    cout << "TSP lb:" << lb << " ub:" << tot << ", seq: ";
    for (int i = 0; i < numt; i++)
      cout << res[i] << " ";
    cout << endl;
  }
  return res;
}

inline vector<VID> gen_greedy_seq(GRID *g, VID vo, vector<VID> &tasklocs,
                                  const DistTable &alldist) {
  // each iteration choose the nearest unvisited target to the current
  vector<VID> res = {};
  set<VID> visited = {};

  VID cur = vo;
  while (visited.size() != tasklocs.size()) {
    Cost nearst = INFT;
    VID nearestV = -1;
    for (auto t : tasklocs)
      if (visited.find(t) == visited.end()) {
        // check valid key
        assert(alldist.find(t) != alldist.end());
        assert(alldist.at(t).find(cur) != alldist.at(t).end());
        auto c = alldist.at(t).at(cur);
        if (DEBUG_UTILS) {
          cout << cur << " -> " << t << ": " << c << "( nearestV: " << nearestV
               << ", dist:" << nearst << ")" << endl;
        }
        if (c < nearst) {
          nearst = c;
          nearestV = t;
        }
      }
    visited.insert(nearestV);
    res.push_back(nearestV);
    cur = nearestV;
  }
  return res;
}

inline Cost execute(VID from, VID to, int ti, Cost curt,
                    const unordered_map<VID, Cost> &dist, const CSTR &cstrs,
                    GRID *g, vector<STState> &path) {
  auto curv = from;
  map<VID, set<long>> collisions;
	for (const auto& nc: cstrs) {
		auto v = nc.front();
		auto t = nc.back();
		collisions[v].insert(t);
	}
  // for (const auto &vid : g->vids()) {
  //   collisions[vid] = set<long>();
  //   for (const auto &t : cstrs[vid]) {
  //     collisions[vid].insert(t);
  //   }
  // }

	path.push_back({curv, curt, ti});
  while (curv != to) {
    // collision
    if (collisions[curv].find(curt) != collisions[curv].end()) {
      return -1;
    }
    auto nxt = curv;
		vector<pair<Cost, VID>> succs;
    for (VID nid : g->GetSuccs(curv)) {
      if (dist.find(nid) == dist.end())
        continue;
      if (collisions[nid].find(curt+1) != collisions[nid].end())
        continue;
			succs.push_back({dist.at(nid), nid});
    }
		sort(succs.begin(), succs.end());
		if (succs.empty())
			nxt = curv;
		else
			nxt =succs.front().second;
    curt += 1;
    if (nxt != curv) {
      path.push_back({nxt, curt, ti});
    }
    curv = nxt;
  }
  // execute task at curt
  assert(curv == to);
  curt += 1;
  if (collisions[curt].find(curt) != collisions[curt].end())
    return -1;
	path.push_back({to, curt, ti});
  return curt;
}

inline ExecutRes execute_policy(GRID *g, CSTR &node_cstrs, VID vo,
                                vector<VID> &tasklocs, vector<STState> &path) {
  Cost tsp = 0;

  // init distance table
  DistTable alldist;
  Dijkstra dij;
  VID curv = vo;
  for (auto tid : tasklocs) {
    dij.SetGraphPtr(g);
    dij.Search(tid, 0);
    alldist[tid] = dij.GetDistMap();
    curv = tid;
  }
  vector<VID> seqt = tasklocs;
	seqt = gen_tsp_seq(g, vo, tasklocs, alldist);
	curv = vo;
	for (auto tid: seqt) {
    tsp += alldist[tid].at(curv);
		curv = tid;
	}
  Cost curt = 0;
  curv = vo;
  for (int i = 0; i < seqt.size(); i++) {
    curt = execute(curv, seqt[i], i, curt, alldist[seqt[i]], node_cstrs, g, path);
    curv = seqt[i];
    if (curt < 0) {
      break;
    }
  }
  auto res = ExecutRes("", "", tsp, curt);
  return res;
}

inline BaselineRes run_fix_seq(GRID *g, CSTR &node_cstrs, VID vo,
                               vector<VID> &tasklocs, Seq seq,
                               vector<STState> &path, int hw) {
  // SIPPMLAstar solver(g, node_cstrs);
  SEQSIPP solver(g, node_cstrs);
  SIPPMLAstar mla(g, node_cstrs);
  vector<VID> seqt = tasklocs;
  auto t_tot_start = chrono::steady_clock::now();

  // init distance table
  DistTable alldist;
  Dijkstra dij;
  for (auto tid : tasklocs) {
    dij.SetGraphPtr(g);
    dij.Search(tid, 0);
    alldist[tid] = dij.GetDistMap();
  }

  auto t_tsp_start = chrono::steady_clock::now();
  // fix sequence
  if (seq == Seq::GREEDY) {
    seqt = gen_greedy_seq(g, vo, tasklocs, alldist);
  } else if (seq == Seq::TSP) {
    seqt = gen_tsp_seq(g, vo, tasklocs, alldist);
  }
  auto t_init_end = chrono::steady_clock::now();
  // run solver
  mla.hw = hw; // set heuristic inflation
  auto tourcost = mla.run(vo, seqt, &alldist);
  // path = solver.get_path_fromPtr();
  path = mla.get_path_fromPtr();
  auto t_tot_end = chrono::steady_clock::now();
  auto dijrt = chrono::duration<double>(t_tsp_start - t_tot_start).count();
  auto tsprt = chrono::duration<double>(t_init_end - t_tsp_start).count();
  auto searchrt = chrono::duration<double>(t_tot_end - t_init_end).count();
  auto rt = chrono::duration<double>(t_tot_end - t_tot_start).count();
  auto res = BaselineRes("", "", tourcost, rt, dijrt, tsprt, searchrt,
                         mla.cnt_expd, mla.cnt_gen);
  if (tourcost > 0) {
    assert(solver.validate(path));
  }
  return res;
}

inline void write_plan(ostream &fout, GRID &g, vector<VID> &tasklocs,
                       const vector<STState> &path, const map<int, int> &tids) {
  for (int i = 1; i < path.size(); i++) {
    auto t1 = path[i].t;
    auto v1 = path[i].v;
    auto c1 = g.x(path[i].v);
    auto r1 = g.y(path[i].v);
    string act;
    if (path[i].i != path[i - 1].i)
      act = "SERVE";
    else
      act = "MOVE";
    fout << r1 << " " << c1 << " " << t1 << " " << act << endl;

    // if (act != "SERVE")
    // 	cout << v1 << " (" << c1 << ", " << r1 << ")@" << t1 << " " << act <<
    // endl; else 	cout << v1 << " (" << c1 << ", " << r1 << ")@" << t1 <<
    // " "
    // 			 << act << " " << tids.at(v1) << "-th task" << endl;
  }
}
} // namespace baseline
