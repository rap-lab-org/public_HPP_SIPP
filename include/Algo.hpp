#ifndef MOSIPP_ALGO_HPP
#define MOSIPP_ALGO_HPP

#include "Algo_util.hpp"
#include "SIPP.hpp"
#include "api_util.hpp"
#include "graph.hpp"
#include <cassert>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace rzq {
namespace search {

#define DEBUG_MOSIPP 0
#define DEBUG_FCHECK 0
#define MOSIPP_MAX_TIME                                                        \
  (std::numeric_limits<long>::max() / 2) // make it smaller to avoid overflow.
using raplab::search::SafeIntervalManager;
const static auto c_wait = basic::CostVector{1, 1};

std::ostream &operator<<(std::ostream &os, const ALGOResult &res);

bool _LabelDom(const b_Label &la, const b_Label &lb, bool weak); // is la dom lb

class FrontierLinear {
public:
  FrontierLinear();
  ~FrontierLinear();
  // virtual bool Check(basic::CostVector& g, basic::CostVector& b) ;
  bool Check(const b_Label &newl);
  void Add(const b_Label &l); // this directly add without doing
                              // dominance check (filtering).
  void Filter(b_Label &l);    // use l to filter existing labels.
  void Update(b_Label &l);    // Filter + Add
  std::unordered_map<long, b_Label>
      b_labels; // just g-vec is needed, TODO, this can be improved.
};

class FrontierTree {
	using Time = long;
	using ID = long;
  using Key = pair<Time, ID>;

public:
  FrontierTree();
  ~FrontierTree();
  // virtual bool Check(basic::CostVector& g, basic::CostVector& b) ;
  bool Check(const b_Label &newl);
  void Add(const b_Label &l); // this directly add without doing
                              // dominance check (filtering).
  void Filter(b_Label &l);    // use l to filter existing labels.
  void Update(b_Label &l);    // Filter + Add

  std::map<Key, b_Label> b_labels;
};

class ALGO {
public:
  using FKey = long long;
  using SKey = string;
	using Frontier = FrontierTree;
	using DistMap = std::unordered_map<long, std::unordered_map<long, long>>;
  ALGO(const vector<vector<long>> &ncs);
  ~ALGO();
  /**
   * @brief Set graph as pointer, can leverage polymorphism here if I want.
   */
  void SetGraphPtr(basic::GridkConn *g);
  /**
   * @brief This vd must be the same as the vd in Search().
   */
  std::unordered_map<long, std::unordered_map<long, long>>
  InitHeu(const std::vector<long> &targets);
  /**
   * @brief search for all cost-unique Pareto-optimal paths from vo to vd.
   * Arguments vo_ta, vo_tb, vd_ta, vd_tb are useless, just set to -1.
   */
  int Search(long vo, long vo_ta, long vo_tb, double time_limit);
  ALGOResult GetResult() const;
  api::APIResult GetAPIResult() const;
  void SetTarget(std::vector<long> &target_vec);

  void setParam(const api::AlgoParam &param) { this->_param = param; }
  long Get_lable_id_gen() { return _label_id_gen; };

protected:
  // return the heuristic vector from v to vd.

  basic::CostVector Heuristic(
      b_Label &l, TaskSet &b_vec,
      DistMap &allDistMaps);

  basic::CostVector LazyHeuristic(
      b_Label &l, TaskSet &b_vec,
      DistMap &allDistMaps);

  basic::CostVector MSTHeuristic(
      b_Label &l, TaskSet &b_vec,
      DistMap &allDistMaps);
	long _MST(TaskSet& tasks, DistMap& allDistMaps);

	basic::CostVector LKHHeuristic(b_Label &l, TaskSet &b_vec,
			DistMap &allDistMaps);
	long _LKH(long v, TaskSet& tasks, DistMap& allDistMaps);
	long _LKH3(long v, TaskSet& tasks, DistMap& allDistMaps);

	basic::CostVector DPHeuristic(b_Label &l, TaskSet &b_vec,
			DistMap &allDistMaps);

	basic::CostVector ChristofideHeur(b_Label &l, TaskSet &b_vec,
			DistMap &allDistMaps);
	long _Christofide(long v, TaskSet& tasks, DistMap& allDistMaps); 

	// long _DP(long v, TaskSet& tasks, DistMap& allDistMaps);

  void _UpdateFrontier(b_Label &l);

  long _GenLabelId();

  bool _FrontierCheck(b_Label &l);

  bool _BuildPath(long lid, std::vector<long> *path,
                          std::vector<long> *times);

  bool _BuildState(long lid, api::APIResult &res);

  /**
   * @brief Verify if a label identifies a solution path.
   */
  void _Expand(b_Label &l);
  /**
   * @brief (NEW for MO-SIPP) Initialize the search.
   */
  int _InitSearch(long vo, long vo_ta, long vo_tb);
  /**
   * @brief (NEW for MO-SIPP) Find the state (v, ta, tb) for the label.
   * Frontiers are defined at states. To simplify impl, use a vector to encode
   * state.
   */
  basic::CostVector _Label2State(const b_Label &l);
  std::string _State2String(const basic::CostVector &g) const;
  inline std::string _L2S(const b_Label &l) {
    // return _State2String(_Label2State(l));
    // auto vec = _Label2State(l);
    FKey f = L2K(l);
    return to_string(f);
    // return to_string(vec[0]) + " " + to_string(vec[1]);
  };
  inline FKey L2K(const b_Label &l) {
    return (long long)l.sid << 32ll | (long long)l.v;
  }

  /**
   *
   */
  basic::CostVector _GetWaitCost(long u) const;
  //            virtual bool _SolDomCheck(basic::CostVector& f) ;
  void _AddSols(const b_Label &l);
  void _PostProcRes();
  bool _use_lazy_heur(const b_Label &pre, const b_Label &cur);

  basic::GridkConn *_graph;
  std::unordered_map<FKey, Frontier> b_alpha;
  // std::unordered_map< SKey, FrontierLinear > b_alpha;
  std::vector<long>
      _sol_label_ids; // sol set, store all labels that arrive at goal.

  long _label_id_gen = 0;
  long _vo = -1, _vd = -1;
  std::set<std::pair<basic::CostVector, long>> _open;
  std::unordered_map<long, b_Label> b_label;
  std::unordered_map<long, long> _parent;
  ALGOResult _res;
  api::APIResult api_res;
  // SIPPStateSpace _sss;
  SafeIntervalManager si_mgr;
  b_Label _lo;

  long numt;
  api::AlgoParam _param;
  std::vector<long> _target;
  std::unordered_map<long, int> _is_target;
	vector<vector<long>> _lkhmatrix;
	vector<long> _lkhtargets;
	vector<vector<long>> dp;

  std::unordered_map<long, std::unordered_map<long, long>> _dijks4Targets;

	void init_dp();

  bool
  writeTSPFile(const DistMap& allDistMaps,
               const long cur, TaskSet &b_vec,
               const string &filename);

  string
  writeLKHparam(const DistMap& allDistMaps,
               const long cur, TaskSet &b_vec);

  long getTourLength(const std::string &filename);
	double getGap(const std::string &fielname);

  // For LKH.
  long getConectedTargets(const string &filename);
  std::vector<b_Label> GetSuccBLabels(const b_Label &cur, long nxt);
  bool FindSafeItv(long nid, long t, long *ta, long *tb, long *skey);
};

/**
 * @brief a function wrapper of MOSIPP class. Make it easy to call from other
 * C++ classes or functions.
 */
void RunALGOGrid(basic::GridkConn &g, long vo,
                 std::vector<std::vector<long>> &ncs,
                 std::vector<std::vector<long>> &ecs, ALGOResult *res,
                 api::APIResult *api_res, std::vector<long> &targetVec,
                 const api::AlgoParam &param = {1.0, false, true, true, 100, "MST"});

} // end namespace search
} // end namespace rzq

#endif // MOSIPP_ALGO_HPP
