#pragma once
#include "baselines/common.hpp"
#include <algorithm>
#include <cassert>
#include <limits>
#include <memory>
#include <queue>
#include <unordered_map>

namespace baseline {
const bool DEBUG_MLAstar = false;
struct Interval {
  Time tl, tr;
  static const long INF = std::numeric_limits<long>::max();

  bool is_in(Time t) const { return tl <= t && t < tr; }
};
using UnsafeInv = Interval;
using NodeCSTRs = unordered_map<long, vector<UnsafeInv>>;

// For lazy initialization:
// if `GVar.__round` is not same as the current round,
// then regard `g` as an uninitialized value
struct GVar {
  Cost g;
  int __round;
};

struct SafeInterval {
  Time tl, tr;
  int key;

  friend ostream &operator<<(ostream &o, const SafeInterval &n) {
    o << "#" << n.key << "-[" << n.tl << "," << n.tr << ")";
    return o;
  }

	// is overlapped with interval [l, r)
  bool is_overlapped(Time l, Time r) { return !(tl >= r || tr <= l); }
};

struct SafeIntervalManager {
  NodeCSTRs cstrs;
  SafeIntervalManager(const vector<vector<long>> &ncs) {
    unordered_map<long, vector<long>> tmp;
    for (auto &nc : ncs) {
      long v = nc[0];
      Time t = nc[1];
      if (tmp.find(v) == tmp.end())
        tmp[v] = {};
      tmp[v].push_back(t);
    }
    for (auto &it : tmp) {
      sort(it.second.begin(), it.second.end());
      auto &ts = it.second;
      long v = it.first;
      int tl = 0, tr;
      if (cstrs.find(v) == cstrs.end())
        cstrs[v] = {};
      while (tl < ts.size()) {
        tr = tl;
        while (tr + 1 < ts.size() && ts[tr + 1] == ts[tr] + 1)
          ++tr;

        // interval is represented in half-open [tl, tr)
        Interval intv = {ts[tl], ts[tr] + 1};
        cstrs[it.first].push_back(intv);

        tl = tr + 1;
      }
    }
  }

  inline int last_unsafe_before_tl(int lb, int ub, Time tl,
                                   const vector<UnsafeInv> &unsafes) const {
    // find the last i that unsafes[i].tl<=tl
    int res = -1;
    while (lb < ub) {
      int mid = (lb + ub) >> 1;
      if (unsafes.at(mid).tl <= tl) {
        res = lb;
        lb = mid + 1;
      } else
        ub = mid;
    }
    return res;
  }

  // find all safe intervals that are potentially overlapped
  // with a time interval [tl, tr)
  inline vector<SafeInterval> find_safe_intvs(VID nid, Time tl, Time tr) const {
    if (cstrs.find(nid) == cstrs.end()) {
      // nid is always safe
      return vector<SafeInterval>{{0, INFT, 0}};
    }

    vector<SafeInterval> res = {};
    res.reserve(1 << 5);

    const auto &unsafes = cstrs.at(nid);
    // the first unsafe interval that unsafes[i].tl <= tl
    int i = last_unsafe_before_tl(0, unsafes.size(), tl, unsafes);
    Time safeL, safeR;
    if (i == -1) {
      // all unsafes start after tl, there is a safe interval [0, unsafes[i].tl)
      res.push_back({0, unsafes.front().tl, 0});
      // then start the scanning from the first unsafe
      i = 0;
    }
    // invariant
    // [safeL, safeR) is a safeinterval between unsafes[i] and unsafes[i+1]
    // the id of the safe interval is `i+1`
    safeL = unsafes[i].tr;
    while (i + 1 < unsafes.size() && safeL < tr) {
      safeR = unsafes.at(i + 1).tl;
      res.push_back({safeL, safeR, i + 1});
      // next safeL
      safeL = unsafes.at(i + 1).tr;
      ++i;
    }
    // postprocess
    if (safeL < tr) {
      safeR = INFT;
      res.push_back({safeL, safeR, i + 1});
      assert(i + 1 == unsafes.size());
    }
    return res;
  }
};

struct Node {
  STState v;
  SafeInterval si;
  Cost g = 0;
  Cost h = 0;
  // Store the self and parent indexes in the container
  ID id = 0;
  ID pa = -1;
  // One may want to use a pointer for the parent, instead of indexes
  //  - Node* pa (raw pointer): cannot guarantee `pa` is not freed
  //  - shared_ptr<Node> pa: this may cause "cyclic reference", leading to
  //  memory leak.
  //  - weak_ptr<Node> pa: should be used
  weak_ptr<Node> pa_ptr;
  GRID* graph;

  Node(VID v, Time t, int seqi, SafeInterval si, Cost g = 0, Cost h = 0,
       ID id = 0, GRID* _g = nullptr)
      : si(si), g(g), h(h), id(id), graph(_g) {
    this->v = STState{v, t, seqi};
    this->g = g;
    this->h = h;
    this->id = id;
  }

  inline double f() const { return g + h; }

  // Define priority: which one should be expand earlier than others
  // what if modify the priority?
  inline bool operator<(const Node &rhs) const {
    if (f() == rhs.f())
      return g < rhs.g;
    else
      return f() > rhs.f();
  }
};

inline ostream &operator<<(ostream &out, const Node &n) {
  auto x = n.graph->x(n.v.v);
  auto y = n.graph->y(n.v.v);
  out << "( (" << x << "," << y << ")-" << n.v.v << ", " << n.v.t << ","
      << n.v.i << ") interval:" << n.si << " g:" << n.g << ", h:" << n.h
      << ", id:" << n.id << endl;
  return out;
}

struct SIPPMLAstar {

  inline shared_ptr<Node> new_node(VID v, Time t, int seqi, SafeInterval si,
                                   Cost g = 0, Cost h = 0) {
    if (nodes.size() + 1 >= nodes.capacity()) {
      nodes.reserve(nodes.capacity() * 2);
    }
    int nid = nodes.size();
    nodes.emplace_back(
        make_shared<Node>(v, t, seqi, std::move(si), g, h, nid, graph));
    return nodes.back();
  }

  vector<shared_ptr<Node>> nodes;
  // gtable[v][intv][seq]: g-value of state (v,intv.lb,seq)
  unordered_map<VID, vector<vector<GVar>>> gtable;
  shared_ptr<Node> bestPtr;
  ID bestID, curID;
  Cost best;
	int cnt_expd, cnt_gen;
  int __round = 0; // lazy initialization
  int __numt = 0;  // lazy initialization
  const Time service_time = 1;
	Cost hw = 1;

  int width, height;
  GRID* graph;
  SafeIntervalManager safeintv_mgr;

  SIPPMLAstar(GRID* g, const vector<vector<long>> &ncs)
      : graph(g), safeintv_mgr(ncs) {
    gtable.reserve(g->vnum());

    for (auto i : g->vids()) {
      int num_interval;
      if (safeintv_mgr.cstrs.find(i) == safeintv_mgr.cstrs.end()) {
        num_interval = 1;
      } else {
        num_interval = safeintv_mgr.cstrs.at(i).size() + 1;
      }
      gtable[i].resize(num_interval);
    }
  };

  inline VID id(const VID &x, const VID &y) const { return y * width + x; }

  inline Cost gval(VID cid, int i_intv, int i_seq) {
    if (gtable[cid][i_intv][i_seq].__round == __round)
      return gtable[cid][i_intv][i_seq].g;
    else
      return INFT;
  }

  inline Cost hVal(const STState &a, const vector<VID> &seqt,
                   const DistTable *true_dist) {
    if (a.i == seqt.size())
      return 0;
    // from a.v to the i-th target, then service
    Cost c = true_dist->at(seqt.at(a.i)).at(a.v) + service_time;
    // from i-th target to the rest of target and service each of them
    for (int i = a.i + 1; i < seqt.size(); i++) {
			VID t0 = seqt.at(i-1), t1 = seqt.at(i);
      c += true_dist->at(t0).at(t1) + service_time;
		}
    return c;
  }

  inline void init_search(int numt) {
    this->nodes.clear();
    // cstrs might be different each round
    // ensure gtable[i] has enough size
    for (auto v : graph->vids()) {
      if (safeintv_mgr.cstrs.find(v) != safeintv_mgr.cstrs.end() &&
          gtable[v].size() < safeintv_mgr.cstrs.at(v).size() + 1) {
        gtable[v].resize(safeintv_mgr.cstrs.at(v).size() + 1);
      }
      if (__numt != numt) {
        // numt + 1, not numt: the goal state has i == numt (all tasks served),
        // and the SERVE branch reads gval(v, key, i + 1) for i == numt - 1.
        for (auto &gvs : gtable[v])
          gvs.resize(numt + 1);
      }
    }
		cnt_expd = cnt_gen = 0;
    __numt = numt;
    __round++;
  }

  inline Cost run(VID vo, const vector<VID> &seqt,
                  const DistTable *true_dist = nullptr) {
    init_search(seqt.size());
    // customize comparator
    auto cmp = [&](const shared_ptr<Node> &i, const shared_ptr<Node> &j) {
      return (*i.get()) < (*j.get());
    };
    priority_queue<shared_ptr<Node>, vector<shared_ptr<Node>>, decltype(cmp)> q(
        cmp);
    // ensure the start location is safe, otherwise no solution
    Time t0 = 0;
    auto safe_intvs = safeintv_mgr.find_safe_intvs(vo, t0, t0 + 1);
    for (auto &safe_intv : safe_intvs) {
      if (safe_intv.tl <= t0 && t0 < safe_intv.tr) {
        gtable[vo][safe_intv.key][0] = {t0, __round};
        q.push(new_node(vo, t0, 0, safe_intv));
        break;
      }
    }
    best = -1;
    bestID = -1;
    while (!q.empty()) {
      auto cptr = q.top();
      q.pop();
			cnt_expd++;
      if (DEBUG_MLAstar)
        cout << "Pop: " << *cptr.get() << endl;

      // agent has finished all tasks,
      if (cptr->v.i == seqt.size()) {
        best = cptr->g;
        bestID = cptr->id;
        bestPtr = cptr;
        break;
      }
      VID cid = cptr->v.v;
      int seqi = cptr->v.i;
      assert(cptr->si.key < gtable[cid].size());
      if (gval(cid, cptr->si.key, seqi) < cptr->g)
        continue;
      // SIPP successors
      for (VID nid : graph->GetSuccs(cid)) {
        Cost w = graph->GetCost(cid, nid)[0];
        Time tl = cptr->v.t + w;
        Time tr = cptr->si.tr + w;
        auto save_intvs = safeintv_mgr.find_safe_intvs(nid, tl, tr);
        // iterate all safe intervals that overlapped with [tl, tr)
        for (auto &safe_intv : save_intvs)
          if (safe_intv.is_overlapped(tl, tr)) {
            Time nt = max(safe_intv.tl, tl);
            // already explored
            if (gval(nid, safe_intv.key, seqi) <= nt)
              continue;
            gtable[nid][safe_intv.key][seqi] = {nt, __round};
            // the earlies time step to enter position (nx, ny),
            // within the safe interval `intv`
            auto nptr = new_node(nid, nt, seqi,
                                 {safe_intv.tl, safe_intv.tr, safe_intv.key});
            nptr->g = nt;
            nptr->h = hVal(nptr->v, seqt, true_dist) * hw;
            nptr->pa = cptr->id;
            nptr->pa_ptr = cptr;
            if (DEBUG_MLAstar)
              cout << "\t Push:" << *nptr.get() << endl;
            q.push(nptr);
						cnt_gen++;
          }
      }
      // Service action:
      // When the current vertex is a task location, then we can consider to
      // service the task, the transition is: (v,t,i) -> (v,t+service time,i+1)
      // Agent executes the task during [t, nt).
      // So it must satisfiy tr >= nt to ensure the duration is in the
      // safeinterval
      Time nt = cptr->v.t + service_time;
      if (cptr->v.v == seqt[cptr->v.i] && cptr->si.tr > nt) {
        if (gval(cptr->v.v, cptr->si.key, cptr->v.i+1) > nt) {
          auto nptr = new_node(cptr->v.v, nt, seqi + 1,
                               {cptr->si.tl, cptr->si.tr, cptr->si.key});
          nptr->g = nt;
          nptr->h = hVal(nptr->v, seqt, true_dist) * hw;
          nptr->pa = nodes[cptr->pa]->id;
          nptr->pa_ptr = cptr->pa_ptr;
          if (DEBUG_MLAstar)
            cout << "\t [Service Task] Push:" << *nptr.get() << endl;
          q.push(nptr);
        }
      }
    }
    return best;
  }

  inline vector<STState> get_path_fromPtr() {
    vector<STState> res;
    // by shared_ptr
    auto cptr = bestPtr;
    while (cptr) {
      res.push_back(cptr->v);
      cptr = cptr->pa_ptr.lock();
    }
    reverse(res.begin(), res.end());
    return res;
  }

  inline bool validate(const vector<STState> &path) {
    // 1. must no at any vertex in an unsafe interval
    for (const auto &v : path) {
      VID key = v.v;
      if (safeintv_mgr.cstrs.find(key) == safeintv_mgr.cstrs.end())
        continue;
      for (const auto &l : safeintv_mgr.cstrs.at(key)) {
        if (l.tl <= v.t && v.t < l.tr) {
          cerr << "Violate constraint at loc " << v.v << " (" << graph->y(v.v)
               << "," << graph->x(v.v) << "), time " << v.t << endl;
          return false;
        }
      }
    }
    return true;
  }
};

} // namespace compare
