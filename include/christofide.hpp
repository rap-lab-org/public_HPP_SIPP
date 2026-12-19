#include "SIPP.hpp"
#include "blossom.hpp"
#include <algorithm>
#include <cassert>
#include <functional>
#include <queue>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>
namespace raplab {
namespace heuristic {
using namespace std;
using Mat = vector<vector<long>>;

inline vector<vector<int>> calc_adj(const vector<int> &pa) {
  vector<vector<int>> adj(pa.size(), vector<int>(pa.size(), 0));
  for (int i = 0; i < pa.size(); i++)
    if (pa[i] != -1) {
      adj[i][pa[i]]++;
      adj[pa[i]][i]++;
    }
  return adj;
}

inline vector<int> calc_dgr(const vector<int> &pa) {
  vector<int> dgr(pa.size(), 0);
  for (int i = 0; i < pa.size(); i++)
    if (pa[i] != -1) {
      dgr[i]++;
      dgr[pa[i]]++;
    }
  return dgr;
}

inline void mst(const Mat &mat, vector<int> &pa) {
  // vector<int> flag(adj.size());
  // for (int i=0; i<flag.size(); i++) flag[i] = i;
  using Item = pair<long, pair<int, int>>;
  int N = pa.size();
  priority_queue<Item, vector<Item>, greater<Item>> q;
  long long tset = 0;
  // long cost = 0;
  q.push({0, {-1, 0}});

  while (!q.empty()) {
    auto item = q.top();
    q.pop();
    long d = item.first;
    int v = item.second.second;
    if (tset & (1 << v))
      continue;
    tset |= 1 << v;
    pa[v] = item.second.first;
    // if (pa[v] != -1) {
    //   cost += mat[v][pa[v]];
    //   cout << "link: " << v << " " << pa[v] << ", cost:" << mat[v][pa[v]]
    //        << ", tot:" << cost << endl;
    // }
    for (int i = 0; i < N; i++)
      if ((tset & (1 << i)) == 0) {
        q.push({mat[v][i], {v, i}});
      }
  }
}

inline vector<pair<int, int>>
min_weight_perfect_match(const Mat &mat, const vector<int> &S, int k) {
  // k is the number of fixed endpoints, create 2-k dummpy verticves to make 2-k
  // vertices are unmatched.
  static const long MAXL = 10000;
  auto res = vector<pair<int, int>>();
  int n = S.size();
  // 2-k dummy nodes
  raplab::algo::Blossom<long> b(n + 2 - k);

  // weight of dummy vertices is non-zero and "greater" than any other weight
  // this forces the fixed k vertices to match dummy vertices
  for (int i = 0; i < n; i++) {
    for (int j = n; j < n + 2 - k; j++) {
      b.g[i][j].w = MAXL;
      b.g[j][i].w = MAXL;
    }
  }
  // weight of other edges are from the cost matrix
  for (int i = 0; i < n; i++) {
    for (int j = 0; j < n; j++)
      if (j != n) {
        b.g[i][j].w = MAXL - mat[S[i]][S[j]];
      }
  }
  b.weight_blossom();
  for (int i = 0; i < n; i++) {
    int j = b.match[i];
    // j = 1 means not matched
    // j >= n means matched a dummy vertex
    // j <= i means the (i, j) has been added to res
    if (j != -1 && j < n && j > i) {
      res.push_back({S[i], S[j]});
    }
  }
  return res;
}

inline void eularian_path(int v, int n, vector<vector<int>> &to_visit,
                          vector<int> &nodes) {
  for (int u = 0; u < n; u++) {
    if (to_visit[u][v] > 0 && u != v) {
      to_visit[u][v]--;
      to_visit[v][u]--;
      eularian_path(u, n, to_visit, nodes);
      nodes.push_back(u);
    }
  }
}

inline vector<int> hamiltonian_path(const vector<int> &eularian) {
  vector<int> res;
  set<int> visited;
  res.push_back(eularian.front());
  visited.insert(eularian.front());
  for (int i = 1; i < eularian.size(); i++) {
    int u = eularian[i];
    if (visited.count(u))
      continue;
    res.push_back(u);
    visited.insert(u);
  }
  return res;
}

inline bool should_rm_for_eularian(const vector<pair<int, int>> &matched,
                                   const vector<int> &dgr, const vector<int> &S,
                                   int k) {

  // remove an arbitrary edge if:
  // - there is only one fixed endpoint (k=1), denoted as v0
  // - v0 in S
  // - v0 is matched with dummy vertices

  if (k != 1)
    return false;
  for (auto v : S)
    if (v == 0) {
      // v0 in S
      for (const auto &e : matched) {
        // matched with non-dummy vertex
        if (e.first == 0 || e.second == 0)
          return false;
      }
      return true;
    }
  return false;
}

inline long christofides(const Mat &mat, vector<int> &hpath, int k = 1) {
  // Christofides heuristic for Hamiltonian path in undirected graph
  // - k=0, no fixed endpoints
  // - k=1, one fixed endpoint. The path starts from 0, and visits other
  // vertices
  // - k=2, two fixed endpoint. The parts starts from 0, ends at 1, and visits
  // other vertices ref: https://ir.cwi.nl/pub/2347/2347D.pdf

  if (k != 1) {
    // only implement the k=1 version
    throw runtime_error("Only support k=1");
    return -1;
  }

  long res = 0;
  vector<int> pa(mat.size(), -1);
  // step 1: compute minimum spanning tree
  mst(mat, pa);

  // step 2: determine set S, vertices in S if
  // - the fixed endpoint with even degres
  // - nofixed endpoints with odd degress
  auto dgr = calc_dgr(pa);
  vector<int> S;
  S.reserve(pa.size());
  if (k >= 1 && dgr[0] % 2 == 0)
    S.push_back(0);
  if (k == 2 && dgr[1] % 2 == 0)
    S.push_back(1);
  for (int i = k; i < pa.size(); i++)
    if (dgr[i] % 2) {
      S.push_back(i);
    }
  vector<pair<int, int>> ematched = min_weight_perfect_match(mat, S, k);
  auto adj = calc_adj(pa);
  for (auto &e : ematched) {
    adj[e.first][e.second]++;
    adj[e.second][e.first]++;
    dgr[e.first]++;
    dgr[e.second]++;
  }

  // step 3: build eularin path
  if (should_rm_for_eularian(ematched, dgr, S, k)) {
    // remove the max weight edge (even the paper mentioned we can remove 'arbitrary' edge)
		int max_i = -1;
		for (int i=0; i<adj[0].size(); i++) if (adj[0][i]) {
			if (max_i == -1 || mat[0][i] > mat[0][max_i])
				max_i = i;
		}
		assert (max_i != -1);
		adj[0][max_i]--;
		adj[max_i][0]--;
		dgr[0]--;
		dgr[max_i]--;
		assert(dgr[0] > 0 && dgr[max_i] > 0);
  }
  vector<vector<int>> to_visit = adj;
  vector<int> nodes;
  eularian_path(0, to_visit.size(), to_visit, nodes);
  nodes.push_back(0);
  reverse(nodes.begin(), nodes.end());

  // step 4
  hpath = hamiltonian_path(nodes);
  // if (hpath.size() != pa.size()) {
    // cout << "Mat:" << endl;
    // for (auto &vs : mat) {
    //   for (auto &v : vs)
    //     cout << " " << v;
    //   cout << endl;
    // }
    //
    // cout << "Pa: " << endl;
    // for (int i = 0; i < pa.size(); i++)
    //   cout << "pa[" << i << "] = " << pa[i] << endl;
    // calc_adj(pa);
    // assert(false);
  // }
  // assert(hpath.size() == adj.size());
  for (int i = 1; i < hpath.size(); i++) {
    int u = hpath[i - 1], v = hpath[i];
    res += mat[u][v];
  }
  return res;
}

} // namespace heuristic
}; // namespace raplab
