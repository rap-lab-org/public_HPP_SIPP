#include <vector>
#include <queue>
namespace raplab {
namespace algo {
using namespace std;
using i64 = long long;
const i64 inf = 1e18;
struct edge {
    int u, v, w;
    edge() {}
    edge(int u, int v, int w) : u(u), v(v), w(w) {}
};

// Assumption: 
// Graph si weighted undirected
// Find max weighted matching
// from: https://uoj.ac/submission/754453
template <typename T>
struct Blossom {
    int n;
    int n_x;

    vector<vector<edge>> g; 
    vector<int> match, st, pa, S, slack, vis;
    vector<T> lab;
    vector<vector<int>> flower;
    vector<vector<int>> flower_from;
    queue<int> q;

    Blossom(int n_) : n(n_) {
        n_x = n;
        g.assign(n * 2, vector<edge>(n * 2, edge(0, 0, 0)));
        lab.assign(n * 2, 0);
        match.assign(n * 2, -1);
        st.assign(n * 2, -1);
        pa.assign(n * 2, -1);
        S.assign(n * 2, -1);
        slack.assign(n * 2, -1);
        vis.assign(n * 2, 0);
        flower.assign(n * 2, vector<int>());
        flower_from.assign(n * 2, vector<int>(n, -1));
        for (int i = 0; i < n; i++) {
            st[i] = i;
            flower[i].clear();
        }
        init();
    }

    void init() {
        for (int u = 0; u < n; u++)
            for (int v = 0; v < n; v++)
                g[u][v] = edge(u, v, 0);
    }

    T e_delta(const edge &e) {
        return lab[e.u] + lab[e.v] - 2 * e.w;
    }

    void update_slack(int u, int x) {
        if (slack[x] == -1 || e_delta(g[u][x]) < e_delta(g[slack[x]][x]))
            slack[x] = u;
    }

    void set_slack(int x) {
        slack[x] = -1;
        for (int u = 0; u < n; u++) {
            if (g[u][x].w > 0 && st[u] != x && S[st[u]] == 0)
                update_slack(u, x);
        }
    }

    void q_push(int x) {
        if (x < n) q.push(x);
        else {
            for (int v : flower[x]) q_push(v);
        }
    }

    void set_st(int x, int b) {
        st[x] = b;
        if (x >= n) {
            for (int v : flower[x]) set_st(v, b); 
        }
    }

    int get_pr(int b, int xr) {
        int pr = find(flower[b].begin(), flower[b].end(), xr) - flower[b].begin();
        if (pr & 1) {
            reverse(flower[b].begin() + 1, flower[b].end());
            return (int)flower[b].size() - pr;
        } else return pr;
    }

    void set_match(int u, int v) {
        match[u] = g[u][v].v;
        if (u >= n) { 
            edge e = g[u][v];
            int xr = flower_from[u][e.u];
            int pr = get_pr(u, xr);
            for (int i = 0; i < pr; i++) set_match(flower[u][i], flower[u][i ^ 1]);
            set_match(xr, v);
            rotate(flower[u].begin(), flower[u].begin() + pr, flower[u].end());
        }
    }

    void augment(int u, int v) {
        for (;;) {
            int xnv = (match[u] == -1 ? -1 : st[match[u]]);
            set_match(u, v);
            if (xnv == -1 || pa[xnv] == -1) return;
            set_match(xnv, st[pa[xnv]]);
            u = st[pa[xnv]];
            v = xnv;
        }
    }

    int get_lca(int u, int v) {
        static int t = 0;
        t++;
        while(u != -1 || v != -1) {
            if(u != -1) {
                if (vis[u] == t) return u;
                vis[u] = t;
                if (match[u] == -1) u = -1;
                else {
                    u = st[match[u]];
                    if (u != -1 && pa[u] != -1) u = st[pa[u]];
                }
            }
            swap(u, v);
        }
        return -1;
    }

    void add_blossom(int u, int lca, int v) {
        int b = n;
        while (b < n_x && st[b] != -1) b++;
        if (b >= n_x) n_x++;
        lab[b] = 0;
        S[b] = 0;
        match[b] = match[lca];
        flower[b].clear();
        flower[b].push_back(lca);
        for (int x = u, y; x != lca; x = st[pa[y]]) {
            flower[b].push_back(x);
            y = st[match[x]];
            flower[b].push_back(y);
            q_push(y);
        }
        reverse(flower[b].begin() + 1, flower[b].end());
        for (int x = v, y; x != lca; x = st[pa[y]]) {
            flower[b].push_back(x);
            y = st[match[x]];
            flower[b].push_back(y);
            q_push(y);
        }
        set_st(b, b);
        for (int x = 0; x < n_x; x++) {
            g[b][x].w = 0;
            g[x][b].w = 0;
        }
        for (int x = 0; x < n; x++) flower_from[b][x] = -1;
        for (int i = 0; i < flower[b].size(); i++) {
            int xs = flower[b][i];
            for (int x = 0; x < n_x; x++) {
                if (g[b][x].w == 0 || e_delta(g[xs][x]) < e_delta(g[b][x])) {
                    g[b][x] = g[xs][x];
                    g[x][b] = g[x][xs];
                }
            }
            for (int x = 0; x < n; x++) {
                if (flower_from[xs][x] != -1) flower_from[b][x] = xs;
            }
        }
        set_slack(b);
    }

    void expand_blossom(int b) {
        for (int v : flower[b]) set_st(v, v);
        int xr = flower_from[b][g[b][pa[b]].u];
        int pr = get_pr(b, xr);
        for (int i = 0; i < pr; i += 2) {
            int xs = flower[b][i];
            int xns = flower[b][i + 1];
            pa[xs] = g[xns][xs].u;
            S[xs] = 1;
            S[xns] = 0;
            slack[xs] = -1;
            set_slack(xns);
            q_push(xns);
        }
        S[xr] = 1;
        pa[xr] = pa[b];
        for (int i = pr + 1; i < flower[b].size(); i++) {
            int xs = flower[b][i];
            S[xs] = -1;
            set_slack(xs);
        }
        st[b] = -1;
    }

    bool on_found_edge(const edge &e) {
        int u = st[e.u], v = st[e.v];
        if (S[v] == -1) {
            pa[v] = e.u;
            S[v] = 1;
            int nu = (match[v] == -1 ? -1 : st[match[v]]);
            slack[v] = -1;
            if (nu != -1) {
                slack[nu] = -1;
                S[nu] = 0;
                q_push(nu);
            }
        } else if (S[v] == 0) {
            int l = get_lca(u, v);
            if (l == -1) {  
                augment(u, v);
                augment(v, u);
                return true;
            } else {
                add_blossom(u, l, v);
            }
        }
        return false;
    }

    bool matching() {
        for (int i = 0; i < n_x; i++) slack[i] = -1, S[i] = -1;
        while (!q.empty()) q.pop();
        for (int x = 0; x < n_x; x++) {
            if (st[x] == x && match[x] == -1) {
                pa[x] = -1;
                S[x] = 0;
                q_push(x);
            }
        }
        if (q.empty()) return false;
        for (;;) {
            while (!q.empty()) {
                int u = q.front();
                q.pop();
                if (S[st[u]] == 1) continue;
                for (int v = 0; v < n; v++) {
                    if (g[u][v].w > 0 && st[u] != st[v]) {
                        if (e_delta(g[u][v]) == 0) {
                            if (on_found_edge(g[u][v]))
                                return true;
                        } else
                            update_slack(u, st[v]);
                    }
                }
            }
            T d = inf;
            for (int u = 0; u < n; u++) {
                if (S[st[u]] == 0)
                    d = min(d, lab[u]);
            }
            for (int b = n; b < n_x; b++) {
                if (st[b] == b && S[b] == 1)
                    d = min(d, lab[b] / 2);
            }
            for (int x = 0; x < n_x; x++) {
                if (st[x] == x && slack[x] != -1) {
                    if (S[x] == -1)
                        d = min(d, e_delta(g[slack[x]][x]));
                    else if (S[x] == 0)
                        d = min(d, e_delta(g[slack[x]][x]) / 2);
                }
            }
            for (int u = 0; u < n; u++) {
                if (S[st[u]] == 0) {
                    if (lab[u] == d) return false;
                    lab[u] -= d;
                } else if (S[st[u]] == 1)
                    lab[u] += d;
            }
            for (int b = n; b < n_x; b++) {
                if (st[b] == b) {
                    if (S[st[b]] == 0) lab[b] += d * 2;
                    else if (S[st[b]] == 1) lab[b] -= d * 2;
                }
            }
            while(!q.empty()) q.pop();
            for (int x = 0; x < n_x; x++) {
                if (st[x] == x && slack[x] != -1 && st[slack[x]] != x && e_delta(g[slack[x]][x]) == 0)
                    if (on_found_edge(g[slack[x]][x])) return true;
            }
            for (int b = n; b < n_x; b++) {
                if (st[b] == b && S[b] == 1 && lab[b] == 0)
                    expand_blossom(b);
            }
        }
        return false;
    }

    inline pair<T, int> weight_blossom() {
        for (int i = 0; i < n; i++)
            match[i] = -1;
        n_x = n;
        int n_matches = 0;
        T tot_weight = 0;
        for (int i = 0; i < n; i++) {
            st[i] = i;
            flower[i].clear();
        }
        int w_max = 0;
        for (int u = 0; u < n; u++)
            for (int v = 0; v < n; v++) {
                flower_from[u][v] = (u == v ? u : -1);
                w_max = max(w_max, g[u][v].w);
            }
        for (int u = 0; u < n; u++)
            lab[u] = w_max;
        while (matching()) n_matches++;
        for (int u = 0; u < n; u++) {
            if (match[u] != -1 && match[u] < u)
                tot_weight += g[u][match[u]].w;
        }
        return {tot_weight, n_matches};
    }
};

}
}
