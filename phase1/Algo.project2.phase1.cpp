//========== Algorithm Design and Analysis ==========//
// Project 2 - Phase 1 : MST
// Team Members : Fatemeh Abshang , Parsa Daroudi
// Instructor : Dr. Ghanbari

#include <bits/stdc++.h>
using namespace std;
struct DSU
{
    vector<int> par, rnk;
    DSU(int n) : par(n + 1), rnk(n + 1, 0)
    {
        for (int i = 0; i <= n; ++i)
            par[i] = i;
    }
    int find(int x)
    {
        if (par[x] != x)
            par[x] = find(par[x]);
        return par[x];
    }
    bool unite(int x, int y)
    {
        x = find(x);
        y = find(y);
        if (x == y)
            return false;
        if (rnk[x] < rnk[y])
            swap(x, y);
        par[y] = x;
        if (rnk[x] == rnk[y])
            rnk[x]++;
        return true;
    }
};
int n, e;
vector<pair<long long, pair<int, int>>> edges; // {w, {u, v}}
vector<vector<pair<int, long long>>> adj;
// Kruskal: sort edges by weight, add edge if it doesn't close a cycle
long long kruskal(vector<pair<int, int>> &chosen)
{
    sort(edges.begin(), edges.end());
    DSU dsu(n);
    long long cost = 0;
    for (auto &[w, uv] : edges)
    {
        auto [u, v] = uv;
        if (dsu.unite(u, v))
        {
            cost += w;
            chosen.push_back({u, v});
        }
    }
    return cost;
}
// Prim: grow tree from node 1, always take cheapest edge to an outside node
long long prim(vector<pair<int, int>> &chosen)
{
    vector<bool> vis(n + 1, false);
    // {w, {from, to}}
    priority_queue<pair<long long, pair<int, int>>, vector<pair<long long, pair<int, int>>>, greater<>> pq;
    vis[1] = true;
    for (auto &[v, w] : adj[1])
        pq.push({w, {1, v}});
    long long cost = 0;
    while (!pq.empty() && (int)chosen.size() < n - 1)
    {
        auto [w, uv] = pq.top();
        auto [u, v] = uv;
        pq.pop();
        if (vis[v])
            continue;
        vis[v] = true;
        cost += w;
        chosen.push_back({u, v});
        for (auto &[nxt, nw] : adj[v])
            if (!vis[nxt])
                pq.push({nw, {v, nxt}});
    }
    return cost;
}
int main(int argc, char *argv[])
{
    cin >> n >> e;
    adj.assign(n + 1, {});
    for (int i = 0; i < e; ++i)
    {
        int u, v;
        long long w;
        cin >> u >> v >> w;
        edges.push_back({w, {u, v}});
        adj[u].push_back({v, w});
        adj[v].push_back({u, w});
    }
    // default: Kruskal. run with arg "prim" to use Prim instead
    bool usePrim = (argc > 1 && string(argv[1]) == "prim");
    vector<pair<int, int>> chosen;
    long long cost = usePrim ? prim(chosen) : kruskal(chosen);

    // safety check: graph must connect all n cities (problem guarantees this,
    // but we fail loudly instead of printing a partial/wrong tree just in case)

    if ((int)chosen.size() != n - 1)
    {
        cerr << "ERROR: graph is disconnected, cannot build spanning tree\n";
        return 1;
    }
    cout << cost << "\n";
    cout << chosen.size() << "\n";
    for (auto &[u, v] : chosen)
        cout << u << " " << v << "\n";
    return 0;
}

// Time Complexity Analysis:
// Kruskal: O(E log E) for sort + O(E) DSU ops (near O(1) each) => O(E log E)
// Prim   : O(E log V) using a binary heap
// for this problem (sparse edge-list input) Kruskal is the more natural fit
// and is used as the default.