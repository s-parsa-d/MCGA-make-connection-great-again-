//========== Algorithm Design and Analysis ==========//
// Project 2 - Phase 2 : Backup Cables (Greedy Set Cover)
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

int n, e, m;
vector<pair<long long, pair<int, int>>> edges; // {w, {u, v}}
vector<vector<pair<int, int>>> tree;           // tree[u] = {v, edge_id}

// Kruskal: build the MST from phase 1 and record which edge id connects each tree link
long long kruskal(vector<pair<int, int>> &mstEdges)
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
            mstEdges.push_back({u, v});
        }
    }
    return cost;
}

// parent / depth / edge-to-parent-id, built once by BFS from root 1
vector<int> par, dep, parEdgeId;

void buildTree(vector<pair<int, int>> &mstEdges)
{
    tree.assign(n + 1, {});
    for (int id = 0; id < (int)mstEdges.size(); ++id)
    {
        auto [u, v] = mstEdges[id];
        tree[u].push_back({v, id});
        tree[v].push_back({u, id});
    }

    par.assign(n + 1, 0);
    dep.assign(n + 1, 0);
    parEdgeId.assign(n + 1, -1);

    vector<bool> vis(n + 1, false);
    queue<int> q;
    q.push(1);
    vis[1] = true;
    while (!q.empty())
    {
        int u = q.front();
        q.pop();
        for (auto &[v, id] : tree[u])
        {
            if (!vis[v])
            {
                vis[v] = true;
                par[v] = u;
                dep[v] = dep[u] + 1;
                parEdgeId[v] = id;
                q.push(v);
            }
        }
    }
}

// edge ids on the tree path between a and b (climb both up to their LCA)
vector<int> pathEdges(int a, int b)
{
    vector<int> res;
    while (dep[a] > dep[b])
    {
        res.push_back(parEdgeId[a]);
        a = par[a];
    }
    while (dep[b] > dep[a])
    {
        res.push_back(parEdgeId[b]);
        b = par[b];
    }
    while (a != b)
    {
        res.push_back(parEdgeId[a]);
        res.push_back(parEdgeId[b]);
        a = par[a];
        b = par[b];
    }
    return res;
}

int main()
{
    cin >> n >> e;
    for (int i = 0; i < e; ++i)
    {
        int u, v;
        long long w;
        cin >> u >> v >> w;
        edges.push_back({w, {u, v}});
    }

    vector<pair<int, int>> mstEdges; // mstEdges[id] = {u, v}, n-1 entries
    kruskal(mstEdges);

    if ((int)mstEdges.size() != n - 1)
    {
        cout << "NO\n";
        return 0;
    }

    buildTree(mstEdges);

    int numMstEdges = (int)mstEdges.size(); // = n - 1

    cin >> m;
    // for each backup cable: its cost and the list of MST-edge-ids it covers
    vector<long long> backupCost(m);
    vector<vector<int>> backupCovers(m);
    vector<pair<int, int>> backupEndpoints(m);

    for (int i = 0; i < m; ++i)
    {
        int a, b;
        long long c;
        cin >> a >> b >> c;
        backupEndpoints[i] = {a, b};
        backupCost[i] = c;
        backupCovers[i] = pathEdges(a, b);
    }

    vector<bool> covered(numMstEdges, false);
    int coveredCount = 0;
    vector<bool> used(m, false);

    long long totalCost = 0;
    vector<pair<int, int>> chosen;

    while (coveredCount < numMstEdges)
    {
        int best = -1;
        long long bestCost = -1, bestCov = -1; // best ratio = bestCost / bestCov

        for (int i = 0; i < m; ++i)
        {
            if (used[i])
                continue;
            long long newCov = 0;
            for (int id : backupCovers[i])
                if (!covered[id])
                    newCov++;
            if (newCov == 0)
                continue;

            __int128 lhs = (__int128)backupCost[i] * bestCov;
            __int128 rhs = (__int128)bestCost * newCov;
            if (best == -1 || lhs < rhs)
            {
                best = i;
                bestCost = backupCost[i];
                bestCov = newCov;
            }
        }

        if (best == -1)
        {
            cout << "NO\n";
            return 0;
        }

        used[best] = true;
        for (int id : backupCovers[best])
        {
            if (!covered[id])
            {
                covered[id] = true;
                coveredCount++;
            }
        }
        totalCost += backupCost[best];
        chosen.push_back(backupEndpoints[best]);
    }

    cout << "YES\n";
    cout << totalCost << "\n";
    cout << chosen.size() << "\n";
    for (auto &[u, v] : chosen)
        cout << u << " " << v << "\n";

    return 0;
}

// Time Complexity Analysis:
// Kruskal: O(E log E)
// pathEdges for all backup cables: O(mn)
// Greedy: O(min(m,n) * m * n), since each round scans all cables
// Overall: O(E log E + min(m,n) * m * n)
// Simple worst-case bound: O(E log E + m * n^2)