//========== Algorithm Design and Analysis ==========//
// Project 2 - Phase 3 : Optimal Backup Cables (Branch and Bound)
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

// Kruskal: build the MST from the original cables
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

// Root the MST at node 1 and store parent, depth, and parent-edge id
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

// A backup cable covers all MST edges on the path between its endpoints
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

// Data for the set-cover version of the problem
int numMstEdges;
vector<long long> backupCost;
vector<vector<int>> backupCovers; // backupCovers[i] = list of MST edge ids covered by cable i
vector<pair<int, int>> backupEndpoints;

// Current and best solutions used by Branch and Bound
long long bestCost;
vector<int> bestChoice; // indices of chosen cables in the best solution found
vector<int> curChoice;
bool foundSolution;

// Add costs safely; if overflow happens, keep the value saturated
long long safeAdd(long long a, long long b)
{
    if (a > LLONG_MAX - b)
        return LLONG_MAX;
    return a + b;
}

// For each uncovered MST edge, find the cheapest remaining cable covering it
vector<long long> minCostFrom(int fromIdx, const vector<bool> &covered)
{
    vector<long long> mc(numMstEdges, LLONG_MAX);
    for (int i = fromIdx; i < m; ++i)
        for (int id : backupCovers[i])
            if (!covered[id] && backupCost[i] < mc[id])
                mc[id] = backupCost[i];
    return mc;
}

// Lower bound for the remaining cost.
// We build a greedy independent set of uncovered MST edges.
// Edges in this set cannot be covered together by any remaining cable,
// so each one needs a separate future cable.
long long lowerBoundRemaining(int fromIdx, const vector<bool> &covered, bool &feasible)
{
    feasible = true;
    vector<long long> mc = minCostFrom(fromIdx, covered);

    vector<int> uncovered;
    for (int idEdge = 0; idEdge < numMstEdges; ++idEdge)
    {
        if (!covered[idEdge])
        {
            if (mc[idEdge] == LLONG_MAX)
            {
                feasible = false;
                return 0;
            }
            uncovered.push_back(idEdge);
        }
    }
    if (uncovered.empty())
        return 0;

    // Try expensive uncovered edges first to get a tighter lower bound
    sort(uncovered.begin(), uncovered.end(),
         [&](int x, int y)
         { return mc[x] > mc[y]; });

    vector<bool> inIndependent(numMstEdges, false);
    long long lb = 0;
    for (int e1 : uncovered)
    {
        bool conflictsWithSet = false;
        for (int i = fromIdx; i < m && !conflictsWithSet; ++i)
        {
            bool coversE1 = false;
            for (int id : backupCovers[i])
                if (id == e1)
                {
                    coversE1 = true;
                    break;
                }
            if (!coversE1)
                continue;

            for (int id : backupCovers[i])
            {
                if (id != e1 && !covered[id] && inIndependent[id])
                {
                    conflictsWithSet = true;
                    break;
                }
            }
        }
        if (!conflictsWithSet)
        {
            inIndependent[e1] = true;
            lb = safeAdd(lb, mc[e1]);
        }
    }
    return lb;
}

// Exact search over backup cables: include or exclude each cable
void branchAndBound(int idx, vector<bool> &covered, int coveredCount, long long costSoFar)
{

    // Prune if this branch is already no better than the best answer
    if (costSoFar >= bestCost)
        return;
    // All MST edges are covered: update the best solution
    if (coveredCount == numMstEdges)
    {
        // feasible complete cover, and strictly better than current best
        bestCost = costSoFar;
        bestChoice = curChoice;
        foundSolution = true;
        return;
    }
    // No more cables to decide
    if (idx == m)
        return;

    bool feasible;
    long long lb = lowerBoundRemaining(idx, covered, feasible);
    if (!feasible || safeAdd(costSoFar, lb) >= bestCost)
        return; // cannot possibly beat current best (or cannot finish at all)

    // Branch 1: include cable idx, only if it covers something new
    {
        int newlyCovered = 0;
        vector<int> toFlip;
        for (int id : backupCovers[idx])
            if (!covered[id])
            {
                covered[id] = true;
                toFlip.push_back(id);
                newlyCovered++;
            }

        if (newlyCovered > 0)
        {
            curChoice.push_back(idx);
            branchAndBound(idx + 1, covered, coveredCount + newlyCovered, safeAdd(costSoFar, backupCost[idx]));
            curChoice.pop_back();
        }

        for (int id : toFlip)
            covered[id] = false;
    }

    // Branch 2: exclude cable idx
    branchAndBound(idx + 1, covered, coveredCount, costSoFar);
}

// Use the Phase-2 greedy heuristic only to get an initial upper bound
void seedWithGreedy()
{
    vector<bool> covered(numMstEdges, false);
    vector<bool> used(m, false);
    int coveredCount = 0;
    long long totalCost = 0;
    vector<int> choice;

    while (coveredCount < numMstEdges)
    {
        int best = -1;
        long long bestC = 0, bestCov = 0; // only meaningful once best != -1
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

            if (best == -1)
            {
                best = i;
                bestC = backupCost[i];
                bestCov = newCov;
                continue;
            }
            __int128 lhs = (__int128)backupCost[i] * bestCov;
            __int128 rhs = (__int128)bestC * newCov;
            if (lhs < rhs)
            {
                best = i;
                bestC = backupCost[i];
                bestCov = newCov;
            }
        }
        if (best == -1)
            return; // shouldn't happen, feasibility was already checked
        used[best] = true;
        for (int id : backupCovers[best])
            if (!covered[id])
            {
                covered[id] = true;
                coveredCount++;
            }
        totalCost = safeAdd(totalCost, backupCost[best]);
        choice.push_back(best);
    }

    bestCost = totalCost;
    bestChoice = choice;
    foundSolution = true;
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

    vector<pair<int, int>> mstEdges;
    kruskal(mstEdges);
    // If the original graph is disconnected, no MST exists
    if ((int)mstEdges.size() != n - 1)
    {

        cout << "NO\n";
        return 0;
    }

    buildTree(mstEdges);
    numMstEdges = (int)mstEdges.size();
    // Read backup cables and precompute which MST edges each one covers
    cin >> m;
    backupCost.assign(m, 0);
    backupCovers.assign(m, {});
    backupEndpoints.assign(m, {0, 0});

    for (int i = 0; i < m; ++i)
    {
        int a, b;
        long long c;
        cin >> a >> b >> c;

        if (a < 1 || a > n || b < 1 || b > n)
        {
            cout << "NO\n";
            return 0;
        }
        backupEndpoints[i] = {a, b};
        backupCost[i] = c;
        backupCovers[i] = pathEdges(a, b);
    }

    {
        vector<bool> anyCover(numMstEdges, false);
        for (int i = 0; i < m; ++i)
            for (int id : backupCovers[i])
                anyCover[id] = true;
        for (int idEdge = 0; idEdge < numMstEdges; ++idEdge)
        {
            if (!anyCover[idEdge])
            {
                cout << "NO\n";
                return 0;
            }
        }
    }
    // Start with a greedy upper bound, then improve it by Branch and Bound
    bestCost = LLONG_MAX;
    foundSolution = false;
    seedWithGreedy();
    vector<bool> covered(numMstEdges, false);
    branchAndBound(0, covered, 0, 0);

    if (!foundSolution)
    {
        cout << "NO\n";
        return 0;
    }

    cout << "YES\n";
    cout << bestCost << "\n";
    cout << bestChoice.size() << "\n";
    for (int i : bestChoice)
        cout << backupEndpoints[i].first << " " << backupEndpoints[i].second << "\n";

    return 0;
}

// Time Complexity Analysis:
// Kruskal: O(E log E)
// pathEdges for all backup cables: O(mn)
// seedWithGreedy: O(m n^2)
// lowerBoundRemaining: O(m n^2) per call
// Branch and Bound: O(2^m) nodes in the worst case
// Overall worst-case time: O(2^m * m * n^2)
// Pruning and the greedy upper bound make it much faster on typical inputs