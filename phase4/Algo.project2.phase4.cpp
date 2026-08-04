//========== Algorithm Design and Analysis ==========//
// Project 2 - Phase 4 : Network Reconstruction (Budget-Constrained MST)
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

int n, e, h;
long long B;

struct Cable
{
    int u, v;
    long long w;  // construction cost
    long long mc; // maintenance cost
    bool unharmed;
};
vector<Cable> cables;

// Add costs safely and avoid overflow
long long safeAdd(long long a, long long b)
{
    if (a > LLONG_MAX - b)
        return LLONG_MAX;
    return a + b;
}

// Cables are processed in increasing construction cost
vector<int> order;

long long bestConstruction;
long long bestMaintenance;
vector<int> bestChoice;
vector<int> curChoice;
bool foundSolution;

// Lower bound: complete the current forest using remaining cables,
// ignoring the maintenance budget
long long completionLowerBound(int fromPos, DSU dsuCopy, int edgesNeeded, bool &feasible)
{
    feasible = true;
    long long extra = 0;
    int got = 0;
    for (int pos = fromPos; pos < (int)order.size() && got < edgesNeeded; ++pos)
    {
        const Cable &c = cables[order[pos]];
        if (dsuCopy.unite(c.u, c.v))
        {
            extra = safeAdd(extra, c.w);
            got++;
        }
    }
    if (got < edgesNeeded)
        feasible = false;
    return extra;
}

void branchAndBound(int pos, DSU &dsu, int edgesChosen, long long constructionSoFar, long long maintenanceSoFar)
{
    // Prune only after a real solution has been found
    if (foundSolution && constructionSoFar >= bestConstruction)
        return;

    if (edgesChosen == n - 1)
    {
        // Complete spanning tree
        if (maintenanceSoFar <= B)
        {
            bestConstruction = constructionSoFar;
            bestMaintenance = maintenanceSoFar;
            bestChoice = curChoice;
            foundSolution = true;
        }
        return;
    }

    if (pos == (int)order.size())
        return;

    // Prune if even the lower bound cannot beat the current best
    bool feasible;
    long long lb = completionLowerBound(pos, dsu, n - 1 - edgesChosen, feasible);

    if (!feasible || (foundSolution && safeAdd(constructionSoFar, lb) >= bestConstruction))
        return;

    const Cable &c = cables[order[pos]];

    // Branch 1: include this cable if it does not create a cycle
    {
        DSU dsuCopy = dsu; // try the union on a copy first to check validity
        if (dsuCopy.unite(c.u, c.v))
        {

            curChoice.push_back(order[pos]);
            // Unharmed cables do not count against maintenance budget
            long long newMaint = c.unharmed ? maintenanceSoFar : safeAdd(maintenanceSoFar, c.mc);

            if (newMaint <= B)
            {
                branchAndBound(pos + 1, dsuCopy, edgesChosen + 1, safeAdd(constructionSoFar, c.w), newMaint);
            }
            curChoice.pop_back();
        }
    }

    // Branch 2: exclude this cable
    branchAndBound(pos + 1, dsu, edgesChosen, constructionSoFar, maintenanceSoFar);
}

int main()
{
    cin >> n >> e;
    cables.assign(e, Cable{});

    // Used to find which input cable is marked as unharmed
    map<pair<int, int>, int> edgeIndex;
    for (int i = 0; i < e; ++i)
    {
        int u, v;
        long long w, mc;
        cin >> u >> v >> w >> mc;

        // Invalid city id
        if (u < 1 || u > n || v < 1 || v > n)
        {
            cout << "NO\n";
            return 0;
        }
        cables[i] = Cable{u, v, w, mc, false};
        edgeIndex[{min(u, v), max(u, v)}] = i;
    }

    cin >> h;
    for (int i = 0; i < h; ++i)
    {
        int u, v;
        cin >> u >> v;
        auto it = edgeIndex.find({min(u, v), max(u, v)});
        if (it == edgeIndex.end())
        {

            cout << "NO\n";
            return 0;
        }

        // Mark unharmed cables: zero construction cost
        cables[it->second].w = 0;
        cables[it->second].unharmed = true;
    }

    cin >> B;

    order.resize(e);
    for (int i = 0; i < e; ++i)
        order[i] = i;

    // Branch on cheaper construction cables first
    sort(order.begin(), order.end(), [](int a, int b)
         { return cables[a].w < cables[b].w; });

    bestConstruction = LLONG_MAX;
    bestMaintenance = 0;
    foundSolution = false;

    // Start exact Branch and Bound search
    DSU dsu(n);
    branchAndBound(0, dsu, 0, 0, 0);

    if (!foundSolution)
    {
        cout << "NO\n";
        return 0;
    }

    cout << bestConstruction << "\n";
    cout << bestMaintenance << "\n";
    cout << bestChoice.size() << "\n";
    for (int idx : bestChoice)
        cout << cables[idx].u << " " << cables[idx].v << "\n";

    return 0;
}

// Time Complexity Analysis:
// completionLowerBound: O(e) per call
// Branch and Bound: O(2^e) nodes in the worst case
// Each node may copy DSU and compute a lower bound: O(e + n)
// Overall worst-case time: O(2^e * (e + n))