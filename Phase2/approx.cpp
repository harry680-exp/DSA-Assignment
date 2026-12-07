#include "approx.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <queue>

// ---------------------------------------------------------------------------
// Landmark selection: farthest-point. Start from node 0, then repeatedly add
// the node whose distance to the nearest chosen landmark is largest. Spread-out
// landmarks give tighter bounds for most source-target pairs.
// ---------------------------------------------------------------------------
void ApproxEngine::prepare(const Graph& g) {
    if (builtVersion_ == g.version() && !landmarks_.empty()) return;
    builtVersion_ = g.version();
    landmarks_.clear();
    fromL_.clear();
    toL_.clear();

    const int n = g.numNodes();
    if (n == 0) return;
    const int want = std::min(numLandmarks_, n);
    std::vector<double> nearest(n, INF);

    int next = 0;
    for (int i = 0; i < want; ++i) {
        landmarks_.push_back(next);
        fromL_.push_back(g.distancesFrom(next, Mode::DISTANCE, false));
        toL_.push_back(g.distancesFrom(next, Mode::DISTANCE, true));

        // Undirected-ish spread measure: min of both directions.
        int far = -1;
        double farD = -1;
        for (int v = 0; v < n; ++v) {
            double d = std::min(fromL_.back()[v], toL_.back()[v]);
            nearest[v] = std::min(nearest[v], d);
            // Unreached nodes (INF) are the best next landmark: they cover a
            // part of the graph no landmark reaches yet.
            double key = nearest[v] == INF ? 1e300 : nearest[v];
            if (key > farD && std::find(landmarks_.begin(), landmarks_.end(), v) == landmarks_.end()) {
                farD = key;
                far = v;
            }
        }
        if (far < 0) break;
        next = far;
    }
}

// h(v) = max over landmarks of max(d(L,t) - d(L,v), d(v,L) - d(t,L)).
// Both terms follow from the triangle inequality, so h never overestimates.
double ApproxEngine::lowerBound(int v, int t) const {
    double h = 0;
    for (size_t i = 0; i < landmarks_.size(); ++i) {
        double a = fromL_[i][t], b = fromL_[i][v];
        if (a < INF && b < INF) h = std::max(h, a - b);
        double c = toL_[i][v], d = toL_[i][t];
        if (c < INF && d < INF) h = std::max(h, c - d);
    }
    return h;
}

double ApproxEngine::landmarkEstimate(int s, int t) const {
    if (s == t) return 0;
    double best = INF;
    for (size_t i = 0; i < landmarks_.size(); ++i)
        if (toL_[i][s] < INF && fromL_[i][t] < INF) best = std::min(best, toL_[i][s] + fromL_[i][t]);
    if (best < INF) return best;
    double lb = lowerBound(s, t);
    return lb > 0 ? lb : -1;
}

// Best guess without searching: straight-line distance times the typical
// detour factor, kept inside the landmark bounds [lower, upper].
double ApproxEngine::estimate(int s, int t, double straightMetres, std::vector<double>& detour) const {
    if (s == t) return 0;
    double upper = INF;
    for (size_t i = 0; i < landmarks_.size(); ++i)
        if (toL_[i][s] < INF && fromL_[i][t] < INF) upper = std::min(upper, toL_[i][s] + fromL_[i][t]);
    double lower = lowerBound(s, t);
    if (upper == INF && lower <= 0) return -1;  // probably unreachable
    double guess = upper;
    if (!detour.empty()) {
        // Median detour factor. After the search phase no samples are added,
        // so the vector is already partitioned and this is cheap.
        auto mid = detour.begin() + detour.size() / 2;
        std::nth_element(detour.begin(), mid, detour.end());
        guess = *mid * straightMetres;
    }
    if (guess == INF) guess = lower;
    return std::max(lower, std::min(upper, guess));
}

double ApproxEngine::weightedAStar(const Graph& g, int s, int t, double eps,
                                   std::chrono::steady_clock::time_point deadline) const {
    if (s == t) return 0;
    int pops = 0;
    const double w = 1.0 + std::max(0.0, eps);
    const int n = g.numNodes();
    std::vector<double> dist(n, INF);
    std::vector<char> closed(n, 0);
    using QI = std::pair<double, int>;
    std::priority_queue<QI, std::vector<QI>, std::greater<QI>> pq;
    dist[s] = 0;
    pq.push({w * lowerBound(s, t), s});
    while (!pq.empty()) {
        int u = pq.top().second;
        pq.pop();
        if (closed[u]) continue;
        // Give up (caller falls back to an estimate) if the batch deadline passes.
        if ((++pops & 255) == 0 && std::chrono::steady_clock::now() >= deadline) return -2;
        closed[u] = 1;
        if (u == t) return dist[t];
        for (int e : g.incident(u)) {
            int v = g.other(e, u);
            if (v < 0 || closed[v]) continue;
            double nd = dist[u] + g.edge(e).length;
            if (nd < dist[v]) {
                dist[v] = nd;
                pq.push({nd + w * lowerBound(v, t), v});
            }
        }
    }
    return -1;
}

// ---------------------------------------------------------------------------
// Batch handler. The spec scores 0 if the whole batch overruns its budget, so
// search stops at 60% of the budget (checked inside the search too) and the
// rest are answered by the instant estimate in microseconds each.
// ---------------------------------------------------------------------------
json approxShortestPaths(const Graph& g, ApproxEngine& engine, const json& ev) {
    using clock = std::chrono::steady_clock;
    const auto start = clock::now();
    engine.prepare(g);

    const double budgetMs = ev.value("time_budget_ms", 1000.0);
    const double errPct = ev.value("acceptable_error_pct", 5.0);
    // Use most, but not all, of the allowed error: rounding elsewhere is safe.
    const double eps = std::max(0.0, errPct / 100.0 * 0.9);
    const double searchCutoffMs = 0.6 * budgetMs;
    const auto searchDeadline = start + std::chrono::microseconds(static_cast<long long>(searchCutoffMs * 1000));

    // Straight-line metres between two nodes (flat-earth approximation).
    auto straight = [&](int a, int b) {
        const double mPerDeg = 111320.0;
        double lat0 = (g.node(a).lat + g.node(b).lat) / 2 * M_PI / 180.0;
        double dy = (g.node(a).lat - g.node(b).lat) * mPerDeg;
        double dx = (g.node(a).lon - g.node(b).lon) * mPerDeg * std::cos(lat0);
        return std::hypot(dx, dy);
    };
    // Road distance / straight-line distance, learned from the queries this
    // batch answered by search. Used to estimate the rest once time runs low.
    std::vector<double> detour;

    json distances = json::array();
    for (const auto& q : ev.at("queries")) {
        int s = g.nodeIdx(q.at("source").get<int>());
        int t = g.nodeIdx(q.at("target").get<int>());
        if (s < 0 || t < 0) {
            distances.push_back(-1);
            continue;
        }
        double elapsed = std::chrono::duration<double, std::milli>(clock::now() - start).count();
        double d;
        if (elapsed < searchCutoffMs) {
            d = engine.weightedAStar(g, s, t, eps, searchDeadline);
            double line = straight(s, t);
            if (d > 0 && line > 1.0) detour.push_back(d / line);
            if (d == -2) d = engine.estimate(s, t, line, detour);
        } else {
            d = engine.estimate(s, t, straight(s, t), detour);
        }
        distances.push_back(d);
    }
    return {{"id", ev.value("id", -1)}, {"distances", distances}};
}
