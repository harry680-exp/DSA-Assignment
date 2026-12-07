#include "kpaths.hpp"

#include <algorithm>
#include <set>
#include <unordered_map>

namespace {

double pathCost(const Graph& g, const std::vector<int>& edges, Mode mode) {
    double c = 0;
    for (int e : edges) c += g.weight(e, mode);
    return c;
}

// Candidates ordered by cost, then by edge sequence so ties are deterministic.
struct CandLess {
    bool operator()(const Route& a, const Route& b) const {
        if (a.cost != b.cost) return a.cost < b.cost;
        return a.edges < b.edges;
    }
};

}  // namespace

// ---------------------------------------------------------------------------
// Yen's algorithm
// ---------------------------------------------------------------------------
// A[0] is the shortest path. Path A[j] is found by taking every prefix
// ("root") of A[j-1], banning the next edge of every accepted path that
// shares that root, banning the root's nodes, and searching for the best
// "spur" from the root's last node. The cheapest new root+spur becomes A[j].
// Cost: O(K * L * Dijkstra), where L is the number of nodes in a path; in
// practice the spur searches run as A* and touch only a small part of the graph.
std::vector<Route> yenKShortest(const Graph& g, int s, int t, int k, Mode mode) {
    std::vector<Route> A;
    if (s < 0 || t < 0 || k <= 0) return A;

    auto cost = [&](int e) { return g.weight(e, mode); };
    auto any = [](int) { return true; };
    // Exact distance from every node to t on the full graph. Banning edges or
    // nodes can only make paths longer, so this stays a consistent A*
    // heuristic for every spur search and prunes most of the graph.
    const std::vector<double> toT = g.distancesFrom(t, mode, /*reverse=*/true);
    Route first = g.dijkstra(s, t, cost, any, any, &toT);
    if (!first.found) return A;
    A.push_back(first);

    std::set<Route, CandLess> B;
    std::set<std::vector<int>> seen = {first.edges};
    std::vector<char> bannedEdge(g.numEdges(), 0), bannedNode(g.numNodes(), 0);

    while (static_cast<int>(A.size()) < k) {
        const Route prev = A.back();
        for (size_t i = 0; i + 1 < prev.nodes.size(); ++i) {
            int spur = prev.nodes[i];
            std::vector<int> rootEdges(prev.edges.begin(), prev.edges.begin() + i);

            std::vector<int> touchedEdges;
            for (const Route& p : A) {
                if (p.edges.size() > i && std::equal(rootEdges.begin(), rootEdges.end(), p.edges.begin())) {
                    bannedEdge[p.edges[i]] = 1;
                    touchedEdges.push_back(p.edges[i]);
                }
            }
            for (size_t j = 0; j < i; ++j) bannedNode[prev.nodes[j]] = 1;

            Route spurPath = g.dijkstra(
                spur, t, cost, [&](int e) { return !bannedEdge[e]; },
                [&](int v) { return !bannedNode[v]; }, &toT);

            for (int e : touchedEdges) bannedEdge[e] = 0;
            for (size_t j = 0; j < i; ++j) bannedNode[prev.nodes[j]] = 0;

            if (!spurPath.found) continue;
            Route total;
            total.found = true;
            total.nodes.assign(prev.nodes.begin(), prev.nodes.begin() + i);
            total.nodes.insert(total.nodes.end(), spurPath.nodes.begin(), spurPath.nodes.end());
            total.edges = rootEdges;
            total.edges.insert(total.edges.end(), spurPath.edges.begin(), spurPath.edges.end());
            total.cost = pathCost(g, total.edges, mode);
            if (seen.insert(total.edges).second) B.insert(std::move(total));
        }
        if (B.empty()) break;
        A.push_back(*B.begin());
        B.erase(B.begin());
    }
    return A;
}

// ---------------------------------------------------------------------------
// Diverse paths
// ---------------------------------------------------------------------------
// Candidate pool: the penalty method repeatedly finds a shortest path while
// making already-used edges more expensive, which pushes later searches onto
// different roads. A few exact Yen paths are added so near-optimal variants
// are always available. The greedy pass then scores each candidate:
//
//   penalty = overlap_penalty  * (length shared with any chosen path / length)
//           + distance_penalty * (length / shortest length - 1)
//
// and repeatedly picks the candidate with the lowest penalty.
std::vector<ScoredPath> diversePaths(const Graph& g, int s, int t, int k, Mode mode,
                                     const DiversityParams& p) {
    std::vector<ScoredPath> out;
    if (s < 0 || t < 0 || k <= 0) return out;

    std::vector<Route> pool;
    std::set<std::vector<int>> seen;
    auto add = [&](Route r) {
        if (r.found && seen.insert(r.edges).second) {
            r.cost = pathCost(g, r.edges, mode);
            pool.push_back(std::move(r));
        }
    };

    for (Route& r : yenKShortest(g, s, t, std::min(k, 3), mode)) add(std::move(r));
    if (pool.empty()) return out;

    std::unordered_map<int, int> uses;
    const double growth = 0.6;  // each reuse adds 60% to an edge's cost
    auto penalised = [&](int e) {
        auto it = uses.find(e);
        return g.weight(e, mode) * (1.0 + growth * (it == uses.end() ? 0 : it->second));
    };
    auto any = [](int) { return true; };
    for (const Route& r : pool)
        for (int e : r.edges) ++uses[e];
    for (int iter = 0; iter < 4 * k; ++iter) {
        Route r = g.dijkstra(s, t, penalised, any, any);
        if (!r.found) break;
        for (int e : r.edges) ++uses[e];
        add(std::move(r));
    }

    const double best = std::min_element(pool.begin(), pool.end(), [](const Route& a, const Route& b) {
                            return a.cost < b.cost;
                        })->cost;
    std::vector<char> chosen(pool.size(), 0);
    std::vector<std::set<int>> chosenEdges;

    auto score = [&](const Route& r) {
        double shared = 0;
        for (const auto& es : chosenEdges) {
            double s2 = 0;
            for (int e : r.edges)
                if (es.count(e)) s2 += g.weight(e, mode);
            shared = std::max(shared, s2);
        }
        double overlap = r.cost > 0 ? shared / r.cost : 0;
        double stretch = best > 0 ? r.cost / best - 1.0 : 0;
        return p.overlap_penalty * overlap + p.distance_penalty * stretch;
    };

    // Two passes: first respect max_stretch, then fill any remaining slots.
    for (int pass = 0; pass < 2 && static_cast<int>(out.size()) < k; ++pass) {
        while (static_cast<int>(out.size()) < k) {
            int pick = -1;
            double pickScore = 0;
            for (size_t i = 0; i < pool.size(); ++i) {
                if (chosen[i]) continue;
                if (pass == 0 && best > 0 && pool[i].cost > p.max_stretch * best) continue;
                double sc = score(pool[i]);
                if (pick < 0 || sc < pickScore - 1e-12 ||
                    (std::abs(sc - pickScore) <= 1e-12 && pool[i].cost < pool[pick].cost)) {
                    pick = static_cast<int>(i);
                    pickScore = sc;
                }
            }
            if (pick < 0) break;
            chosen[pick] = 1;
            chosenEdges.emplace_back(pool[pick].edges.begin(), pool[pick].edges.end());
            out.push_back({pool[pick], pickScore});
        }
    }
    return out;
}
