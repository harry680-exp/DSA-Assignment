#pragma once
// Phase 2: approximate shortest distances for large batches under a time budget.
//
// Preprocessing (outside query time): pick a few far-apart "landmark" nodes
// and store each node's distance to and from every landmark (ALT).
//
// Per query, while time remains:
//   weighted A* with the landmark lower bound as heuristic. With weight
//   w = 1 + eps, the distance found is at most (1 + eps) x the true one,
//   and the search explores far fewer nodes than plain Dijkstra.
// When the budget is nearly spent:
//   answer instantly: straight-line distance times the median detour factor
//   learned from the searched queries, clamped between the landmark lower
//   bound and the upper bound min over L of d(s, L) + d(L, t).

#include <chrono>
#include <vector>

#include "graph.hpp"

class ApproxEngine {
public:
    explicit ApproxEngine(int numLandmarks = 16) : numLandmarks_(numLandmarks) {}

    // Builds landmark tables if the graph changed since the last build.
    void prepare(const Graph& g);

    // Distance from s to t (dense indices) within factor (1 + eps); -1 if
    // unreachable, -2 if the deadline passed first.
    double weightedAStar(const Graph& g, int s, int t, double eps,
                         std::chrono::steady_clock::time_point deadline) const;

    // Instant estimate from landmark tables; -1 if no landmark connects s and t.
    double landmarkEstimate(int s, int t) const;

    // Instant estimate: straight-line distance x median detour factor seen so
    // far in the batch, clamped between the landmark lower and upper bounds.
    double estimate(int s, int t, double straightMetres, std::vector<double>& detour) const;

    // Lower bound on d(v, t) from the triangle inequality.
    double lowerBound(int v, int t) const;

private:
    int numLandmarks_;
    long builtVersion_ = -1;
    std::vector<int> landmarks_;
    std::vector<std::vector<double>> fromL_;  // fromL_[i][v] = d(L_i, v)
    std::vector<std::vector<double>> toL_;    // toL_[i][v]   = d(v, L_i)
};

// Handles an "approx_shortest_path" event.
json approxShortestPaths(const Graph& g, ApproxEngine& engine, const json& ev);
