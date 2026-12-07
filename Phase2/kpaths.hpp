#pragma once
// Phase 2: K shortest simple paths.
//
//  - yenKShortest: exact K shortest loopless paths (Yen, 1971).
//  - diversePaths: K short but different routes. A pool of candidates comes
//    from Yen plus an edge-penalty method; a greedy pass then picks paths
//    that balance length against overlap with the paths already chosen.

#include <vector>

#include "graph.hpp"

struct ScoredPath {
    Route route;          // nodes, edges and true cost
    double penalty = 0;   // diversity penalty (0 for the shortest path)
};

std::vector<Route> yenKShortest(const Graph& g, int s, int t, int k, Mode mode);

struct DiversityParams {
    double overlap_penalty = 0.7;   // weight of shared length with chosen paths
    double distance_penalty = 0.3;  // weight of extra length over the shortest path
    double max_stretch = 1.6;       // drop candidates longer than this x shortest
};

std::vector<ScoredPath> diversePaths(const Graph& g, int s, int t, int k, Mode mode,
                                     const DiversityParams& p);
