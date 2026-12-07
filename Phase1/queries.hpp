#pragma once
// Phase 1 event handlers: remove_edge, modify_edge, shortest_path, knn.
// Each takes the event JSON and returns the result JSON in the spec's format.

#include "graph.hpp"

namespace phase1 {

json removeEdge(Graph& g, const json& ev);
json modifyEdge(Graph& g, const json& ev);
json shortestPath(const Graph& g, const json& ev);
json knn(const Graph& g, const json& ev);

// Dispatches on ev["type"]; returns nullptr JSON for an unknown type so later
// phases can chain their own handlers.
json handle(Graph& g, const json& ev);

Constraints parseConstraints(const json& ev);

}  // namespace phase1
