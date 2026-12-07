#pragma once
// Road-network graph shared by all three phases.
//
// Nodes and edges keep their external integer IDs, but are stored in dense
// vectors so that algorithms can index arrays directly. Every edge appears in
// the adjacency list of both endpoints; direction is checked while relaxing,
// so toggling `oneway` never requires rebuilding the adjacency lists.

#include <functional>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <nlohmann/json.hpp>

using json = nlohmann::json;

constexpr double INF = std::numeric_limits<double>::infinity();

enum class Mode { DISTANCE, TIME };

struct Node {
    int id = 0;
    double lat = 0.0;
    double lon = 0.0;
    std::vector<std::string> pois;  // stored lower-case for case-insensitive lookup
};

struct Edge {
    int id = 0;
    int u = 0, v = 0;               // dense node indices
    double length = 0.0;            // metres
    double average_time = 0.0;      // seconds
    std::vector<double> speed_profile;  // m/s per equal time slot over 24 h
    std::string road_type;
    bool oneway = false;
    bool active = true;
};

struct Constraints {
    std::unordered_set<int> forbidden_nodes;          // external node IDs
    std::unordered_set<std::string> forbidden_road_types;
    bool empty() const { return forbidden_nodes.empty() && forbidden_road_types.empty(); }
};

// A route as both node indices and the edges used between them (several
// parallel edges may join the same pair of nodes).
struct Route {
    bool found = false;
    double cost = INF;
    std::vector<int> nodes;  // dense indices
    std::vector<int> edges;  // dense edge indices, size = nodes.size() - 1
};

class Graph {
public:
    explicit Graph(const json& g);

    // ---- size and ID mapping -------------------------------------------
    int numNodes() const { return static_cast<int>(nodes_.size()); }
    int numEdges() const { return static_cast<int>(edges_.size()); }
    bool hasNode(int id) const { return nodeIndex_.count(id) > 0; }
    int nodeIdx(int id) const;            // -1 if unknown
    int nodeId(int idx) const { return nodes_[idx].id; }
    const Node& node(int idx) const { return nodes_[idx]; }
    const Edge& edge(int idx) const { return edges_[idx]; }
    const std::vector<int>& incident(int idx) const { return adj_[idx]; }
    std::vector<int> toIds(const std::vector<int>& idxs) const;

    // Incremented on every successful update, so caches can tell when
    // precomputed data (e.g. Phase 2 landmarks) has gone stale.
    long version() const { return version_; }

    // ---- dynamic updates ---------------------------------------------------
    bool removeEdge(int edgeId);
    bool modifyEdge(int edgeId, const json& patch);

    // ---- traversal helpers ---------------------------------------------
    // Node reached when leaving `from` along edge e, or -1 if e is inactive
    // or cannot be travelled in that direction.
    int other(int e, int from) const;
    // Seconds needed to cross edge e when entering at absolute time t.
    double travelTime(int e, double t) const;
    // Seconds to cross e ignoring the time of day (average_time, else derived).
    double staticTime(int e) const;
    double weight(int e, Mode mode) const {
        return mode == Mode::DISTANCE ? edges_[e].length : staticTime(e);
    }

    // ---- queries -----------------------------------------------------------
    // Dijkstra from s to t (dense indices). In TIME mode the edge costs depend
    // on the arrival time, starting from `departure` seconds after midnight.
    Route shortestPath(int s, int t, Mode mode, const Constraints& c = {},
                       double departure = 0.0) const;

    // Single-source distances to every node (static weights).
    std::vector<double> distancesFrom(int s, Mode mode, bool reverse = false) const;

    // Generic static-weight Dijkstra used by Phases 2 and 3. `edgeCost` gives
    // the cost of an edge, `allowEdge`/`allowNode` filter the search. With a
    // consistent heuristic `h` (estimated cost to t per node) it runs as A*.
    Route dijkstra(int s, int t, const std::function<double(int)>& edgeCost,
                   const std::function<bool(int)>& allowEdge,
                   const std::function<bool(int)>& allowNode,
                   const std::vector<double>* h = nullptr) const;

    // K nearest nodes carrying `poi`, ranked by straight-line distance or by
    // road distance from the node closest to the query point.
    std::vector<int> knnEuclidean(const std::string& poi, double lat, double lon, int k) const;
    std::vector<int> knnShortestPath(const std::string& poi, double lat, double lon, int k) const;
    int nearestNode(double lat, double lon) const;

    double euclid(int a, double lat, double lon) const;

private:
    std::vector<Node> nodes_;
    std::vector<Edge> edges_;
    std::vector<std::vector<int>> adj_;      // incident edge indices per node
    std::unordered_map<int, int> nodeIndex_;  // external id -> dense index
    std::unordered_map<int, int> edgeIndex_;  // external id -> dense index
    long version_ = 0;

    Route buildRoute(int s, int t, const std::vector<double>& dist,
                     const std::vector<int>& parentEdge) const;
};

std::string toLower(std::string s);
