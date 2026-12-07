#include "graph.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <queue>
#include <stdexcept>

namespace {

constexpr double SECONDS_PER_DAY = 86400.0;
constexpr double DEFAULT_SPEED = 10.0;  // m/s, used only when an edge gives no time at all

using QItem = std::pair<double, int>;
using MinHeap = std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem>>;

}  // namespace

std::string toLower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

Graph::Graph(const json& g) {
    const json& jn = g.at("nodes");
    nodes_.reserve(jn.size());
    for (const auto& n : jn) {
        Node nd;
        nd.id = n.at("id").get<int>();
        nd.lat = n.value("lat", 0.0);
        nd.lon = n.value("lon", 0.0);
        if (n.contains("pois"))
            for (const auto& p : n["pois"]) nd.pois.push_back(toLower(p.get<std::string>()));
        nodeIndex_[nd.id] = static_cast<int>(nodes_.size());
        nodes_.push_back(std::move(nd));
    }
    adj_.assign(nodes_.size(), {});

    const json& je = g.at("edges");
    edges_.reserve(je.size());
    for (const auto& e : je) {
        Edge ed;
        ed.id = e.at("id").get<int>();
        int u = nodeIdx(e.at("u").get<int>());
        int v = nodeIdx(e.at("v").get<int>());
        if (u < 0 || v < 0) continue;  // edge to an unknown node: ignore
        ed.u = u;
        ed.v = v;
        ed.length = e.value("length", 0.0);
        ed.average_time = e.value("average_time", 0.0);
        ed.road_type = e.value("road_type", std::string());
        ed.oneway = e.value("oneway", false);
        if (e.contains("speed_profile") && e["speed_profile"].is_array())
            for (const auto& s : e["speed_profile"]) ed.speed_profile.push_back(s.get<double>());
        int idx = static_cast<int>(edges_.size());
        edgeIndex_[ed.id] = idx;
        adj_[u].push_back(idx);
        if (v != u) adj_[v].push_back(idx);
        edges_.push_back(std::move(ed));
    }
}

int Graph::nodeIdx(int id) const {
    auto it = nodeIndex_.find(id);
    return it == nodeIndex_.end() ? -1 : it->second;
}

std::vector<int> Graph::toIds(const std::vector<int>& idxs) const {
    std::vector<int> out;
    out.reserve(idxs.size());
    for (int i : idxs) out.push_back(nodes_[i].id);
    return out;
}

// ---------------------------------------------------------------------------
// Dynamic updates
// ---------------------------------------------------------------------------

bool Graph::removeEdge(int edgeId) {
    auto it = edgeIndex_.find(edgeId);
    if (it == edgeIndex_.end()) return false;
    Edge& e = edges_[it->second];
    if (!e.active) return false;  // already closed: nothing changes
    e.active = false;
    ++version_;
    return true;
}

// Spec: a patch on a closed road reopens it (an empty patch reopens it with
// its previous values). On an open road an empty patch is ignored.
bool Graph::modifyEdge(int edgeId, const json& patch) {
    auto it = edgeIndex_.find(edgeId);
    if (it == edgeIndex_.end()) return false;
    Edge& e = edges_[it->second];
    bool empty = patch.is_null() || patch.empty();
    if (e.active && empty) return false;

    for (const auto& item : patch.items()) {
        const std::string& key = item.key();
        const json& val = item.value();
        if (key == "length") e.length = val.get<double>();
        else if (key == "average_time") e.average_time = val.get<double>();
        else if (key == "road_type") e.road_type = val.get<std::string>();
        else if (key == "oneway") e.oneway = val.get<bool>();
        else if (key == "speed_profile") {
            e.speed_profile.clear();
            for (const auto& s : val) e.speed_profile.push_back(s.get<double>());
        }
    }
    e.active = true;
    ++version_;
    return true;
}

// ---------------------------------------------------------------------------
// Edge costs
// ---------------------------------------------------------------------------

int Graph::other(int e, int from) const {
    const Edge& ed = edges_[e];
    if (!ed.active) return -1;
    if (ed.u == from) return ed.v;
    if (ed.v == from && !ed.oneway) return ed.u;
    return -1;
}

double Graph::staticTime(int e) const {
    const Edge& ed = edges_[e];
    if (ed.average_time > 0) return ed.average_time;
    if (!ed.speed_profile.empty()) {
        double sum = 0;
        int cnt = 0;
        for (double s : ed.speed_profile)
            if (s > 0) { sum += s; ++cnt; }
        if (cnt) return ed.length / (sum / cnt);
    }
    return ed.length / DEFAULT_SPEED;
}

// Piecewise-constant speeds: the car drives at the speed of the current slot
// until the slot ends, then continues at the next slot's speed. This model is
// FIFO (leaving later never means arriving earlier), so Dijkstra stays exact.
double Graph::travelTime(int e, double t) const {
    const Edge& ed = edges_[e];
    if (ed.speed_profile.empty()) return staticTime(e);

    const double slotLen = SECONDS_PER_DAY / static_cast<double>(ed.speed_profile.size());
    const double fallbackSpeed = ed.length / staticTime(e);
    double remaining = ed.length;
    double cur = t;
    // At most one full day of slots; any remainder uses the fallback speed.
    for (size_t step = 0; step <= ed.speed_profile.size() && remaining > 1e-9; ++step) {
        double dayT = std::fmod(cur, SECONDS_PER_DAY);
        if (dayT < 0) dayT += SECONDS_PER_DAY;
        size_t slot = std::min(static_cast<size_t>(dayT / slotLen), ed.speed_profile.size() - 1);
        double speed = ed.speed_profile[slot] > 0 ? ed.speed_profile[slot] : fallbackSpeed;
        double slotEnd = cur - dayT + (slot + 1) * slotLen;
        double reach = speed * (slotEnd - cur);
        if (reach >= remaining) {
            cur += remaining / speed;
            remaining = 0;
        } else {
            remaining -= reach;
            cur = slotEnd;
        }
    }
    if (remaining > 1e-9) cur += remaining / fallbackSpeed;
    return cur - t;
}

// ---------------------------------------------------------------------------
// Shortest paths
// ---------------------------------------------------------------------------

Route Graph::buildRoute(int s, int t, const std::vector<double>& dist,
                        const std::vector<int>& parentEdge) const {
    Route r;
    if (dist[t] == INF) return r;
    r.found = true;
    r.cost = dist[t];
    for (int v = t; v != s;) {
        int e = parentEdge[v];
        r.edges.push_back(e);
        r.nodes.push_back(v);
        v = (edges_[e].u == v) ? edges_[e].v : edges_[e].u;
    }
    r.nodes.push_back(s);
    std::reverse(r.nodes.begin(), r.nodes.end());
    std::reverse(r.edges.begin(), r.edges.end());
    return r;
}

Route Graph::shortestPath(int s, int t, Mode mode, const Constraints& c, double departure) const {
    Route none;
    if (s < 0 || t < 0) return none;
    auto nodeOk = [&](int v) { return !c.forbidden_nodes.count(nodes_[v].id); };
    if (!nodeOk(s) || !nodeOk(t)) return none;

    const int n = numNodes();
    std::vector<double> dist(n, INF);
    std::vector<int> parentEdge(n, -1);
    MinHeap pq;
    dist[s] = 0;
    pq.push({0, s});

    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();
        if (d > dist[u]) continue;
        if (u == t) break;
        for (int e : adj_[u]) {
            int v = other(e, u);
            if (v < 0 || !nodeOk(v)) continue;
            if (!c.forbidden_road_types.empty() &&
                c.forbidden_road_types.count(toLower(edges_[e].road_type)))
                continue;
            double w = (mode == Mode::DISTANCE) ? edges_[e].length
                                                : travelTime(e, departure + d);
            if (d + w < dist[v]) {
                dist[v] = d + w;
                parentEdge[v] = e;
                pq.push({dist[v], v});
            }
        }
    }
    return buildRoute(s, t, dist, parentEdge);
}

std::vector<double> Graph::distancesFrom(int s, Mode mode, bool reverse) const {
    const int n = numNodes();
    std::vector<double> dist(n, INF);
    if (s < 0) return dist;
    MinHeap pq;
    dist[s] = 0;
    pq.push({0, s});
    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();
        if (d > dist[u]) continue;
        for (int e : adj_[u]) {
            const Edge& ed = edges_[e];
            if (!ed.active) continue;
            int v;
            if (!reverse) {
                v = other(e, u);
            } else {
                // Walk edges backwards: reach v if v -> u is allowed.
                v = (ed.u == u) ? ed.v : ed.u;
                if (other(e, v) != u) v = -1;
            }
            if (v < 0) continue;
            double nd = d + weight(e, mode);
            if (nd < dist[v]) {
                dist[v] = nd;
                pq.push({nd, v});
            }
        }
    }
    return dist;
}

Route Graph::dijkstra(int s, int t, const std::function<double(int)>& edgeCost,
                      const std::function<bool(int)>& allowEdge,
                      const std::function<bool(int)>& allowNode,
                      const std::vector<double>* h) const {
    const int n = numNodes();
    std::vector<double> dist(n, INF);
    std::vector<int> parentEdge(n, -1);
    std::vector<char> done(n, 0);
    auto est = [&](int v) { return h ? (*h)[v] : 0.0; };
    MinHeap pq;  // keyed by dist + heuristic
    dist[s] = 0;
    pq.push({est(s), s});
    while (!pq.empty()) {
        int u = pq.top().second;
        pq.pop();
        if (done[u]) continue;
        done[u] = 1;
        if (u == t) break;
        const double d = dist[u];
        for (int e : adj_[u]) {
            int v = other(e, u);
            if (v < 0 || done[v] || !allowEdge(e) || !allowNode(v)) continue;
            double nd = d + edgeCost(e);
            if (nd < dist[v]) {
                dist[v] = nd;
                parentEdge[v] = e;
                if (est(v) < INF) pq.push({nd + est(v), v});
            }
        }
    }
    return buildRoute(s, t, dist, parentEdge);
}

// ---------------------------------------------------------------------------
// K nearest neighbours
// ---------------------------------------------------------------------------

double Graph::euclid(int a, double lat, double lon) const {
    return std::hypot(nodes_[a].lat - lat, nodes_[a].lon - lon);
}

int Graph::nearestNode(double lat, double lon) const {
    int best = -1;
    double bestD = INF;
    for (int i = 0; i < numNodes(); ++i) {
        double d = euclid(i, lat, lon);
        if (d < bestD || (d == bestD && nodes_[i].id < nodes_[best].id)) {
            bestD = d;
            best = i;
        }
    }
    return best;
}

namespace {
bool hasPoi(const Node& n, const std::string& poi) {
    return std::find(n.pois.begin(), n.pois.end(), poi) != n.pois.end();
}

// Keep the k smallest (distance, id) pairs and return their ids in order.
std::vector<int> topK(std::vector<std::pair<double, int>>& cand, int k) {
    k = std::max(0, std::min<int>(k, static_cast<int>(cand.size())));
    std::partial_sort(cand.begin(), cand.begin() + k, cand.end());
    std::vector<int> out;
    for (int i = 0; i < k; ++i) out.push_back(cand[i].second);
    return out;
}
}  // namespace

std::vector<int> Graph::knnEuclidean(const std::string& poi, double lat, double lon, int k) const {
    std::string key = toLower(poi);
    std::vector<std::pair<double, int>> cand;
    for (int i = 0; i < numNodes(); ++i)
        if (hasPoi(nodes_[i], key)) cand.push_back({euclid(i, lat, lon), nodes_[i].id});
    return topK(cand, k);
}

std::vector<int> Graph::knnShortestPath(const std::string& poi, double lat, double lon, int k) const {
    int src = nearestNode(lat, lon);
    if (src < 0) return {};
    std::string key = toLower(poi);
    std::vector<double> dist = distancesFrom(src, Mode::DISTANCE);
    std::vector<std::pair<double, int>> cand;
    for (int i = 0; i < numNodes(); ++i)
        if (dist[i] < INF && hasPoi(nodes_[i], key)) cand.push_back({dist[i], nodes_[i].id});
    return topK(cand, k);
}
