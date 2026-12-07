#include "queries.hpp"

#include <stdexcept>

namespace phase1 {

json removeEdge(Graph& g, const json& ev) {
    return {{"done", g.removeEdge(ev.at("edge_id").get<int>())}};
}

json modifyEdge(Graph& g, const json& ev) {
    json patch = ev.value("patch", json::object());
    return {{"done", g.modifyEdge(ev.at("edge_id").get<int>(), patch)}};
}

Constraints parseConstraints(const json& ev) {
    Constraints c;
    if (!ev.contains("constraints")) return c;
    const json& cj = ev["constraints"];
    if (cj.contains("forbidden_nodes"))
        for (const auto& n : cj["forbidden_nodes"]) c.forbidden_nodes.insert(n.get<int>());
    if (cj.contains("forbidden_road_types"))
        for (const auto& r : cj["forbidden_road_types"])
            c.forbidden_road_types.insert(toLower(r.get<std::string>()));
    return c;
}

json shortestPath(const Graph& g, const json& ev) {
    json out = {{"id", ev.value("id", -1)}};
    std::string modeStr = toLower(ev.value("mode", std::string("distance")));
    Mode mode = (modeStr == "time") ? Mode::TIME : Mode::DISTANCE;
    double departure = ev.value("departure_time", 0.0);

    int s = g.nodeIdx(ev.at("source").get<int>());
    int t = g.nodeIdx(ev.at("target").get<int>());
    Route r = g.shortestPath(s, t, mode, parseConstraints(ev), departure);

    out["possible"] = r.found;
    if (r.found) {
        out[mode == Mode::TIME ? "minimum_time" : "minimum_distance"] = r.cost;
        out["path"] = g.toIds(r.nodes);
    }
    return out;
}

json knn(const Graph& g, const json& ev) {
    const json& q = ev.at("query_point");
    double lat = q.at("lat").get<double>();
    double lon = q.at("lon").get<double>();
    std::string poi = ev.at("poi").get<std::string>();
    int k = ev.at("k").get<int>();
    std::string metric = toLower(ev.value("metric", std::string("euclidean")));

    std::vector<int> ids = (metric == "shortest_path") ? g.knnShortestPath(poi, lat, lon, k)
                                                       : g.knnEuclidean(poi, lat, lon, k);
    return {{"id", ev.value("id", -1)}, {"nodes", ids}};
}

json handle(Graph& g, const json& ev) {
    const std::string type = ev.value("type", std::string());
    if (type == "remove_edge") return removeEdge(g, ev);
    if (type == "modify_edge") return modifyEdge(g, ev);
    if (type == "shortest_path") return shortestPath(g, ev);
    if (type == "knn") return knn(g, ev);
    return nullptr;
}

}  // namespace phase1
