// Phase 2 executable: K shortest paths (exact and diverse) and approximate
// shortest paths. Phase 1 events (updates, shortest_path, knn) also work.
#include "approx.hpp"
#include "driver.hpp"
#include "kpaths.hpp"
#include "queries.hpp"

namespace {

Mode parseMode(const json& ev) {
    return toLower(ev.value("mode", std::string("distance"))) == "time" ? Mode::TIME : Mode::DISTANCE;
}

json kShortest(const Graph& g, const json& ev) {
    int s = g.nodeIdx(ev.at("source").get<int>());
    int t = g.nodeIdx(ev.at("target").get<int>());
    int k = ev.value("k", 2);
    json paths = json::array();
    for (const Route& r : yenKShortest(g, s, t, k, parseMode(ev)))
        paths.push_back({{"path", g.toIds(r.nodes)}, {"length", r.cost}});
    return {{"id", ev.value("id", -1)}, {"paths", paths}};
}

json kShortestHeuristic(const Graph& g, const json& ev) {
    int s = g.nodeIdx(ev.at("source").get<int>());
    int t = g.nodeIdx(ev.at("target").get<int>());
    int k = ev.value("k", 2);
    DiversityParams p;
    if (ev.contains("heuristic")) {
        const json& h = ev["heuristic"];
        p.overlap_penalty = h.value("overlap_penalty", p.overlap_penalty);
        p.distance_penalty = h.value("distance_penalty", p.distance_penalty);
        p.max_stretch = h.value("max_stretch", p.max_stretch);
    }
    json paths = json::array();
    for (const ScoredPath& sp : diversePaths(g, s, t, k, parseMode(ev), p))
        paths.push_back({{"path", g.toIds(sp.route.nodes)}, {"length", sp.route.cost}, {"penalty", sp.penalty}});
    return {{"id", ev.value("id", -1)}, {"paths", paths}};
}

}  // namespace

int main(int argc, char** argv) {
    ApproxEngine engine;
    return runEventDriver(
        argc, argv, "phase2",
        // Landmark tables are built once, before any query is timed.
        [&](Graph& g) { engine.prepare(g); },
        [&](Graph& g, const json& ev) {
            const std::string type = ev.value("type", std::string());
            if (type == "k_shortest_paths") return kShortest(g, ev);
            if (type == "k_shortest_paths_heuristic") return kShortestHeuristic(g, ev);
            if (type == "approx_shortest_path") return approxShortestPaths(g, engine, ev);
            json res = phase1::handle(g, ev);
            if (res.is_null()) throw std::runtime_error("unknown event type: " + type);
            return res;
        });
}
