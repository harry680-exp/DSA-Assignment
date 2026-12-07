// Phase 3 executable: delivery scheduling.
//
//     ./phase3 <graph.json> <orders.json> [output.json]
//
// orders.json holds one problem ({"orders": [...], "fleet": {...}}) or a list
// of them under "events"; the output mirrors that shape.
#include <chrono>
#include <iostream>

#include "driver.hpp"
#include "scheduler.hpp"

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: phase3 <graph.json> <orders.json> [output.json]\n";
        return 1;
    }
    try {
        Graph g(readJsonFile(argv[1]));
        json q = readJsonFile(argv[2]);

        auto solveTimed = [&](const json& problem) {
            auto t0 = std::chrono::steady_clock::now();
            json res = solveDeliveryProblem(g, problem);
            res["processing_time"] =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            return res;
        };

        json out;
        if (q.contains("events")) {
            json results = json::array();
            for (const auto& ev : q["events"]) results.push_back(solveTimed(ev));
            out = {{"meta", q.value("meta", json::object())}, {"results", results}};
        } else {
            out = solveTimed(q);
        }
        writeJson(out, argc, argv);
    } catch (const std::exception& ex) {
        std::cerr << "phase3: " << ex.what() << '\n';
        return 1;
    }
    return 0;
}
