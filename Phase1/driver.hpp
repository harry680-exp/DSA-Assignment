#pragma once
// Command-line driver shared by the phase executables:
//
//     ./phaseN <graph.json> <queries.json> [output.json]
//
// Loads both files, runs every event in order through the phase's handler,
// adds "processing_time" (milliseconds) to each result, and writes
// {"meta": ..., "results": [...]} to the output file (or stdout).

#include <chrono>
#include <fstream>
#include <functional>
#include <iostream>
#include <string>

#include "graph.hpp"

inline json readJsonFile(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    return json::parse(in);
}

inline void writeJson(const json& out, int argc, char** argv) {
    if (argc >= 4) {
        std::ofstream f(argv[3]);
        if (!f) throw std::runtime_error(std::string("cannot write ") + argv[3]);
        f << out.dump(2) << '\n';
    } else {
        std::cout << out.dump(2) << '\n';
    }
}

using EventHandler = std::function<json(Graph&, const json&)>;

inline int runEventDriver(int argc, char** argv, const std::string& name,
                          const std::function<void(Graph&)>& prepare,
                          const EventHandler& handle) {
    if (argc < 3) {
        std::cerr << "usage: " << name << " <graph.json> <queries.json> [output.json]\n";
        return 1;
    }
    try {
        json gj = readJsonFile(argv[1]);
        json qj = readJsonFile(argv[2]);
        Graph graph(gj);
        if (prepare) prepare(graph);

        json results = json::array();
        const json& events = qj.contains("events") ? qj["events"]
                            : qj.contains("queries") ? qj["queries"] : qj;
        for (const auto& ev : events) {
            auto t0 = std::chrono::steady_clock::now();
            json res;
            try {
                res = handle(graph, ev);
            } catch (const std::exception& ex) {
                res = {{"error", ex.what()}};
                if (ev.contains("id")) res["id"] = ev["id"];
            }
            auto t1 = std::chrono::steady_clock::now();
            res["processing_time"] =
                std::chrono::duration<double, std::milli>(t1 - t0).count();
            results.push_back(std::move(res));
        }
        json out = {{"meta", qj.value("meta", json::object())}, {"results", results}};
        writeJson(out, argc, argv);
    } catch (const std::exception& ex) {
        std::cerr << name << ": " << ex.what() << '\n';
        return 1;
    }
    return 0;
}
