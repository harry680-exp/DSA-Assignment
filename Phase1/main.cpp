// Phase 1 executable: dynamic graph with shortest-path and KNN queries.
#include "driver.hpp"
#include "queries.hpp"

int main(int argc, char** argv) {
    return runEventDriver(argc, argv, "phase1", nullptr, [](Graph& g, const json& ev) {
        json res = phase1::handle(g, ev);
        if (res.is_null()) throw std::runtime_error("unknown event type: " + ev.value("type", std::string()));
        return res;
    });
}
