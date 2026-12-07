#pragma once
// Phase 3: delivery scheduling (multi-vehicle pickup and delivery).
//
// n drivers start at a depot at t = 0. Each order must be picked up before it
// is delivered; a driver may carry any number of orders. The objective is
// either the SUM of delivery completion times ("total", default) or the
// latest completion time ("max"), with the other used as a tie-break.
//
// Method:
//   1. Travel-time matrix between all "key" nodes (depot, pickups, drop-offs)
//      with one Dijkstra per key node.
//   2. Construction by cheapest insertion: orders are inserted one at a time
//      at the pickup/drop-off positions (on any driver) that raise the
//      objective least. Each insertion is evaluated in O(L^2) per driver.
//   3. Local search: repeatedly remove one order and reinsert it at its best
//      position anywhere; keep the move if the objective improves.
//   4. Ruin and recreate: until the time limit, remove a random group of
//      orders, reinsert them greedily, polish with local search, and keep the
//      result whenever it beats the best schedule found so far.

#include <chrono>
#include <random>
#include <string>
#include <vector>

#include "graph.hpp"

struct Order {
    int id;
    int pickup;   // key-node index
    int dropoff;  // key-node index
};

struct Stop {
    int order;     // index into orders
    bool pickup;   // true = pickup, false = drop-off
};

enum class Objective { TOTAL, MAX };

struct ScheduleResult {
    std::vector<std::vector<Stop>> routes;  // per driver, stops in order
    std::vector<int> unassigned;            // order ids that cannot be served
    double totalCompletion = 0;             // sum of delivery times (s)
    double maxCompletion = 0;               // latest delivery time (s)
    int improvementPasses = 0;  // local-search runs (1 + one per ruin/recreate)
    int movesApplied = 0;       // relocations and accepted ruin/recreate steps
};

class Scheduler {
public:
    // keyNodes[0] must be the depot; orders refer to key-node indices.
    Scheduler(std::vector<std::vector<double>> travel, std::vector<Order> orders, int drivers,
              Objective obj);

    ScheduleResult solve(double timeLimitMs);

private:
    std::vector<std::vector<double>> T_;  // T_[a][b] = travel time between key nodes
    std::vector<Order> orders_;
    int drivers_;
    Objective obj_;

    struct RouteStats {
        double sum = 0;  // sum of drop-off arrival times
        double max = 0;  // latest drop-off arrival time
    };
    int keyOf(const Stop& s) const {
        return s.pickup ? orders_[s.order].pickup : orders_[s.order].dropoff;
    }
    RouteStats evaluate(const std::vector<Stop>& route) const;
    double score(double sum, double max) const;

    // Best way to insert order o into `route`; returns false if none.
    struct Insertion {
        double sum = 0, max = 0;  // route stats after insertion
        int i = -1, j = -1;       // pickup goes before index i, drop-off before j (after pickup insert)
    };
    bool bestInsertion(const std::vector<Stop>& route, int o, Insertion& out) const;
    static void applyInsertion(std::vector<Stop>& route, int o, const Insertion& ins);

    using Clock = std::chrono::steady_clock;
    struct State;
    double stateScore(const State& s) const;
    bool insertBest(State& s, int o) const;
    void removeOrder(State& s, int o) const;
    int localSearch(State& s, std::mt19937& rng, Clock::time_point deadline) const;
};

// Builds the key-node matrix from the graph and runs the scheduler.
json solveDeliveryProblem(const Graph& g, const json& query);
