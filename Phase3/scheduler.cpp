#include "scheduler.hpp"

#include <algorithm>
#include <chrono>
#include <map>
#include <numeric>
#include <random>
#include <set>

namespace {
constexpr double NEG_INF = -INF;
using SteadyClock = std::chrono::steady_clock;
double msSince(SteadyClock::time_point t0) {
    return std::chrono::duration<double, std::milli>(SteadyClock::now() - t0).count();
}
}  // namespace

Scheduler::Scheduler(std::vector<std::vector<double>> travel, std::vector<Order> orders, int drivers,
                     Objective obj)
    : T_(std::move(travel)), orders_(std::move(orders)), drivers_(std::max(1, drivers)), obj_(obj) {}

Scheduler::RouteStats Scheduler::evaluate(const std::vector<Stop>& route) const {
    RouteStats st;
    double t = 0;
    int at = 0;  // depot
    for (const Stop& s : route) {
        int k = keyOf(s);
        t += T_[at][k];
        at = k;
        if (!s.pickup) {
            st.sum += t;
            st.max = std::max(st.max, t);
        }
    }
    return st;
}

// Primary objective first; the other one breaks ties.
double Scheduler::score(double sum, double max) const {
    return obj_ == Objective::TOTAL ? sum + 1e-6 * max : max + 1e-6 * sum;
}

// ---------------------------------------------------------------------------
// Best insertion of one order into one route in O(L^2).
//
// Route stops r1..rL after the depot r0, with arrival times a0..aL. Putting
// the pickup P after r_i delays every later stop by
//     d1 = T(r_i,P) + T(P,r_{i+1}) - T(r_i,r_{i+1}),
// and then putting the drop-off Q after r_j (j > i) delays the stops after
// r_j by a further
//     d2 = T(r_j,Q) + T(Q,r_{j+1}) - T(r_j,r_{j+1}).
// With prefix counts of drop-offs, the new sum of completion times is
//     old + d1 * drops(i+1..j) + (d1 + d2) * drops(j+1..L) + arrival(Q),
// and the new latest completion is the max of the unchanged prefix, the two
// shifted ranges and arrival(Q). Walking j upward keeps all of this O(1).
// ---------------------------------------------------------------------------
bool Scheduler::bestInsertion(const std::vector<Stop>& route, int o, Insertion& out) const {
    const int L = static_cast<int>(route.size());
    const int P = orders_[o].pickup, Q = orders_[o].dropoff;
    std::vector<int> key(L + 1);
    key[0] = 0;
    for (int m = 1; m <= L; ++m) key[m] = keyOf(route[m - 1]);

    std::vector<double> a(L + 1, 0.0);
    std::vector<int> drops(L + 2, 0);            // drops[m] = drop-offs among stops 1..m
    std::vector<double> pre(L + 1, NEG_INF);     // latest drop arrival among 1..m
    std::vector<double> suf(L + 2, NEG_INF);     // latest drop arrival among m..L
    for (int m = 1; m <= L; ++m) {
        a[m] = a[m - 1] + T_[key[m - 1]][key[m]];
        bool isDrop = !route[m - 1].pickup;
        drops[m] = drops[m - 1] + isDrop;
        pre[m] = std::max(pre[m - 1], isDrop ? a[m] : NEG_INF);
    }
    drops[L + 1] = drops[L];
    for (int m = L; m >= 1; --m) suf[m] = std::max(suf[m + 1], route[m - 1].pickup ? NEG_INF : a[m]);
    double oldSum = 0;
    for (int m = 1; m <= L; ++m)
        if (!route[m - 1].pickup) oldSum += a[m];
    auto dropsIn = [&](int lo, int hi) { return lo > hi ? 0 : drops[hi] - drops[lo - 1]; };

    bool found = false;
    double bestScore = INF;
    for (int i = 0; i <= L; ++i) {
        const double toP = T_[key[i]][P];
        if (toP == INF) continue;
        const double arrP = a[i] + toP;
        const double d1 = (i < L) ? toP + T_[P][key[i + 1]] - T_[key[i]][key[i + 1]] : 0.0;

        // Drop-off straight after the pickup.
        {
            double arrQ = arrP + T_[P][Q];
            double dBoth = (i < L) ? toP + T_[P][Q] + T_[Q][key[i + 1]] - T_[key[i]][key[i + 1]] : 0.0;
            if (arrQ < INF && dBoth < INF) {
                double sum = oldSum + dBoth * dropsIn(i + 1, L) + arrQ;
                double mx = std::max({pre[i], suf[i + 1] + dBoth, arrQ});
                double sc = score(sum, mx);
                if (sc < bestScore) {
                    bestScore = sc;
                    out = {sum, mx, i, i};
                    found = true;
                }
            }
        }
        if (d1 == INF) continue;

        // Drop-off after a later stop r_j.
        double rangeMax = NEG_INF;  // latest drop arrival among i+1..j (before shifting)
        for (int j = i + 1; j <= L; ++j) {
            if (!route[j - 1].pickup) rangeMax = std::max(rangeMax, a[j]);
            const double toQ = T_[key[j]][Q];
            if (toQ == INF) continue;
            double arrQ = a[j] + d1 + toQ;
            double d2 = (j < L) ? toQ + T_[Q][key[j + 1]] - T_[key[j]][key[j + 1]] : 0.0;
            if (d2 == INF) continue;
            double sum = oldSum + d1 * dropsIn(i + 1, j) + (d1 + d2) * dropsIn(j + 1, L) + arrQ;
            double mx = std::max({pre[i], rangeMax + d1, suf[j + 1] + d1 + d2, arrQ});
            double sc = score(sum, mx);
            if (sc < bestScore) {
                bestScore = sc;
                out = {sum, mx, i, j};
                found = true;
            }
        }
    }
    return found;
}

// Pickup goes after original stop i (index i in the vector, since stop m is
// route[m-1]); the drop-off after original stop j, or right after the pickup.
void Scheduler::applyInsertion(std::vector<Stop>& route, int o, const Insertion& ins) {
    route.insert(route.begin() + ins.j, Stop{o, false});
    route.insert(route.begin() + ins.i, Stop{o, true});
}

// Full solution state: routes, their stats, and which driver serves each order.
struct Scheduler::State {
    std::vector<std::vector<Stop>> routes;
    std::vector<RouteStats> stats;
    std::vector<int> where;  // -1 = not served
};

double Scheduler::stateScore(const State& s) const {
    double sum = 0, mx = 0;
    for (const RouteStats& r : s.stats) {
        sum += r.sum;
        mx = std::max(mx, r.max);
    }
    return score(sum, mx);
}

// Insert order o at its best position over all drivers. Returns false if no
// driver can reach both of its nodes.
bool Scheduler::insertBest(State& s, int o) const {
    int bestD = -1;
    Insertion best;
    double bestSc = INF;
    bool triedEmpty = false;
    for (int d = 0; d < drivers_; ++d) {
        if (s.routes[d].empty()) {
            if (triedEmpty) continue;  // all empty drivers are identical
            triedEmpty = true;
        }
        Insertion ins;
        if (!bestInsertion(s.routes[d], o, ins)) continue;
        double sum = 0, mx = 0;
        for (int e = 0; e < drivers_; ++e) {
            RouteStats r = (e == d) ? RouteStats{ins.sum, ins.max} : s.stats[e];
            sum += r.sum;
            mx = std::max(mx, r.max);
        }
        double sc = score(sum, mx);
        if (sc < bestSc) {
            bestSc = sc;
            best = ins;
            bestD = d;
        }
    }
    if (bestD < 0) return false;
    applyInsertion(s.routes[bestD], o, best);
    s.stats[bestD] = evaluate(s.routes[bestD]);
    s.where[o] = bestD;
    return true;
}

void Scheduler::removeOrder(State& s, int o) const {
    int d = s.where[o];
    if (d < 0) return;
    auto& r = s.routes[d];
    r.erase(std::remove_if(r.begin(), r.end(), [o](const Stop& st) { return st.order == o; }), r.end());
    s.stats[d] = evaluate(r);
    s.where[o] = -1;
}

// Relocate: take one order out and put it back at its best position
// anywhere; keep the move only if the objective improves. Repeats until a
// full pass finds nothing or the deadline passes.
int Scheduler::localSearch(State& s, std::mt19937& rng, Clock::time_point deadline) const {
    std::vector<int> served;
    for (size_t o = 0; o < orders_.size(); ++o)
        if (s.where[o] >= 0) served.push_back(static_cast<int>(o));
    int moves = 0;
    bool improved = true;
    while (improved && Clock::now() < deadline) {
        improved = false;
        std::shuffle(served.begin(), served.end(), rng);
        for (int o : served) {
            if (Clock::now() >= deadline) break;
            const double before = stateScore(s);
            const int from = s.where[o];
            const std::vector<Stop> saved = s.routes[from];
            const RouteStats savedStats = s.stats[from];
            removeOrder(s, o);
            if (insertBest(s, o) && stateScore(s) < before - 1e-9) {
                improved = true;
                ++moves;
                continue;
            }
            // No gain: undo exactly.
            if (s.where[o] >= 0) removeOrder(s, o);
            s.routes[from] = saved;
            s.stats[from] = savedStats;
            s.where[o] = from;
        }
    }
    return moves;
}

ScheduleResult Scheduler::solve(double timeLimitMs) {
    const auto t0 = Clock::now();
    const auto deadline = t0 + std::chrono::microseconds(static_cast<long long>(timeLimitMs * 1000));
    std::mt19937 rng(12345);
    ScheduleResult res;

    State cur{std::vector<std::vector<Stop>>(drivers_), std::vector<RouteStats>(drivers_),
              std::vector<int>(orders_.size(), -1)};

    // ---- 1. construction: cheapest insertion, nearest orders first --------
    std::vector<int> seq(orders_.size());
    std::iota(seq.begin(), seq.end(), 0);
    auto directCost = [&](int o) {
        return T_[0][orders_[o].pickup] + T_[orders_[o].pickup][orders_[o].dropoff];
    };
    std::stable_sort(seq.begin(), seq.end(), [&](int x, int y) { return directCost(x) < directCost(y); });
    for (int o : seq)
        if (!insertBest(cur, o)) res.unassigned.push_back(orders_[o].id);

    // ---- 2. local search to a local optimum ------------------------------
    res.movesApplied += localSearch(cur, rng, deadline);
    ++res.improvementPasses;
    State best = cur;
    double bestScore = stateScore(best);

    // ---- 3. ruin and recreate (large neighbourhood search) ---------------
    // Remove a random handful of orders, reinsert them greedily in random
    // order, polish with local search, and keep the result if it beats the
    // best so far. This escapes local optima that single moves cannot.
    std::vector<int> served;
    for (size_t o = 0; o < orders_.size(); ++o)
        if (cur.where[o] >= 0) served.push_back(static_cast<int>(o));
    const int nServed = static_cast<int>(served.size());
    const int maxRuin = std::min(nServed, std::max(2, std::min(30, nServed * 3 / 10)));
    // Stop early once many rounds in a row bring nothing (small problems
    // converge long before the time limit).
    const int stallLimit = 3000;
    int stall = 0;
    while (!served.empty() && Clock::now() < deadline && stall < stallLimit) {
        ++stall;
        State trial = best;
        std::shuffle(served.begin(), served.end(), rng);
        int q = 1 + static_cast<int>(rng() % maxRuin);
        std::vector<int> removed(served.begin(), served.begin() + q);
        for (int o : removed) removeOrder(trial, o);
        std::shuffle(removed.begin(), removed.end(), rng);
        bool ok = true;
        for (int o : removed) ok = insertBest(trial, o) && ok;
        if (!ok) continue;
        int moves = localSearch(trial, rng, deadline);
        ++res.improvementPasses;
        double sc = stateScore(trial);
        if (sc < bestScore - 1e-9) {
            best = std::move(trial);
            bestScore = sc;
            res.movesApplied += moves + 1;
            stall = 0;
        }
    }

    for (const RouteStats& s : best.stats) {
        res.totalCompletion += s.sum;
        res.maxCompletion = std::max(res.maxCompletion, s.max);
    }
    res.routes = std::move(best.routes);
    return res;
}

// ---------------------------------------------------------------------------
// JSON entry point
// ---------------------------------------------------------------------------
json solveDeliveryProblem(const Graph& g, const json& q) {
    const auto t0 = SteadyClock::now();
    const json& fleet = q.at("fleet");
    int drivers = fleet.contains("num_delivery_guys") ? fleet["num_delivery_guys"].get<int>()
                                                      : fleet.value("num_delievery_guys", 1);
    int depotId = fleet.value("depot_node", 0);
    Objective obj = toLower(q.value("objective", std::string("total"))) == "max" ? Objective::MAX
                                                                                : Objective::TOTAL;
    double timeLimitMs = q.value("time_limit_ms", 2000.0);

    // Key nodes: depot first, then every distinct pickup / drop-off node.
    std::vector<int> keyNodes;  // dense graph indices
    std::map<int, int> keyOfNode;
    auto addKey = [&](int nodeId) {
        int idx = g.nodeIdx(nodeId);
        if (idx < 0) return -1;
        auto it = keyOfNode.find(idx);
        if (it != keyOfNode.end()) return it->second;
        keyOfNode[idx] = static_cast<int>(keyNodes.size());
        keyNodes.push_back(idx);
        return static_cast<int>(keyNodes.size()) - 1;
    };
    if (addKey(depotId) != 0) throw std::runtime_error("depot node not in graph");

    std::vector<Order> orders;
    std::vector<int> badOrders;
    for (const auto& oj : q.at("orders")) {
        int id = oj.at("order_id").get<int>();
        int p = addKey(oj.at("pickup").get<int>());
        int d = addKey(oj.at("dropoff").get<int>());
        if (p < 0 || d < 0) badOrders.push_back(id);
        else orders.push_back({id, p, d});
    }

    // Travel-time matrix between key nodes (static times: no departure clock
    // in this phase). One Dijkstra per key node.
    const int K = static_cast<int>(keyNodes.size());
    std::vector<std::vector<double>> T(K, std::vector<double>(K, INF));
    for (int a = 0; a < K; ++a) {
        std::vector<double> dist = g.distancesFrom(keyNodes[a], Mode::TIME);
        for (int b = 0; b < K; ++b) T[a][b] = dist[keyNodes[b]];
    }
    double matrixMs = msSince(t0);

    Scheduler sched(std::move(T), orders, drivers, obj);
    ScheduleResult r = sched.solve(timeLimitMs);
    for (int id : badOrders) r.unassigned.push_back(id);

    // Expand each driver's stop sequence into a full node path.
    auto cost = [&](int e) { return g.staticTime(e); };
    auto any = [](int) { return true; };
    std::map<std::pair<int, int>, std::vector<int>> legCache;
    json assignments = json::array();
    for (int d = 0; d < static_cast<int>(r.routes.size()); ++d) {
        std::vector<int> path = {keyNodes[0]};
        std::vector<int> orderIds;
        std::set<int> listed;
        int at = keyNodes[0];
        for (const Stop& s : r.routes[d]) {
            const Order& o = orders[s.order];
            int next = keyNodes[s.pickup ? o.pickup : o.dropoff];
            if (s.pickup && listed.insert(o.id).second) orderIds.push_back(o.id);
            if (next == at) continue;
            auto key = std::make_pair(at, next);
            auto it = legCache.find(key);
            if (it == legCache.end())
                it = legCache.emplace(key, g.dijkstra(at, next, cost, any, any).nodes).first;
            path.insert(path.end(), it->second.begin() + 1, it->second.end());
            at = next;
        }
        assignments.push_back({{"driver_id", d}, {"route", g.toIds(path)}, {"order_ids", orderIds}});
    }

    json metrics = {
        {"total_delivery_time_s", r.totalCompletion},
        {"max_delivery_time_s", r.maxCompletion},
        {"objective", obj == Objective::TOTAL ? "total" : "max"},
        {"orders_served", static_cast<int>(orders.size()) - static_cast<int>(r.unassigned.size()) +
                              static_cast<int>(badOrders.size())},
        {"local_search_passes", r.improvementPasses},
        {"local_search_moves", r.movesApplied},
        {"matrix_time_ms", matrixMs},
        {"total_solve_time_ms", msSince(t0)},
    };
    json out = {{"assignments", assignments}, {"metrics", metrics}};
    if (!r.unassigned.empty()) out["unassigned_orders"] = r.unassigned;
    return out;
}
