# Graph-Based Routing System

A C++17 routing engine for road networks. It answers the questions behind map and delivery apps (*what is the fastest way from A to B right now?*, *which three hospitals are closest?*, *give me five genuinely different routes*, *how should ten riders split 150 food orders?*) on city graphs of up to 100,000 nodes that change as roads close and traffic shifts.

Built for **CS293 (Data Structures and Algorithms Lab), IIT Bombay, Autumn 2025**. The full problem statement is in `CS293 2025 Lab Project.pdf`.

| Phase | What it solves | Main techniques |
| --- | --- | --- |
| 1 | Shortest paths and K nearest neighbours on a dynamic graph | Dijkstra, time-dependent Dijkstra over 96 traffic slots, soft edge deletion |
| 2 | K shortest paths, diverse alternative routes, fast approximate distances | Yen's algorithm, penalty method with greedy diversity selection, landmark (ALT) weighted A* |
| 3 | Multi-driver pickup-and-delivery scheduling (a TSP variant) | Cheapest insertion in O(L²), relocate local search, ruin-and-recreate search |

## Quick start

```bash
make                      # builds ./phase1 ./phase2 ./phase3 (needs g++ with C++17)

# Phase 1: a road network and a stream of events
python3 Phase1/generator.py --nodes 2000 --edges 4000 --speed-profile --seed 1 --output graph.json
python3 Phase1/queriesgenerator.py --graph graph.json --output queries.json --seed 1
./phase1 graph.json queries.json output.json
python3 Phase1/expected_results.py --graph graph.json --queries queries.json --compare output.json
```

Each executable takes `<graph.json> <queries.json> [output.json]` and prints to stdout when no output file is given. The JSON library ([nlohmann/json](https://github.com/nlohmann/json), MIT) is included in `include/`, so there is nothing else to install. `make debug` builds with AddressSanitizer and UBSan.

## Phase 1: dynamic graph queries

| Event | Behaviour |
| --- | --- |
| `remove_edge` | Closes a road. The edge is flagged inactive, not deleted, so it keeps its data. |
| `modify_edge` | Edits length, time, road type, direction or speed profile. On a closed road it reopens it (an empty patch reopens it unchanged). An empty patch on an open road, or an unknown edge, is ignored (`"done": false`). |
| `shortest_path` | Best route by `distance` or `time`, avoiding `forbidden_nodes` and `forbidden_road_types`. Optional `departure_time` (seconds after midnight, default 0). |
| `knn` | The *k* nodes carrying a POI (case-insensitive), ranked by straight-line distance or by road distance from the node nearest the query point. Ties break by node ID. |

**Graph storage.** Nodes and edges keep their external IDs but live in dense arrays, with hash maps from ID to index. Every edge sits in the adjacency list of both endpoints, and direction is checked during relaxation, so changing `oneway` needs no rebuilding. Updates are O(1).

**Time-dependent routing.** Each edge has a speed for every 15-minute slot of the day. Crossing an edge is simulated piece by piece: the car drives at the current slot's speed until the slot ends, then continues at the next slot's speed. This model is FIFO (leaving later never gets you there earlier), which is exactly the condition under which Dijkstra stays correct when edge costs depend on arrival time. Edges without a profile use `average_time`.

| Operation | Time | Space |
| --- | --- | --- |
| Shortest path (distance or time) | O((V + E) log V) | O(V) |
| KNN, Euclidean | O(V + P log k) for P POI nodes | O(P) |
| KNN, road distance | O((V + E) log V) | O(V) |
| remove / modify edge | O(1) | — |

## Phase 2: multiple and approximate routes

**`k_shortest_paths` (exact).** Yen's algorithm finds the K shortest loopless paths. For each prefix ("root") of the previous path it bans the next edge of every accepted path sharing that root, bans the root's nodes, and searches for the best "spur" to the target. Paths are tracked as edge sequences, so parallel roads between the same two nodes count as different routes. Cost: O(K · L · Dijkstra), where L is the path length in nodes.

One reverse Dijkstra from the target gives every node's exact distance to it. Banning edges can only lengthen paths, so this stays a consistent heuristic for every spur search, which therefore runs as A\* and visits only a sliver of the graph. On the benchmark graph this cut k = 4 queries from about 3 s to under 30 ms.

**`k_shortest_paths_heuristic` (diverse).** Yen's paths tend to differ by a single side street. Instead, a candidate pool is built from the 3 shortest exact paths plus the *penalty method*: search repeatedly, each time making already-used roads 60% more expensive, so later searches drift onto other streets. A greedy pass then picks paths one at a time, minimising

```
penalty = overlap_penalty  × (length shared with any chosen path ÷ path length)
        + distance_penalty × (path length ÷ shortest length − 1)
```

Paths over 1.6× the shortest are considered only if there are not enough others. Raising `overlap_penalty` gives more varied routes; raising `distance_penalty` keeps them closer to optimal. `max_stretch` is also accepted in the `heuristic` object.

**`approx_shortest_path` (batch under a time budget).** Before any query, 16 far-apart *landmarks* are chosen (farthest-point selection) and every node's distance to and from each one is stored. The triangle inequality then gives an admissible lower bound on any remaining distance. For each query in a batch:

1. While under 60% of the budget: **weighted A\*** with that lower bound as heuristic and weight w = 1 + 0.9 × the allowed error. Because the heuristic is consistent, the answer is guaranteed to be within a factor w of the true distance, and far fewer nodes are explored than with Dijkstra.
2. After that, or if a search hits the deadline: an **instant estimate**, the straight-line distance times the median detour factor (road ÷ straight-line distance) learned from the queries already searched in this batch, clamped between the landmark lower and upper bounds.

Landmark tables are rebuilt automatically if the graph changes. Phase 1 events also work in `./phase2`.

## Phase 3: delivery scheduling

*n* drivers start at a depot at t = 0. Each order must be picked up before it is delivered, and a driver may carry any number of orders. The default objective is the **sum of delivery completion times** (`"objective": "total"`); `"objective": "max"` minimises the **latest delivery** instead. The other measure breaks ties. The search time is set with `"time_limit_ms"` (default 2000).

1. **Travel-time matrix** between the depot and every pickup and drop-off node: one Dijkstra per distinct node.
2. **Cheapest insertion.** Orders, nearest first, are inserted at the pickup and drop-off positions on whichever driver raises the objective least. With prefix counts of drop-offs and prefix/suffix maxima of arrival times, each candidate position pair is scored in O(1), so one insertion costs O(L²) per route instead of O(L³).
3. **Relocate local search.** Each order in turn is removed and reinserted at its best position on any driver, keeping the move if the objective improves, until no move helps.
4. **Ruin and recreate.** Until the time limit: remove a random group of up to 30% of the orders, reinsert them greedily in random order, polish with local search, and keep the result if it beats the best schedule found. This escapes local optima that single moves cannot. The search stops early after 3,000 rounds without improvement.

The output lists each driver's full node-by-node route, the orders it carries, and metrics: total and latest delivery time, search statistics and timings. Orders that no driver can reach (one-way streets can make this happen) are reported under `unassigned_orders`.

## Testing

Every phase has a generator and an independent Python checker, so results are verified against code that shares nothing with the C++.

| Script | Purpose |
| --- | --- |
| `Phase1/generator.py` | Road networks: road-like geometric layout (default) or random, POIs, road types, 96-slot rush-hour speed profiles |
| `Phase1/queriesgenerator.py` | Mixed Phase 1 workloads, including constraints, departure times and road reopenings |
| `Phase1/expected_results.py` | Independent Phase 1 solver; `--compare` diffs a `./phase1` output against it |
| `Phase2/queriesgenerator.py` | Exact, diverse and approximate Phase 2 workloads |
| `Phase2/check_results.py` | Checks path validity and lengths, compares exact K shortest paths with a separate Yen implementation, and measures approximation error and budget use |
| `Phase3/ordersgenerator.py` | Delivery problems, with orders optionally clustered around restaurant-like hubs |
| `Phase3/check_schedule.py` | Validates routes, pickup-before-drop-off and coverage; compares with a round-robin baseline and, for up to 5 orders, with the brute-force optimum |

Results:

- **Phase 1:** 1,810 events across seven graphs (road-like and random layouts, up to 50,000 nodes and 100,000 edges) all match the reference, including time-dependent routes and constraints.
- **Phase 2:** 150 exact K-shortest-path queries (k up to 20) match the independent Yen implementation, and every diverse path is a valid simple path with the correct length.
- **Phase 3:** every schedule is valid. On 20 random 5-order problems the scheduler found the brute-force optimum every time.
- All three programs run clean under AddressSanitizer and UBSan.

## Benchmarks

Measured on a 50,000-node, 100,000-edge road-like graph (`Phase1/generator.py --nodes 50000 --edges 100000 --speed-profile --seed 9`), single thread, `-O2`.

| Task | Result |
| --- | --- |
| Phase 1 shortest path | mean 16 ms, max 48 ms per query |
| Phase 1 KNN | mean 7.5 ms, max 26 ms per query |
| Phase 2 exact K shortest paths, k = 20 | 55–105 ms |
| Phase 2 diverse paths, k = 5 | about 0.3 s |
| Phase 2 approximate batch: 1,000 queries, 100 ms budget, 5% error allowed | 61 ms used; median error 2.2–3.3%, 72–90% of sampled answers within 5% |
| Phase 2 approximate batch: 1,000 queries, 10 ms budget | 7 ms used; median error 3.2% |
| Phase 3: 300 orders, 25 drivers, 5 s limit | 81% lower total delivery time than the round-robin baseline |

**Phase 3: total vs latest delivery time** (same 300 orders and 25 drivers)

| Objective | Sum of delivery times | Latest delivery |
| --- | --- | --- |
| `total` | 531,624 s | 3,393 s |
| `max` | 556,847 s (+4.7%) | 2,831 s (−16.6%) |

Optimising the latest delivery costs under 5% on the total but cuts the worst-case wait by about a sixth, a real trade-off for a delivery company choosing between average and worst-case service.

**Phase 3: effect of search time** (objective `total`)

| Time limit | Sum of delivery times |
| --- | --- |
| 0 ms (construction only) | 614,299 s |
| 500 ms | 542,689 s (−11.7%) |
| 2,000 ms | 535,390 s (−12.8%) |
| 5,000 ms | 531,624 s (−13.5%) |

Most of the gain from the search arrives in the first half second.

## Assumptions

- Latitude and longitude are treated as flat coordinates for straight-line distance (small areas), as the spec allows; the Phase 2 estimate converts degrees to metres.
- Speeds are in m/s; a profile of any length is spread evenly over 24 hours (96 entries = 15-minute slots). A zero or missing speed falls back to `average_time`.
- `remove_edge` on an already closed road returns `"done": false`, since nothing changes.
- Phase 3 uses each road's average travel time, since the spec gives no clock for deliveries, and drivers do not need to return to the depot.

## Repository layout

```
.
├── Makefile                 # phase1, phase2, phase3, debug, clean
├── include/nlohmann/        # JSON library (single header)
├── Phase1/
│   ├── graph.hpp/.cpp       # Graph: storage, updates, Dijkstra (static and time-dependent), KNN
│   ├── queries.hpp/.cpp     # Phase 1 event handlers
│   ├── driver.hpp           # Shared command-line driver and timing
│   ├── main.cpp
│   ├── graph.json           # Five-node sample map
│   └── generator.py, queriesgenerator.py, expected_results.py
├── Phase2/
│   ├── kpaths.hpp/.cpp      # Yen's algorithm and diverse paths
│   ├── approx.hpp/.cpp      # Landmarks, weighted A*, batch handler
│   ├── main.cpp
│   └── queriesgenerator.py, check_results.py
└── Phase3/
    ├── scheduler.hpp/.cpp   # Matrix, insertion, local search, ruin and recreate
    ├── main.cpp
    └── ordersgenerator.py, check_schedule.py
```

## Author

**Harshal Arun Walke**, IIT Bombay
