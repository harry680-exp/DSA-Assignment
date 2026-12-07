"""Generate a Phase 1 query workload in the project's JSON format.

The workload mixes road closures, edge edits (including reopening closed
roads), shortest-path queries by distance and by time with random
constraints, and KNN queries with both metrics.
"""

from __future__ import annotations

import argparse
import json
import random
from pathlib import Path
from typing import Any, Dict, List


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Generate a Phase 1 query workload.")
    parser.add_argument("--graph", type=Path, required=True, help="Graph JSON the queries refer to.")
    parser.add_argument("--output", type=Path, default=Path("queries.json"), help="Destination JSON file.")
    parser.add_argument("--shortest-path", type=int, default=20, help="Number of shortest_path queries.")
    parser.add_argument("--remove-edge", type=int, default=5, help="Number of remove_edge events.")
    parser.add_argument("--modify-edge", type=int, default=5, help="Number of modify_edge events.")
    parser.add_argument("--knn", type=int, default=10, help="Number of knn queries.")
    parser.add_argument("--max-k", type=int, default=5, help="Upper bound for k in knn queries.")
    parser.add_argument("--constraint-rate", type=float, default=0.3,
                        help="Share of shortest_path queries that carry constraints.")
    parser.add_argument("--seed", type=int, default=None, help="Random seed for reproducibility.")
    return parser.parse_args()


def make_events(graph: Dict[str, Any], args: argparse.Namespace, rng: random.Random) -> List[dict]:
    nodes = graph["nodes"]
    node_ids = [n["id"] for n in nodes]
    edges = graph["edges"]
    pois = sorted({p for n in nodes for p in n.get("pois", [])}) or ["Restaurant"]
    road_types = sorted({e.get("road_type", "local") for e in edges})
    lats = [n["lat"] for n in nodes]
    lons = [n["lon"] for n in nodes]

    events: List[dict] = []
    removed: List[int] = []
    next_id = 1

    def shortest_path() -> dict:
        nonlocal next_id
        ev = {
            "type": "shortest_path",
            "id": next_id,
            "source": rng.choice(node_ids),
            "target": rng.choice(node_ids),
            "mode": rng.choice(["distance", "time"]),
        }
        if ev["mode"] == "time" and rng.random() < 0.5:
            ev["departure_time"] = rng.randrange(0, 86400, 900)
        if rng.random() < args.constraint_rate:
            forbidden = [n for n in rng.sample(node_ids, min(3, len(node_ids)))
                         if n not in (ev["source"], ev["target"])]
            ev["constraints"] = {
                "forbidden_nodes": forbidden,
                "forbidden_road_types": rng.sample(road_types, min(1, len(road_types))),
            }
        next_id += 1
        return ev

    def knn() -> dict:
        nonlocal next_id
        ev = {
            "type": "knn",
            "id": next_id,
            "poi": rng.choice(pois),
            "query_point": {"lat": round(rng.uniform(min(lats), max(lats)), 6),
                            "lon": round(rng.uniform(min(lons), max(lons)), 6)},
            "k": rng.randint(1, args.max_k),
            "metric": rng.choice(["euclidean", "shortest_path"]),
        }
        next_id += 1
        return ev

    def remove_edge() -> dict:
        e = rng.choice(edges)
        removed.append(e["id"])
        return {"type": "remove_edge", "edge_id": e["id"]}

    def modify_edge() -> dict:
        # Half the time reopen a closed road, otherwise edit an open one.
        if removed and rng.random() < 0.5:
            edge_id = removed.pop(rng.randrange(len(removed)))
            patch = {} if rng.random() < 0.5 else {"length": round(rng.uniform(50, 3000), 2)}
            return {"type": "modify_edge", "edge_id": edge_id, "patch": patch}
        e = rng.choice(edges)
        patch = {"length": round(e["length"] * rng.uniform(0.7, 1.5), 2),
                 "average_time": round(e["average_time"] * rng.uniform(0.7, 1.5), 2)}
        return {"type": "modify_edge", "edge_id": e["id"], "patch": patch}

    pool = ([shortest_path] * args.shortest_path + [knn] * args.knn +
            [remove_edge] * args.remove_edge + [modify_edge] * args.modify_edge)
    rng.shuffle(pool)
    for make in pool:
        events.append(make())
    return events


def main() -> None:
    args = parse_args()
    rng = random.Random(args.seed)
    with args.graph.open(encoding="utf-8") as fh:
        graph = json.load(fh)
    events = make_events(graph, args, rng)
    payload = {"meta": {"id": f"qset_{graph['meta'].get('id', 'graph')}_{args.seed}"}, "events": events}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2)
    print(f"Wrote {len(events)} events to {args.output}")


if __name__ == "__main__":
    main()
