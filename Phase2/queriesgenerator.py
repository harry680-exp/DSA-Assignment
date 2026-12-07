"""Generate a Phase 2 workload: exact and diverse K shortest paths, plus
batches of approximate shortest-path queries with a time budget."""

from __future__ import annotations

import argparse
import json
import random
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate a Phase 2 query workload.")
    parser.add_argument("--graph", type=Path, required=True)
    parser.add_argument("--output", type=Path, default=Path("queries2.json"))
    parser.add_argument("--ksp", type=int, default=10, help="Number of exact k_shortest_paths queries.")
    parser.add_argument("--heuristic", type=int, default=10, help="Number of diverse-path queries.")
    parser.add_argument("--batches", type=int, default=2, help="Number of approx_shortest_path batches.")
    parser.add_argument("--batch-size", type=int, default=500, help="Queries per approximate batch.")
    parser.add_argument("--budget-ms", type=float, default=50.0, help="Time budget per batch.")
    parser.add_argument("--error-pct", type=float, default=5.0, help="Acceptable error per answer.")
    parser.add_argument("--max-k", type=int, default=10)
    parser.add_argument("--seed", type=int, default=None)
    args = parser.parse_args()

    rng = random.Random(args.seed)
    graph = json.loads(args.graph.read_text(encoding="utf-8"))
    ids = [n["id"] for n in graph["nodes"]]
    events, next_id = [], 1

    def pair():
        s = rng.choice(ids)
        t = rng.choice(ids)
        while t == s and len(ids) > 1:
            t = rng.choice(ids)
        return s, t

    for _ in range(args.ksp):
        s, t = pair()
        events.append({"type": "k_shortest_paths", "id": next_id, "source": s, "target": t,
                       "k": rng.randint(2, args.max_k), "mode": "distance"})
        next_id += 1
    for _ in range(args.heuristic):
        s, t = pair()
        op = round(rng.uniform(0.3, 0.9), 2)
        events.append({"type": "k_shortest_paths_heuristic", "id": next_id, "source": s, "target": t,
                       "k": rng.randint(2, min(5, args.max_k)),
                       "heuristic": {"overlap_penalty": op, "distance_penalty": round(1 - op, 2)}})
        next_id += 1
    for _ in range(args.batches):
        queries = []
        for _ in range(args.batch_size):
            s, t = pair()
            queries.append({"source": s, "target": t})
        events.append({"type": "approx_shortest_path", "id": next_id, "queries": queries,
                       "time_budget_ms": args.budget_ms, "acceptable_error_pct": args.error_pct})
        next_id += 1

    rng.shuffle(events)
    args.output.write_text(json.dumps({"meta": {"id": f"phase2_{args.seed}"}, "events": events}, indent=2),
                           encoding="utf-8")
    print(f"Wrote {len(events)} events to {args.output}")


if __name__ == "__main__":
    main()
