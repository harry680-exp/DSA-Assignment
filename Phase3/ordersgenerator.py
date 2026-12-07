"""Generate a Phase 3 delivery problem for a graph.

Pickups can be clustered around a few "restaurant" hubs (as in food delivery)
or spread uniformly; drop-offs are uniform over the map.
"""

from __future__ import annotations

import argparse
import json
import random
from pathlib import Path


def main() -> None:
    ap = argparse.ArgumentParser(description="Generate a Phase 3 delivery problem.")
    ap.add_argument("--graph", type=Path, required=True)
    ap.add_argument("--output", type=Path, default=Path("orders.json"))
    ap.add_argument("--orders", type=int, default=50, help="Number of orders.")
    ap.add_argument("--drivers", type=int, default=5, help="Number of delivery drivers.")
    ap.add_argument("--hubs", type=int, default=0,
                    help="If > 0, pickups come from this many hub nodes (restaurants, stores).")
    ap.add_argument("--objective", choices=["total", "max"], default="total")
    ap.add_argument("--time-limit-ms", type=float, default=2000.0)
    ap.add_argument("--seed", type=int, default=None)
    args = ap.parse_args()

    rng = random.Random(args.seed)
    graph = json.loads(args.graph.read_text(encoding="utf-8"))
    ids = [n["id"] for n in graph["nodes"]]
    depot = rng.choice(ids)
    hubs = rng.sample(ids, min(args.hubs, len(ids))) if args.hubs > 0 else []

    orders = []
    for oid in range(1, args.orders + 1):
        pickup = rng.choice(hubs) if hubs else rng.choice(ids)
        dropoff = rng.choice(ids)
        while dropoff == pickup and len(ids) > 1:
            dropoff = rng.choice(ids)
        orders.append({"order_id": oid, "pickup": pickup, "dropoff": dropoff})

    problem = {
        "orders": orders,
        "fleet": {"num_delievery_guys": args.drivers, "depot_node": depot},
        "objective": args.objective,
        "time_limit_ms": args.time_limit_ms,
    }
    args.output.write_text(json.dumps(problem, indent=2), encoding="utf-8")
    print(f"Wrote {args.orders} orders for {args.drivers} drivers to {args.output}")


if __name__ == "__main__":
    main()
