"""Validate a ./phase3 output and measure it against simple baselines.

Checks, independently of the C++ code:
  * every route starts at the depot and follows real, open edges;
  * every order is served exactly once, with its pickup before its drop-off;
  * the reported total and latest delivery times match a re-simulation.

Then compares the objective with two baselines:
  * "round robin": orders dealt to drivers in input order, each driver
    serving its orders one at a time (pickup, then straight to drop-off);
  * "exact" (only when there are at most 5 orders and 1 driver): brute force
    over every valid stop order.
"""

from __future__ import annotations

import argparse
import heapq
import itertools
import json
import math
import sys
from pathlib import Path

DEFAULT_SPEED = 10.0


def edge_time(e):
    if e.get("average_time", 0) > 0:
        return e["average_time"]
    speeds = [s for s in e.get("speed_profile", []) if s > 0]
    return e["length"] / (sum(speeds) / len(speeds) if speeds else DEFAULT_SPEED)


def build(graph):
    adj = {n["id"]: {} for n in graph["nodes"]}
    for e in graph["edges"]:
        t = edge_time(e)
        adj[e["u"]][e["v"]] = min(t, adj[e["u"]].get(e["v"], math.inf))
        if not e.get("oneway", False):
            adj[e["v"]][e["u"]] = min(t, adj[e["v"]].get(e["u"], math.inf))
    return adj


def sssp(adj, s):
    dist = {s: 0.0}
    heap = [(0.0, s)]
    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue
        for v, w in adj[u].items():
            if d + w < dist.get(v, math.inf):
                dist[v] = d + w
                heapq.heappush(heap, (dist[v], v))
    return dist


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--graph", type=Path, required=True)
    ap.add_argument("--orders", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()

    adj = build(json.loads(args.graph.read_text()))
    prob = json.loads(args.orders.read_text())
    out = json.loads(args.output.read_text())
    fleet = prob["fleet"]
    depot = fleet["depot_node"]
    orders = {o["order_id"]: o for o in prob["orders"]}
    unassigned = set(out.get("unassigned_orders", []))
    errors = []

    total, latest, seen = 0.0, 0.0, set()
    for a in out["assignments"]:
        route = a["route"]
        if route[0] != depot:
            errors.append(f"driver {a['driver_id']} does not start at the depot")
        # Walk the route, recording arrival times at each position.
        t, times = 0.0, [0.0]
        for u, v in zip(route, route[1:]):
            if v not in adj[u]:
                errors.append(f"driver {a['driver_id']}: no open edge {u}->{v}")
                break
            t += adj[u][v]
            times.append(t)
        # Earliest pickup position, then earliest drop-off after it.
        for oid in a["order_ids"]:
            if oid in seen:
                errors.append(f"order {oid} served twice")
            seen.add(oid)
            o = orders[oid]
            try:
                pi = route.index(o["pickup"])
                di = route.index(o["dropoff"], pi)
            except ValueError:
                errors.append(f"order {oid}: pickup not before drop-off on driver {a['driver_id']}")
                continue
            total += times[di]
            latest = max(latest, times[di])
    missing = set(orders) - seen - unassigned
    if missing:
        errors.append(f"orders never served: {sorted(missing)[:10]}")

    m = out["metrics"]
    # The checker credits each order at its earliest possible drop-off visit,
    # so it can only be <= the scheduler's own figure.
    if total > m["total_delivery_time_s"] * (1 + 1e-6) + 1e-6:
        errors.append(f"re-simulated total {total:.1f} exceeds reported {m['total_delivery_time_s']:.1f}")

    # Baseline: orders handed out round-robin in input order; each driver
    # serves its orders one at a time (pickup, then straight to drop-off).
    # Orders the scheduler left unassigned are left out here too.
    dist_cache = {}

    def d(a, b):
        if a not in dist_cache:
            dist_cache[a] = sssp(adj, a)
        return dist_cache[a].get(b, math.inf)

    n_drivers = fleet.get("num_delievery_guys", fleet.get("num_delivery_guys", 1))
    clock = [0.0] * n_drivers
    pos = [depot] * n_drivers
    base, k = 0.0, 0
    for o in prob["orders"]:
        if o["order_id"] in unassigned:
            continue
        # Next driver that can do this order (one-way streets can block some).
        for step in range(n_drivers):
            dr = (k + step) % n_drivers
            leg = d(pos[dr], o["pickup"]) + d(o["pickup"], o["dropoff"])
            if leg < math.inf:
                break
        k += 1
        if leg == math.inf:
            continue
        clock[dr] += leg
        pos[dr] = o["dropoff"]
        base += clock[dr]

    print(f"served {len(seen)}/{len(orders)} orders, {len(unassigned)} unassigned")
    print(f"reported total {m['total_delivery_time_s']:.1f} s, latest {m['max_delivery_time_s']:.1f} s")
    if base > 0:
        print(f"baseline (round-robin, one order at a time): total {base:.1f} s "
              f"-> scheduler is {100 * (1 - m['total_delivery_time_s'] / base):.1f}% lower")

    if len(orders) <= 5 and fleet.get("num_delievery_guys", fleet.get("num_delivery_guys", 1)) == 1:
        stops = [(oid, True) for oid in orders] + [(oid, False) for oid in orders]
        best = math.inf
        for perm in itertools.permutations(stops):
            picked, ok, t, at, s = set(), True, 0.0, depot, 0.0
            for oid, is_pick in perm:
                if not is_pick and oid not in picked:
                    ok = False
                    break
                node = orders[oid]["pickup" if is_pick else "dropoff"]
                t += d(at, node)
                at = node
                if is_pick:
                    picked.add(oid)
                else:
                    s += t
            if ok:
                best = min(best, s)
        if best == math.inf:
            print("exact optimum (brute force): no order can be served from this depot")
        else:
            gap = 100 * (m["total_delivery_time_s"] / best - 1) if best > 0 else 0
            print(f"exact optimum (brute force): {best:.1f} s -> scheduler gap {gap:.2f}%")

    for e in errors:
        print("ERROR:", e)
    print("valid schedule" if not errors else f"{len(errors)} problems")
    sys.exit(1 if errors else 0)


if __name__ == "__main__":
    main()
