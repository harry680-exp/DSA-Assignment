"""Check a ./phase2 output file against independent Python computations.

  k_shortest_paths            every path is a valid simple path with the stated
                              length, and the lengths equal the k smallest found
                              by brute-force enumeration (small graphs only)
                              or by an independent Yen implementation.
  k_shortest_paths_heuristic  every path is valid, simple and correctly measured.
  approx_shortest_path        share of answers within the allowed error, and
                              whether the batch met its time budget.
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import sys
from pathlib import Path


def load_adj(graph):
    adj = {n["id"]: [] for n in graph["nodes"]}
    for e in graph["edges"]:
        adj[e["u"]].append((e["v"], e["length"], e["id"]))
        if not e.get("oneway", False):
            adj[e["v"]].append((e["u"], e["length"], e["id"]))
    return adj


def dijkstra(adj, s, t, banned_edges=frozenset(), banned_nodes=frozenset()):
    dist, parent = {s: 0.0}, {}
    heap = [(0.0, s)]
    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue
        if u == t:
            break
        for v, w, eid in adj[u]:
            if v in banned_nodes or (u, v, eid) in banned_edges:
                continue
            if d + w < dist.get(v, math.inf):
                dist[v] = d + w
                parent[v] = (u, eid)
                heapq.heappush(heap, (dist[v], v))
    if t not in dist:
        return None
    nodes, edges = [t], []
    while nodes[-1] != s:
        u, eid = parent[nodes[-1]]
        edges.append((u, nodes[-1], eid))
        nodes.append(u)
    return dist[t], nodes[::-1], edges[::-1]


def yen(adj, s, t, k):
    """Independent Yen implementation over (u, v, edge id) triples."""
    first = dijkstra(adj, s, t)
    if first is None:
        return []
    A, B, seen = [first], [], {tuple(first[2])}
    while len(A) < k:
        _, pnodes, pedges = A[-1]
        for i in range(len(pnodes) - 1):
            root_nodes, root_edges = pnodes[:i], pedges[:i]
            banned = {p[2][i] for p in A if len(p[2]) > i and p[2][:i] == root_edges}
            spur = dijkstra(adj, pnodes[i], t, frozenset(banned), frozenset(root_nodes))
            if spur is None:
                continue
            edges = root_edges + spur[2]
            if tuple(edges) in seen:
                continue
            seen.add(tuple(edges))
            cost = sum(w for (u, v, eid) in edges for (vv, w, ee) in adj[u] if ee == eid and vv == v)
            heapq.heappush(B, (cost, root_nodes + spur[1], edges))
        if not B:
            break
        A.append(heapq.heappop(B))
    return A


def path_length(adj, path):
    """Length of the cheapest edge between consecutive nodes, or None if invalid."""
    total = 0.0
    for u, v in zip(path, path[1:]):
        ws = [w for vv, w, _ in adj.get(u, []) if vv == v]
        if not ws:
            return None
        total += min(ws)
    return total


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--graph", type=Path, required=True)
    ap.add_argument("--queries", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True, help="./phase2 output to check")
    args = ap.parse_args()

    graph = json.loads(args.graph.read_text())
    adj = load_adj(graph)
    events = json.loads(args.queries.read_text())["events"]
    results = json.loads(args.output.read_text())["results"]
    failures = 0

    for ev, res in zip(events, results):
        kind = ev["type"]
        if kind in ("k_shortest_paths", "k_shortest_paths_heuristic"):
            for p in res["paths"]:
                ln = path_length(adj, p["path"])
                simple = len(set(p["path"])) == len(p["path"])
                if ln is None or not simple or abs(ln - p["length"]) > 1e-6 * max(1, ln):
                    failures += 1
                    print(f"query {ev['id']}: invalid path or wrong length")
                    break
            if kind == "k_shortest_paths":
                ref = [c for c, _, _ in yen(adj, ev["source"], ev["target"], ev["k"])]
                got = [p["length"] for p in res["paths"]]
                if len(ref) != len(got) or any(abs(a - b) > 1e-6 * max(1, a) for a, b in zip(ref, got)):
                    failures += 1
                    print(f"query {ev['id']}: lengths {got[:5]} != reference {ref[:5]}")
        elif kind == "approx_shortest_path":
            tol = ev["acceptable_error_pct"] / 100.0
            ok = 0
            for q, d in zip(ev["queries"], res["distances"]):
                exact = dijkstra(adj, q["source"], q["target"])
                if exact is None:
                    ok += d == -1
                elif d >= 0 and abs(d - exact[0]) <= tol * max(exact[0], 1e-9) + 1e-9:
                    ok += 1
            n = len(ev["queries"])
            within = res["processing_time"] <= ev["time_budget_ms"]
            print(f"batch {ev['id']}: {ok}/{n} within {ev['acceptable_error_pct']}% | "
                  f"{res['processing_time']:.2f} ms of {ev['time_budget_ms']} ms budget"
                  f"{'' if within else '  OVER BUDGET'}")
            failures += not within

    print("all checks passed" if failures == 0 else f"{failures} failures")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
