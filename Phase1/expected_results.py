"""Reference solver for Phase 1, written independently of the C++ code.

Runs a query file against a graph with plain Python (simple, not fast) and
writes the expected results in the same format as ./phase1. Use compare
mode to diff an actual output file against it:

    python3 Phase1/expected_results.py --graph g.json --queries q.json --output expected.json
    python3 Phase1/expected_results.py --graph g.json --queries q.json --compare output.json
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

DAY = 86400.0
DEFAULT_SPEED = 10.0
TOL = 1e-6


class GraphState:
    def __init__(self, payload: Dict[str, Any]) -> None:
        self.nodes = {n["id"]: n for n in payload["nodes"]}
        self.edges: Dict[int, Dict[str, Any]] = {}
        self.adj: Dict[int, List[int]] = {nid: [] for nid in self.nodes}
        for e in payload["edges"]:
            e = dict(e)
            e["active"] = True
            self.edges[e["id"]] = e
            self.adj[e["u"]].append(e["id"])
            if e["v"] != e["u"]:
                self.adj[e["v"]].append(e["id"])

    # ---- updates ------------------------------------------------------
    def remove_edge(self, edge_id: int) -> bool:
        e = self.edges.get(edge_id)
        if e is None or not e["active"]:
            return False
        e["active"] = False
        return True

    def modify_edge(self, edge_id: int, patch: Dict[str, Any]) -> bool:
        e = self.edges.get(edge_id)
        if e is None or (e["active"] and not patch):
            return False
        for key in ("length", "average_time", "road_type", "oneway", "speed_profile"):
            if key in patch:
                e[key] = patch[key]
        e["active"] = True
        return True

    # ---- costs --------------------------------------------------------
    def neighbours(self, u: int):
        for eid in self.adj[u]:
            e = self.edges[eid]
            if not e["active"]:
                continue
            if e["u"] == u:
                yield e, e["v"]
            elif not e.get("oneway", False):
                yield e, e["u"]

    @staticmethod
    def static_time(e: Dict[str, Any]) -> float:
        if e.get("average_time", 0) > 0:
            return e["average_time"]
        speeds = [s for s in e.get("speed_profile", []) if s > 0]
        if speeds:
            return e["length"] / (sum(speeds) / len(speeds))
        return e["length"] / DEFAULT_SPEED

    def travel_time(self, e: Dict[str, Any], start: float) -> float:
        profile = e.get("speed_profile") or []
        if not profile:
            return self.static_time(e)
        slot_len = DAY / len(profile)
        fallback = e["length"] / self.static_time(e)
        left, t = e["length"], start
        for _ in range(len(profile) + 1):
            if left <= 1e-9:
                break
            day_t = t % DAY
            slot = min(int(day_t // slot_len), len(profile) - 1)
            speed = profile[slot] if profile[slot] > 0 else fallback
            slot_end = t - day_t + (slot + 1) * slot_len
            can = speed * (slot_end - t)
            if can >= left:
                t += left / speed
                left = 0.0
            else:
                left -= can
                t = slot_end
        if left > 1e-9:
            t += left / fallback
        return t - start

    # ---- queries ------------------------------------------------------
    def shortest_path(self, s: int, t: int, mode: str, banned_nodes, banned_types,
                      depart: float) -> Tuple[Optional[float], List[int]]:
        if s not in self.nodes or t not in self.nodes or s in banned_nodes or t in banned_nodes:
            return None, []
        dist = {s: 0.0}
        parent: Dict[int, int] = {}
        heap = [(0.0, s)]
        done = set()
        while heap:
            d, u = heapq.heappop(heap)
            if u in done:
                continue
            done.add(u)
            if u == t:
                break
            for e, v in self.neighbours(u):
                if v in banned_nodes or str(e.get("road_type", "")).lower() in banned_types:
                    continue
                w = e["length"] if mode == "distance" else self.travel_time(e, depart + d)
                if d + w < dist.get(v, math.inf):
                    dist[v] = d + w
                    parent[v] = u
                    heapq.heappush(heap, (dist[v], v))
        if t not in dist:
            return None, []
        path = [t]
        while path[-1] != s:
            path.append(parent[path[-1]])
        return dist[t], path[::-1]

    def all_distances(self, s: int) -> Dict[int, float]:
        dist = {s: 0.0}
        heap = [(0.0, s)]
        while heap:
            d, u = heapq.heappop(heap)
            if d > dist[u]:
                continue
            for e, v in self.neighbours(u):
                if d + e["length"] < dist.get(v, math.inf):
                    dist[v] = d + e["length"]
                    heapq.heappush(heap, (dist[v], v))
        return dist

    def knn(self, poi: str, lat: float, lon: float, k: int, metric: str) -> List[int]:
        poi = poi.lower()
        with_poi = [n for n in self.nodes.values() if poi in [p.lower() for p in n.get("pois", [])]]
        if metric == "shortest_path":
            start = min(self.nodes.values(),
                        key=lambda n: (math.hypot(n["lat"] - lat, n["lon"] - lon), n["id"]))["id"]
            dist = self.all_distances(start)
            ranked = sorted((dist[n["id"]], n["id"]) for n in with_poi if n["id"] in dist)
        else:
            ranked = sorted((math.hypot(n["lat"] - lat, n["lon"] - lon), n["id"]) for n in with_poi)
        return [nid for _, nid in ranked[:k]]


def evaluate(graph: Dict[str, Any], queries: Dict[str, Any]) -> List[Dict[str, Any]]:
    state = GraphState(graph)
    out = []
    for ev in queries.get("events", queries.get("queries", [])):
        kind = ev.get("type")
        if kind == "remove_edge":
            out.append({"done": state.remove_edge(ev["edge_id"])})
        elif kind == "modify_edge":
            out.append({"done": state.modify_edge(ev["edge_id"], ev.get("patch") or {})})
        elif kind == "shortest_path":
            mode = ev.get("mode", "distance").lower()
            c = ev.get("constraints", {})
            cost, path = state.shortest_path(
                ev["source"], ev["target"], mode, set(c.get("forbidden_nodes", [])),
                {r.lower() for r in c.get("forbidden_road_types", [])}, ev.get("departure_time", 0.0))
            res = {"id": ev.get("id"), "possible": cost is not None}
            if cost is not None:
                res["minimum_time" if mode == "time" else "minimum_distance"] = cost
                res["path"] = path
            out.append(res)
        elif kind == "knn":
            q = ev["query_point"]
            out.append({"id": ev.get("id"),
                        "nodes": state.knn(ev["poi"], q["lat"], q["lon"], ev["k"],
                                           ev.get("metric", "euclidean").lower())})
        else:
            out.append({"error": f"unknown event type {kind}"})
    return out


def compare(expected: List[Dict[str, Any]], actual: List[Dict[str, Any]]) -> int:
    """Return the number of mismatching results; costs must match to 1e-6 relative."""
    bad = 0
    for i, (exp, act) in enumerate(zip(expected, actual)):
        for key, val in exp.items():
            got = act.get(key)
            if isinstance(val, float):
                ok = got is not None and abs(got - val) <= TOL * max(1.0, abs(val))
            elif key == "path":
                continue  # ties can give different, equally short paths; cost is checked instead
            else:
                ok = got == val
            if not ok:
                bad += 1
                print(f"event {i}: {key} expected {val!r}, got {got!r}")
                break
    if len(expected) != len(actual):
        bad += 1
        print(f"expected {len(expected)} results, got {len(actual)}")
    return bad


def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 1 reference solver and checker.")
    parser.add_argument("--graph", type=Path, required=True)
    parser.add_argument("--queries", type=Path, required=True)
    parser.add_argument("--output", type=Path, help="Write expected results here.")
    parser.add_argument("--compare", type=Path, help="Check an actual phase1 output file.")
    args = parser.parse_args()

    graph = json.loads(args.graph.read_text(encoding="utf-8"))
    queries = json.loads(args.queries.read_text(encoding="utf-8"))
    expected = evaluate(graph, queries)

    if args.output:
        args.output.write_text(json.dumps({"meta": queries.get("meta", {}), "results": expected},
                                          indent=2), encoding="utf-8")
        print(f"Wrote {len(expected)} expected results to {args.output}")
    if args.compare:
        actual = json.loads(args.compare.read_text(encoding="utf-8"))["results"]
        bad = compare(expected, actual)
        print(f"{len(expected) - bad}/{len(expected)} results match")
        sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
