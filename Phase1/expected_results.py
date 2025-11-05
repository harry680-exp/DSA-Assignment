"""Produce expected outputs for the Phase 1 graph queries.

Load a graph JSON and its associated queries JSON, execute the same
operations the C++ Graph implementation supports, and dump the
per-query results to a JSON file. The output can then be used as a
reference to validate another implementation.
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
from pathlib import Path
from typing import Any, Dict, Iterable, List, Tuple


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Evaluate graph queries and emit expected results.")
    parser.add_argument(
        "--graph", type=Path, default=Path("Phase1/input/graph.json"), help="Input graph JSON path."
    )
    parser.add_argument(
    "--queries", type=Path, default=Path("Phase1/input/queries.json"), help="Query workload JSON path."
    )
    parser.add_argument(
    "--output", type=Path, default=Path("Phase1/input/expected_results.json"), help="Destination JSON file."
    )
    return parser.parse_args()


class GraphState:
    def __init__(self, payload: Dict[str, Any]) -> None:
        self.nodes: Dict[int, Dict[str, Any]] = {}
        self.edges: Dict[int, Dict[str, Any]] = {}
        self.adj: Dict[int, List[int]] = {}
        self._load(payload)

    def _load(self, payload: Dict[str, Any]) -> None:
        for node in payload.get("nodes", []):
            node_id = int(node["id"])
            self.nodes[node_id] = dict(node)
            self.adj.setdefault(node_id, [])

        for edge in payload.get("edges", []):
            edge_id = int(edge["id"])
            record = dict(edge)
            record.setdefault("active", True)
            record["u"] = int(record["u"])
            record["v"] = int(record["v"])
            self.edges[edge_id] = record
            self.adj.setdefault(record["u"], []).append(edge_id)
            if not record.get("oneway", False):
                self.adj.setdefault(record["v"], []).append(edge_id)

    def remove_edge(self, edge_id: int) -> bool:
        edge = self.edges.get(edge_id)
        if edge is None:
            return False
        edge["active"] = False
        return True

    def modify_edge(self, edge_id: int, patch: Dict[str, Any]) -> bool:
        edge = self.edges.get(edge_id)
        if edge is None:
            return False
        for key, value in patch.items():
            if key == "speed_profile" and isinstance(value, Iterable):
                edge[key] = list(value)
            else:
                edge[key] = value
        return True

    def shortest_path(self, source: int, target: int) -> Tuple[float, List[int]]:
        if source not in self.nodes or target not in self.nodes:
            return -1.0, []
        dist: Dict[int, float] = {node_id: math.inf for node_id in self.nodes}
        parent: Dict[int, int] = {node_id: -1 for node_id in self.nodes}
        dist[source] = 0.0
        heap: List[Tuple[float, int]] = [(0.0, source)]

        while heap:
            d, u = heapq.heappop(heap)
            if d > dist[u]:
                continue
            for edge_id in self.adj.get(u, []):
                edge = self.edges[edge_id]
                if not edge.get("active", True):
                    continue
                if edge["u"] == u:
                    v = edge["v"]
                else:
                    v = edge["u"]
                weight = float(edge.get("length", 0.0))
                if dist[u] + weight < dist[v]:
                    dist[v] = dist[u] + weight
                    parent[v] = u
                    heapq.heappush(heap, (dist[v], v))

        if not math.isfinite(dist[target]):
            return -1.0, []

        path: List[int] = []
        cur = target
        while cur != -1:
            path.append(cur)
            cur = parent[cur]
        path.reverse()
        return dist[target], path

    def knn(self, _poi: str, _lat: float, _lon: float, _k: int, _metric: str) -> List[int]:
        return []


def evaluate(graph_path: Path, queries_path: Path) -> Dict[str, Any]:
    graph_payload = json.loads(graph_path.read_text(encoding="utf-8"))
    state = GraphState(graph_payload)
    queries_doc = json.loads(queries_path.read_text(encoding="utf-8"))
    queries = queries_doc.get("queries", [])

    results: List[Dict[str, Any]] = []
    for query in queries:
        qtype = query.get("type")
        if qtype == "remove_edge":
            edge_id = int(query["edge_id"])
            success = state.remove_edge(edge_id)
            results.append({"type": qtype, "edge_id": edge_id, "success": success})
        elif qtype == "modify_edge":
            edge_id = int(query["edge_id"])
            patch = query.get("patch", {})
            success = state.modify_edge(edge_id, patch)
            results.append({"type": qtype, "edge_id": edge_id, "success": success})
        elif qtype == "shortest_path":
            source = int(query["source"])
            target = int(query["target"])
            distance, path = state.shortest_path(source, target)
            results.append({"type": qtype, "source": source, "target": target, "distance": distance, "path": path})
        elif qtype == "knn":
            poi = query.get("poi", "")
            lat = float(query.get("lat", 0.0))
            lon = float(query.get("lon", 0.0))
            k = int(query.get("k", 1))
            metric = query.get("metric", "euclidean")
            nodes = state.knn(poi, lat, lon, k, metric)
            results.append(
                {
                    "type": qtype,
                    "poi": poi,
                    "lat": lat,
                    "lon": lon,
                    "k": k,
                    "metric": metric,
                    "nodes": nodes,
                }
            )
        else:
            results.append({"type": qtype, "error": "unsupported query"})

    return {
        "meta": {
            "graph_id": graph_payload.get("meta", {}).get("id", "unknown"),
            "queries": len(queries),
        },
        "results": results,
    }


def main() -> None:
    args = parse_args()
    expected = evaluate(args.graph, args.queries)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(expected, indent=2), encoding="utf-8")
    print(f"Wrote expected results for {expected['meta']['queries']} queries to {args.output}")


if __name__ == "__main__":
    main()
