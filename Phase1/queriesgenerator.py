"""Utility to generate synthetic query workloads for the Phase 1 graph API."""

from __future__ import annotations

import argparse
import json
import random
from pathlib import Path
from typing import Any, Dict, Iterable, List, Sequence


def parse_args() -> argparse.Namespace:
	parser = argparse.ArgumentParser(description="Generate a JSON query workload.")
	parser.add_argument(
		"--graph", type=Path, default=Path("Phase1/input/graph.json"), help="Source graph JSON file."
	)
	parser.add_argument(
		"--output", type=Path, default=Path("Phase1/input/queries.json"), help="Destination JSON file."
	)
	parser.add_argument("--shortest-path", type=int, default=5, help="Number of shortest_path queries to emit.")
	parser.add_argument("--remove-edge", type=int, default=2, help="Number of removeEdge queries to emit.")
	parser.add_argument("--modify-edge", type=int, default=2, help="Number of modifyEdge queries to emit.")
	parser.add_argument("--knn", type=int, default=3, help="Number of kNN queries to emit.")
	parser.add_argument("--max-k", type=int, default=5, help="Upper bound for k in kNN queries.")
	parser.add_argument("--seed", type=int, default=None, help="Random seed for reproducibility.")
	return parser.parse_args()


def load_graph(graph_path: Path) -> Dict[str, Any]:
	with graph_path.open("r", encoding="utf-8") as fh:
		return json.load(fh)


def node_ids(graph: Dict[str, Any]) -> List[int]:
	return [int(node["id"]) for node in graph.get("nodes", [])]


def edge_ids(graph: Dict[str, Any]) -> List[int]:
	return [int(edge["id"]) for edge in graph.get("edges", [])]


def collect_pois(graph: Dict[str, Any]) -> List[str]:
	seen = []
	for node in graph.get("nodes", []):
		for poi in node.get("pois", []):
			if poi not in seen:
				seen.append(poi)
	return seen


def pick_distinct_pairs(items: Sequence[int], count: int, rng: random.Random) -> List[Sequence[int]]:
	if len(items) < 2:
		return []
	pairs: List[Sequence[int]] = []
	seen: set[tuple[int, int]] = set()
	for _ in range(count * 3):
		u, v = rng.sample(items, 2)
		pair = (u, v)
		if pair in seen:
			continue
		seen.add(pair)
		pairs.append(pair)
		if len(pairs) >= count:
			break
	return pairs


def random_patch(edge: Dict[str, Any], rng: random.Random) -> Dict[str, Any]:
	patch: Dict[str, Any] = {}
	if "length" in edge and rng.random() < 0.7:
		patch["length"] = round(max(1.0, edge["length"] * rng.uniform(0.7, 1.3)), 2)
	if "average_time" in edge and rng.random() < 0.7:
		patch["average_time"] = round(max(0.5, edge["average_time"] * rng.uniform(0.7, 1.4)), 2)
	if "road_type" in edge and rng.random() < 0.5:
		candidates = ["residential", "primary", "secondary", "tertiary", "expressway"]
		patch["road_type"] = rng.choice(candidates)
	if "oneway" in edge and rng.random() < 0.4:
		patch["oneway"] = not bool(edge["oneway"])
	if "speed_profile" in edge and rng.random() < 0.5:
		base = edge["speed_profile"]
		if isinstance(base, Iterable):
			profile = []
			for value in list(base)[:24]:
				scaled = float(value) * rng.uniform(0.6, 1.3)
				profile.append(round(max(5.0, scaled), 2))
			if profile:
				patch["speed_profile"] = profile
	if not patch:
		patch["length"] = round(max(1.0, edge.get("length", 50.0) * rng.uniform(0.9, 1.1)), 2)
	return patch


def haversine_jitter(value: float, span: float, rng: random.Random) -> float:
	return value + rng.uniform(-span, span)


def build_queries(graph: Dict[str, Any], args: argparse.Namespace, rng: random.Random) -> Dict[str, Any]:
	nodes = node_ids(graph)
	edges = graph.get("edges", [])
	edge_lookup = {int(edge["id"]): edge for edge in edges}
	poi_labels = collect_pois(graph) or ["Restaurant"]

	queries: List[Dict[str, Any]] = []

	for edge_id in rng.sample(edge_ids(graph), k=min(args.remove_edge, len(edge_lookup))):
		queries.append({"type": "remove_edge", "edge_id": int(edge_id)})

	for edge_id in rng.sample(edge_ids(graph), k=min(args.modify_edge, len(edge_lookup))):
		edge = edge_lookup[int(edge_id)]
		queries.append({"type": "modify_edge", "edge_id": int(edge_id), "patch": random_patch(edge, rng)})

	for source, target in pick_distinct_pairs(nodes, args.shortest_path, rng):
		queries.append({"type": "shortest_path", "source": int(source), "target": int(target)})

	metrics = ["SHORTEST_PATH", "EUCLIDEAN"]
	if nodes:
		original_nodes = {int(node["id"]): node for node in graph.get("nodes", [])}
	else:
		original_nodes = {}
	for _ in range(args.knn):
		if not nodes:
			break
		anchor = original_nodes.get(rng.choice(nodes), {})
		lat = haversine_jitter(float(anchor.get("lat", 0.0)), 0.002, rng)
		lon = haversine_jitter(float(anchor.get("lon", 0.0)), 0.002, rng)
		k_value = max(1, min(args.max_k, rng.randint(1, args.max_k)))
		queries.append(
			{
				"type": "knn",
				"poi": rng.choice(poi_labels),
				"coordinate": {"lat": round(lat, 6), "lon": round(lon, 6)},
				"k": k_value,
				"metric": rng.choice(metrics),
			}
		)

	return {
		"meta": {
			"graph_id": graph.get("meta", {}).get("id", "unknown"),
			"description": "Synthetic query workload",
			"counts": {
				"remove_edge": sum(1 for q in queries if q["type"] == "remove_edge"),
				"modify_edge": sum(1 for q in queries if q["type"] == "modify_edge"),
				"shortest_path": sum(1 for q in queries if q["type"] == "shortest_path"),
				"knn": sum(1 for q in queries if q["type"] == "knn"),
			},
		},
		"queries": queries,
	}


def main() -> None:
	args = parse_args()
	if args.max_k < 1:
		raise SystemExit("--max-k must be at least 1")
	rng = random.Random(args.seed)
	graph = load_graph(args.graph)
	payload = build_queries(graph, args, rng)
	args.output.parent.mkdir(parents=True, exist_ok=True)
	with args.output.open("w", encoding="utf-8") as fh:
		json.dump(payload, fh, indent=2)
	print(f"Wrote {len(payload['queries'])} queries to {args.output}")


if __name__ == "__main__":
	main()
