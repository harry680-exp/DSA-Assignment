"""Synthetic road graph generator.

This script creates a road network graph in the JSON format consumed by Phase 1.
It lets you control the number of nodes, edge density, bounding box, and
random seed so you can generate repeatable test fixtures.
"""

from __future__ import annotations

import argparse
import json
import math
import random
from pathlib import Path
from typing import Iterable, List, Tuple

# Default data used when the caller does not provide overrides.
DEFAULT_POIS: Tuple[str, ...] = (
    "Restaurant",
    "Hospital",
    "Cafe",
    "School",
    "Mall",
    "Park",
    "Gas Station",
    "Pharmacy",
)
DEFAULT_ROAD_TYPES: Tuple[str, ...] = (
    "residential",
    "primary",
    "secondary",
    "tertiary",
    "expressway",
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Generate a synthetic road graph JSON file.")
    parser.add_argument("--nodes", type=int, default=10, help="Number of nodes to generate (>= 2).")
    parser.add_argument(
        "--edges",
        type=int,
        default=None,
        help="Number of edges to generate. Defaults to roughly 2 * nodes, clamped to a simple graph.",
    )
    parser.add_argument(
        "--lat-range",
        type=float,
        nargs=2,
        metavar=("MIN", "MAX"),
        default=(19.00, 19.10),
        help="Latitude bounds used for uniform sampling.",
    )
    parser.add_argument(
        "--lon-range",
        type=float,
        nargs=2,
        metavar=("MIN", "MAX"),
        default=(72.80, 72.95),
        help="Longitude bounds used for uniform sampling.",
    )
    parser.add_argument(
        "--max-pois-per-node",
        type=int,
        default=2,
        help="Maximum number of POIs associated with a node.",
    )
    parser.add_argument(
        "--graph-id",
        type=str,
        default=None,
        help="Graph identifier stored in meta.id. Defaults to synthetic_<nodes>_<seed>.",
    )
    parser.add_argument(
        "--description",
        type=str,
        default="Synthetic test map",
        help="Free form description stored in meta.description.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("Phase1/input/graph.json"),
        help="Path of the JSON file to write.",
    )
    parser.add_argument("--seed", type=int, default=None, help="Random seed for reproducible graphs.")
    parser.add_argument(
        "--pois",
        type=str,
        nargs="*",
        default=list(DEFAULT_POIS),
        help="POI labels to sample from. Defaults to a small curated list.",
    )
    parser.add_argument(
        "--road-types",
        type=str,
        nargs="*",
        default=list(DEFAULT_ROAD_TYPES),
        help="Road types to sample from. Defaults to {default}.",
    )
    parser.add_argument(
        "--speed-profile",
        action="store_true",
        help="Include a 24 element hourly speed profile per edge.",
    )
    return parser.parse_args()


def haversine_meters(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Approximate distance between two lat/lon points in meters."""

    r_earth = 6_371_000.0
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    d_phi = math.radians(lat2 - lat1)
    d_lambda = math.radians(lon2 - lon1)

    a = math.sin(d_phi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(d_lambda / 2.0) ** 2
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))
    return r_earth * c


def generate_nodes(
    count: int,
    lat_range: Tuple[float, float],
    lon_range: Tuple[float, float],
    pois: Iterable[str],
    max_pois: int,
    rng: random.Random,
) -> List[dict]:
    pois = list(dict.fromkeys(pois))  # Preserve order while removing duplicates.
    nodes = []
    for node_id in range(count):
        lat = rng.uniform(*lat_range)
        lon = rng.uniform(*lon_range)
        num_pois = rng.randint(0, min(max_pois, len(pois)))
        node_pois = rng.sample(pois, num_pois) if num_pois else []
        nodes.append(
            {
                "id": node_id,
                "lat": round(lat, 6),
                "lon": round(lon, 6),
                "pois": sorted(node_pois),
            }
        )
    return nodes


def ensure_edge_limits(node_count: int, requested_edges: int | None) -> int:
    max_edges = node_count * (node_count - 1) // 2
    default_edges = min(max(node_count - 1, node_count * 2), max_edges)
    if requested_edges is None:
        return default_edges
    if requested_edges < node_count - 1:
        raise ValueError("Number of edges must be at least nodes - 1 to keep the graph connected.")
    if requested_edges > max_edges:
        raise ValueError("Too many edges requested for a simple undirected graph.")
    return requested_edges


def generate_edges(
    nodes: List[dict],
    edge_count: int,
    road_types: Iterable[str],
    include_speed_profile: bool,
    rng: random.Random,
) -> List[dict]:
    road_types = list(dict.fromkeys(road_types)) or list(DEFAULT_ROAD_TYPES)
    adjacency = {node["id"]: set() for node in nodes}
    edges: List[dict] = []
    next_edge_id = 1_000

    # Build a random spanning tree first to guarantee connectivity.
    remaining = set(node["id"] for node in nodes)
    current = remaining.pop()
    connected = {current}
    while remaining:
        neighbor = rng.choice(tuple(remaining))
        target = rng.choice(tuple(connected))
        edges.append(
            build_edge(
                nodes,
                next_edge_id,
                target,
                neighbor,
                road_types,
                include_speed_profile,
                rng,
            )
        )
        adjacency[target].add(neighbor)
        adjacency[neighbor].add(target)
        connected.add(neighbor)
        remaining.remove(neighbor)
        next_edge_id += 1

    # Add extra edges until we reach the target count.
    node_ids = [node["id"] for node in nodes]
    while len(edges) < edge_count:
        u, v = rng.sample(node_ids, 2)
        if v in adjacency[u]:
            continue
        edges.append(
            build_edge(nodes, next_edge_id, u, v, road_types, include_speed_profile, rng)
        )
        adjacency[u].add(v)
        adjacency[v].add(u)
        next_edge_id += 1

    return edges


def build_edge(
    nodes: List[dict],
    edge_id: int,
    u: int,
    v: int,
    road_types: List[str],
    include_speed_profile: bool,
    rng: random.Random,
) -> dict:
    node_map = {node["id"]: node for node in nodes}
    node_u = node_map[u]
    node_v = node_map[v]
    length = max(50.0, haversine_meters(node_u["lat"], node_u["lon"], node_v["lat"], node_v["lon"]))
    base_speed = rng.uniform(20.0, 70.0)  # km/h
    average_time = (length / 1000.0) / base_speed * 60.0  # minutes
    edge = {
        "id": edge_id,
        "u": u,
        "v": v,
        "length": round(length, 2),
        "average_time": round(average_time, 2),
        "oneway": bool(rng.random() < 0.2),
        "road_type": rng.choice(road_types),
    }
    if include_speed_profile:
        # Mild daily variability around the base speed.
        multipliers = [rng.uniform(0.6, 1.2) for _ in range(24)]
        speeds = [int(max(10.0, base_speed * m)) for m in multipliers]
        edge["speed_profile"] = speeds
    return edge


def main() -> None:
    args = parse_args()
    if args.nodes < 2:
        raise SystemExit("--nodes must be at least 2")
    lat_bounds = tuple(sorted(args.lat_range))  # type: ignore[arg-type]
    lon_bounds = tuple(sorted(args.lon_range))  # type: ignore[arg-type]
    rng = random.Random(args.seed)

    node_count = args.nodes
    edge_count = ensure_edge_limits(node_count, args.edges)

    nodes = generate_nodes(node_count, lat_bounds, lon_bounds, args.pois, args.max_pois_per_node, rng)
    edges = generate_edges(nodes, edge_count, args.road_types, args.speed_profile, rng)

    graph_id = args.graph_id or f"synthetic_{node_count}_{args.seed or rng.randrange(10_000)}"
    graph = {
        "meta": {
            "id": graph_id,
            "nodes": node_count,
            "description": args.description,
        },
        "nodes": nodes,
        "edges": edges,
    }

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as fh:
        json.dump(graph, fh, indent=2)
    print(f"Wrote graph with {node_count} nodes and {len(edges)} edges to {args.output}")


if __name__ == "__main__":
    main()
