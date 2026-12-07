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
    "local",
    "primary",
    "secondary",
    "tertiary",
    "expressway",
)

# Typical free-flow speeds (m/s) per road type, used to derive travel times.
ROAD_TYPE_SPEED = {
    "local": 8.0,
    "tertiary": 10.0,
    "secondary": 12.5,
    "primary": 15.0,
    "expressway": 22.0,
}

SLOTS_PER_DAY = 96  # 15-minute slots, as in the project spec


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
        "--layout",
        choices=["geometric", "random"],
        default="geometric",
        help="geometric: roads join nearby places, like a real map (default). "
             "random: roads join random pairs of places.",
    )
    parser.add_argument(
        "--speed-profile",
        action="store_true",
        help="Include a 96-slot (15-minute) speed profile per edge, with rush-hour slow-downs.",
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
    node_map = {node["id"]: node for node in nodes}
    adjacency = {node["id"]: set() for node in nodes}
    edges: List[dict] = []
    next_edge_id = 1_000

    # Build a random spanning tree first to guarantee connectivity: visit the
    # nodes in random order and join each one to a node visited before it.
    order = [node["id"] for node in nodes]
    rng.shuffle(order)
    for idx in range(1, len(order)):
        neighbor = order[idx]
        target = order[rng.randrange(idx)]
        edges.append(
            build_edge(
                node_map,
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
        next_edge_id += 1

    # Add extra edges until we reach the target count.
    node_ids = [node["id"] for node in nodes]
    while len(edges) < edge_count:
        u, v = rng.sample(node_ids, 2)
        if v in adjacency[u]:
            continue
        edges.append(
            build_edge(node_map, next_edge_id, u, v, road_types, include_speed_profile, rng)
        )
        adjacency[u].add(v)
        adjacency[v].add(u)
        next_edge_id += 1

    return edges


def rush_hour_factor(slot: int) -> float:
    """Speed multiplier for a 15-minute slot: slow at 9:00 and 18:30, fast at night."""
    hour = slot / 4.0
    morning = math.exp(-((hour - 9.0) ** 2) / 2.0)
    evening = math.exp(-((hour - 18.5) ** 2) / 2.5)
    return 1.15 - 0.55 * max(morning, evening)


class SpatialGrid:
    """Uniform grid over the map for fast nearest-node lookups."""

    def __init__(self, nodes: List[dict], cells_per_side: int) -> None:
        self.n = max(1, cells_per_side)
        self.min_lat = min(nd["lat"] for nd in nodes)
        self.min_lon = min(nd["lon"] for nd in nodes)
        self.dlat = (max(nd["lat"] for nd in nodes) - self.min_lat) / self.n or 1e-9
        self.dlon = (max(nd["lon"] for nd in nodes) - self.min_lon) / self.n or 1e-9
        self.cells: dict = {}
        self.pos = {nd["id"]: (nd["lat"], nd["lon"]) for nd in nodes}

    def cell(self, lat: float, lon: float) -> Tuple[int, int]:
        return (min(self.n - 1, int((lat - self.min_lat) / self.dlat)),
                min(self.n - 1, int((lon - self.min_lon) / self.dlon)))

    def add(self, node_id: int) -> None:
        self.cells.setdefault(self.cell(*self.pos[node_id]), []).append(node_id)

    def nearest(self, node_id: int, count: int, exclude: set) -> List[int]:
        """Up to `count` nearest stored nodes, searching outward ring by ring."""
        lat, lon = self.pos[node_id]
        ci, cj = self.cell(lat, lon)
        found: List[Tuple[float, int]] = []
        for ring in range(self.n + 1):
            for i in range(ci - ring, ci + ring + 1):
                for j in range(cj - ring, cj + ring + 1):
                    if max(abs(i - ci), abs(j - cj)) != ring:
                        continue
                    for other in self.cells.get((i, j), ()):
                        if other != node_id and other not in exclude:
                            olat, olon = self.pos[other]
                            found.append(((olat - lat) ** 2 + (olon - lon) ** 2, other))
            # Anything beyond the next ring is farther than what we have.
            if len(found) >= count and ring >= 1:
                break
        found.sort()
        return [nid for _, nid in found[:count]]


def generate_geometric_edges(
    nodes: List[dict],
    edge_count: int,
    road_types: Iterable[str],
    include_speed_profile: bool,
    rng: random.Random,
) -> List[dict]:
    """Road-like network: every road joins nearby places.

    A spanning tree is grown by adding the nodes in random order, each joined
    to its nearest already-placed node. Extra roads then join random nodes to
    one of their few nearest neighbours, which creates the loops and
    alternative routes of a real street map.
    """
    road_types = list(dict.fromkeys(road_types)) or list(DEFAULT_ROAD_TYPES)
    node_map = {node["id"]: node for node in nodes}
    grid = SpatialGrid(nodes, int(math.sqrt(len(nodes) / 2)) + 1)
    adjacency = {node["id"]: set() for node in nodes}
    edges: List[dict] = []
    next_edge_id = 1_000

    def connect(u: int, v: int) -> None:
        nonlocal next_edge_id
        edges.append(build_edge(node_map, next_edge_id, u, v, road_types, include_speed_profile, rng))
        adjacency[u].add(v)
        adjacency[v].add(u)
        next_edge_id += 1

    order = [node["id"] for node in nodes]
    rng.shuffle(order)
    grid.add(order[0])
    for nid in order[1:]:
        connect(grid.nearest(nid, 1, set())[0], nid)
        grid.add(nid)

    ids = [node["id"] for node in nodes]
    attempts = 0
    while len(edges) < edge_count and attempts < 20 * edge_count:
        attempts += 1
        u = rng.choice(ids)
        options = grid.nearest(u, 6, adjacency[u])
        if options:
            connect(u, rng.choice(options))
    return edges


def build_edge(
    node_map: dict,
    edge_id: int,
    u: int,
    v: int,
    road_types: List[str],
    include_speed_profile: bool,
    rng: random.Random,
) -> dict:
    node_u = node_map[u]
    node_v = node_map[v]
    length = max(50.0, haversine_meters(node_u["lat"], node_u["lon"], node_v["lat"], node_v["lon"]))
    road_type = rng.choice(road_types)
    base_speed = ROAD_TYPE_SPEED.get(road_type, 10.0) * rng.uniform(0.8, 1.2)  # m/s
    average_time = length / base_speed  # seconds
    edge = {
        "id": edge_id,
        "u": u,
        "v": v,
        "length": round(length, 2),
        "average_time": round(average_time, 2),
        "oneway": bool(rng.random() < 0.2),
        "road_type": road_type,
    }
    if include_speed_profile:
        # Rush-hour shape plus a little noise per slot, in m/s.
        edge["speed_profile"] = [
            round(max(2.0, base_speed * rush_hour_factor(s) * rng.uniform(0.9, 1.1)), 2)
            for s in range(SLOTS_PER_DAY)
        ]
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
    make_edges = generate_geometric_edges if args.layout == "geometric" else generate_edges
    edges = make_edges(nodes, edge_count, args.road_types, args.speed_profile, rng)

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
