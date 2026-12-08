"""
build_dataset.py
================
Builds the road-network dataset used by the whole project.

DATA SOURCE
-----------
OpenStreetMap (public, open data) - the drivable road network around the
centre of Lahore, downloaded with the `osmnx` library.

STEPS (this is the "Data Preprocessing" section of the notebook)
-----
1. Download the drivable road network of Lahore (nodes = intersections,
   edges = road segments with a length in metres).
2. Keep only the LARGEST STRONGLY CONNECTED COMPONENT, so that every
   intersection can reach every other one (removes isolated roads).
3. Convert to our simple format:
     - coordinates  -> (x, y) in km (flat map around the city centre)
     - roads        -> two-way edges, length in km
     - drop self-loops, keep the SHORTEST road when two roads join the
       same pair of intersections, drop non-positive lengths
4. Make sure every road is at least as long as the straight line between
   its ends (needed so the A* heuristic never over-estimates).
5. Cut three maps of different size (50, 500 and 5,000 intersections) by
   growing outwards from the city centre, and save them as JSON.

OUTPUT FILES (in the data/ folder)
-----------
city_graph_small.json   50 nodes
city_graph_medium.json  500 nodes
city_graph.json         5,000 nodes (default map loaded by the app)
dataset_info.json       counts and statistics for the notebook

Run it with:
    python build_dataset.py              real OpenStreetMap download (needs internet)
    python build_dataset.py --osm-file data/lahore.osm
                                         use an OSM XML file you downloaded yourself
    python build_dataset.py --synthetic  offline fallback: a made-up city-like
                                         road grid (clearly NOT real data)
"""

import json
import math
import os
from collections import deque

import random
import sys

CENTRE_LAT, CENTRE_LON = 31.5204, 74.3587     # Lahore city centre
DOWNLOAD_RADIUS_M = 5000                       # download 5 km around the centre
MAP_SIZES = {"city_graph_small.json": 50,
             "city_graph_medium.json": 500,
             "city_graph.json": 5000}
EARTH_RADIUS_KM = 6371.0
OUTPUT_FOLDER = "data"


def to_flat_km(lat, lon):
    """Convert latitude/longitude into x, y km on a flat map.

    Over a few km the Earth is flat enough for this simple formula.
    """
    x = EARTH_RADIUS_KM * math.radians(lon - CENTRE_LON) * math.cos(math.radians(CENTRE_LAT))
    y = EARTH_RADIUS_KM * math.radians(lat - CENTRE_LAT)
    return x, y


def download_graph(osm_file=None):
    """Steps 1-2: get Lahore (download, or read a saved .osm file) and keep
    the largest connected part."""
    import osmnx as ox          # imported here so --synthetic works without osmnx
    if osm_file:
        print("Reading road network from file", osm_file, "...")
        graph = ox.graph_from_xml(osm_file)
    else:
        print("Downloading road network from OpenStreetMap ...")
        graph = ox.graph_from_point((CENTRE_LAT, CENTRE_LON), dist=DOWNLOAD_RADIUS_M,
                                    network_type="drive")
    print("  downloaded:", len(graph.nodes), "nodes,", len(graph.edges), "edges")
    graph = ox.truncate.largest_component(graph, strongly=True)
    print("  after keeping largest connected component:", len(graph.nodes), "nodes")
    return graph


def make_synthetic_roads():
    """OFFLINE FALLBACK: build a city-like road grid (not real data).

    - 80 x 80 intersections, about 100 m apart, each moved a little at
      random so the map does not look perfectly straight
    - about 12% of the roads are removed (like missing streets) and a few
      diagonal shortcuts are added
    - each road is 1.0x to 1.3x the straight-line length (roads bend)
    The random seed is fixed, so everyone gets exactly the same map.
    Returns (nodes, roads) in the same format as convert_graph().
    """
    random.seed(7)
    side, spacing = 80, 0.1
    nodes = {}
    for row in range(side):
        for col in range(side):
            x = (col - side / 2) * spacing + random.uniform(-0.03, 0.03)
            y = (row - side / 2) * spacing + random.uniform(-0.03, 0.03)
            nodes[row * side + col] = (x, y)

    roads = {}
    for row in range(side):
        for col in range(side):
            here = row * side + col
            candidates = []
            if col + 1 < side:
                candidates.append(here + 1)                 # road to the right
            if row + 1 < side:
                candidates.append(here + side)              # road upwards
            if row + 1 < side and col + 1 < side and random.random() < 0.05:
                candidates.append(here + side + 1)          # rare diagonal
            for other in candidates:
                if random.random() < 0.12:                  # missing street
                    continue
                straight = math.dist(nodes[here], nodes[other])
                roads[(here, other)] = straight * random.uniform(1.0, 1.3)

    # keep only the biggest connected part, renumbered 0, 1, 2 ...
    neighbours = {n: [] for n in nodes}
    for a, b in roads:
        neighbours[a].append(b)
        neighbours[b].append(a)
    best_part, seen = [], set()
    for first in nodes:
        if first in seen:
            continue
        part, queue = [first], deque([first])
        seen.add(first)
        while queue:
            current = queue.popleft()
            for nxt in neighbours[current]:
                if nxt not in seen:
                    seen.add(nxt)
                    part.append(nxt)
                    queue.append(nxt)
        if len(part) > len(best_part):
            best_part = part
    renumber = {old: i for i, old in enumerate(best_part)}
    new_nodes = {renumber[n]: nodes[n] for n in best_part}
    new_roads = {(renumber[a], renumber[b]): km for (a, b), km in roads.items()
                 if a in renumber and b in renumber}
    return new_nodes, new_roads


def convert_graph(graph):
    """Steps 3-4: convert to simple dictionaries {id: (x, y)} and {(a, b): km}."""
    # give every intersection a simple id 0, 1, 2, ...
    new_id = {old: i for i, old in enumerate(graph.nodes)}
    nodes = {}
    for old, data in graph.nodes(data=True):
        nodes[new_id[old]] = to_flat_km(data["y"], data["x"])   # y = latitude, x = longitude

    roads = {}                                  # (smaller_id, bigger_id) -> length in km
    for a_old, b_old, data in graph.edges(data=True):
        a, b = new_id[a_old], new_id[b_old]
        if a == b:                              # self-loop: skip
            continue
        km = data["length"] / 1000              # osmnx gives metres
        if km <= 0:                             # invalid length: skip
            continue
        key = (min(a, b), max(a, b))            # same key for both directions
        if key not in roads or km < roads[key]: # keep the shortest road
            roads[key] = km

    # step 4: a road can never be shorter than the straight line
    for (a, b), km in roads.items():
        straight = math.dist(nodes[a], nodes[b])
        if km < straight:
            roads[(a, b)] = straight
    return nodes, roads


def grow_map(nodes, roads, size):
    """Step 5: take the `size` intersections closest (in hops) to the centre.

    Breadth-first growth always gives a connected map.
    """
    neighbours = {n: [] for n in nodes}
    for a, b in roads:
        neighbours[a].append(b)
        neighbours[b].append(a)

    # start from the intersection nearest the city centre (0, 0)
    start = min(nodes, key=lambda n: math.hypot(nodes[n][0], nodes[n][1]))
    chosen = [start]
    seen = {start}
    queue = deque([start])
    while queue and len(chosen) < size:
        current = queue.popleft()
        for nxt in neighbours[current]:
            if nxt not in seen and len(chosen) < size:
                seen.add(nxt)
                chosen.append(nxt)
                queue.append(nxt)

    # renumber 0..size-1 and keep only roads between chosen nodes
    renumber = {old: i for i, old in enumerate(chosen)}
    small_nodes = {renumber[n]: [round(nodes[n][0], 5), round(nodes[n][1], 5)] for n in chosen}
    small_edges = [[renumber[a], renumber[b], round(km, 5)]
                   for (a, b), km in roads.items() if a in renumber and b in renumber]
    return small_nodes, small_edges


def main():
    os.makedirs(OUTPUT_FOLDER, exist_ok=True)
    if "--synthetic" in sys.argv:
        nodes, roads = make_synthetic_roads()
        source = "SYNTHETIC city-like grid (offline fallback, not real data)"
    else:
        osm_file = sys.argv[sys.argv.index("--osm-file") + 1] if "--osm-file" in sys.argv else None
        nodes, roads = convert_graph(download_graph(osm_file))
        if osm_file:
            source = ("OpenStreetMap (Geofabrik Pakistan extract) cut to a box "
                      "around central Lahore: lat 31.48-31.56, lon 74.32-74.40, drivable roads")
        else:
            source = "OpenStreetMap via osmnx (Lahore, drive network)"
    print("Cleaned graph:", len(nodes), "nodes,", len(roads), "two-way roads")

    info = {"source": source,
            "centre": [CENTRE_LAT, CENTRE_LON],
            "cleaned_total": {"nodes": len(nodes), "edges": len(roads)}, "maps": {}}

    for file_name, size in MAP_SIZES.items():
        size = min(size, len(nodes))
        map_nodes, map_edges = grow_map(nodes, roads, size)
        lengths = [e[2] for e in map_edges]
        with open(os.path.join(OUTPUT_FOLDER, file_name), "w") as file:
            json.dump({"nodes": map_nodes, "edges": map_edges}, file)
        info["maps"][file_name] = {
            "nodes": len(map_nodes), "edges": len(map_edges),
            "avg_road_km": round(sum(lengths) / len(lengths), 4),
            "min_road_km": min(lengths), "max_road_km": max(lengths)}
        print("Saved", file_name, "->", len(map_nodes), "nodes,", len(map_edges), "edges")

    with open(os.path.join(OUTPUT_FOLDER, "dataset_info.json"), "w") as file:
        json.dump(info, file, indent=2)


if __name__ == "__main__":
    main()
