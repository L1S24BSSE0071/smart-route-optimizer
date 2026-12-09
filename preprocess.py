import json
import math
from collections import deque


def load_tsp(filepath):
    coords = {}
    reading = False
    with open(filepath, "r") as f:
        for line in f:
            text = line.strip()
            if text == "NODE_COORD_SECTION":
                reading = True
                continue
            if text == "EOF" or text == "":
                continue
            if reading:
                parts = text.split()
                if len(parts) >= 3:
                    node_id = str(int(parts[0]) - 1)
                    x = float(parts[1])
                    y = float(parts[2])
                    coords[node_id] = [x, y]
    return coords


def build_knn_graph(coords, k=6):
    node_ids = list(coords.keys())
    adj = {}
    for u in node_ids:
        adj[u] = {}

    for u in node_ids:
        ux, uy = coords[u]
        dists = []
        for v in node_ids:
            if u == v:
                continue
            vx, vy = coords[v]
            d = round(math.hypot(ux - vx, uy - vy), 2)
            dists.append((d, v))
        dists.sort()

        limit = k if k < len(dists) else len(dists)
        for i in range(limit):
            d, v = dists[i]
            adj[u][v] = d
            adj[v][u] = d

    return adj


def largest_connected_component(adj):
    visited = set()
    best_comp = []

    for start in adj:
        if start in visited:
            continue
        comp = []
        q = deque([start])
        visited.add(start)
        while q:
            curr = q.popleft()
            comp.append(curr)
            for nxt in adj[curr]:
                if nxt not in visited:
                    visited.add(nxt)
                    q.append(nxt)
        if len(comp) > len(best_comp):
            best_comp = comp

    return set(best_comp)


def process_dataset(tsp_path, out_path, k=6):
    coords = load_tsp(tsp_path)
    adj = build_knn_graph(coords, k=k)
    keep = largest_connected_component(adj)

    clean_coords = {}
    clean_adj = {}
    edge_count = 0

    for u in sorted(keep, key=int):
        clean_coords[u] = coords[u]
        clean_adj[u] = {}
        for v, w in adj[u].items():
            if v in keep:
                clean_adj[u][v] = w
                edge_count += 1

    output = {
        "nodes": clean_coords,
        "adj": clean_adj,
        "meta": {
            "source": tsp_path,
            "node_count": len(clean_coords),
            "edge_count": edge_count // 2,
            "k": k
        }
    }

    with open(out_path, "w") as f:
        json.dump(output, f)

    print(f"Saved {out_path} -> {len(clean_coords)} nodes, {edge_count // 2} edges")


if __name__ == "__main__":
    process_dataset("data/berlin52.tsp", "data/small_52.json", k=6)
    process_dataset("data/pcb442.tsp", "data/medium_442.json", k=6)
    process_dataset("data/pr1002.tsp", "data/large_1002.json", k=6)