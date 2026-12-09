import json
import math
import random
import heapq
from collections import deque


def load_graph(json_path):
    with open(json_path, "r") as f:
        data = json.load(f)
    return data["nodes"], data["adj"]


def path_cost(adj, path):
    if not path or len(path) < 2:
        return 0.0
    total = 0.0
    for i in range(len(path) - 1):
        total += adj[path[i]][path[i + 1]]
    return round(total, 2)


def heuristic(coords, u, v):
    x1, y1 = coords[u]
    x2, y2 = coords[v]
    return math.hypot(x1 - x2, y1 - y2)


def reconstruct_path(parent, goal):
    path = []
    curr = goal
    while curr is not None:
        path.append(curr)
        curr = parent[curr]
    return path[::-1]


def bfs_search(adj, start, goal):
    frontier = deque([start])
    parent = {start: None}
    explored_order = []

    while frontier:
        node = frontier.popleft()
        explored_order.append(node)
        if node == goal:
            path = reconstruct_path(parent, goal)
            return {
                "path": path,
                "cost": path_cost(adj, path),
                "nodes_expanded": len(explored_order),
                "explored_order": explored_order
            }
        for nxt in sorted(adj[node].keys()):
            if nxt not in parent:
                parent[nxt] = node
                frontier.append(nxt)

    return {
        "path": None,
        "cost": float("inf"),
        "nodes_expanded": len(explored_order),
        "explored_order": explored_order
    }


def ucs_search(adj, start, goal):
    frontier = [(0.0, start, [start])]
    best = {start: 0.0}
    explored_order = []

    while frontier:
        g, node, path = heapq.heappop(frontier)
        if g > best[node]:
            continue
        explored_order.append(node)
        if node == goal:
            return {
                "path": path,
                "cost": round(g, 2),
                "nodes_expanded": len(explored_order),
                "explored_order": explored_order
            }
        for nxt, w in sorted(adj[node].items()):
            new_g = g + w
            if nxt not in best or new_g < best[nxt]:
                best[nxt] = new_g
                heapq.heappush(frontier, (new_g, nxt, path + [nxt]))

    return {
        "path": None,
        "cost": float("inf"),
        "nodes_expanded": len(explored_order),
        "explored_order": explored_order
    }


def astar_search(adj, coords, start, goal, weight=1.0):
    h0 = heuristic(coords, start, goal)
    frontier = [(weight * h0, 0.0, start, [start])]
    best_g = {start: 0.0}
    explored_order = []

    while frontier:
        f, g, node, path = heapq.heappop(frontier)
        if g > best_g[node]:
            continue
        explored_order.append(node)
        if node == goal:
            return {
                "path": path,
                "cost": round(g, 2),
                "nodes_expanded": len(explored_order),
                "explored_order": explored_order
            }
        for nxt, w in sorted(adj[node].items()):
            new_g = g + w
            if nxt not in best_g or new_g < best_g[nxt]:
                best_g[nxt] = new_g
                new_f = new_g + weight * heuristic(coords, nxt, goal)
                heapq.heappush(frontier, (new_f, new_g, nxt, path + [nxt]))

    return {
        "path": None,
        "cost": float("inf"),
        "nodes_expanded": len(explored_order),
        "explored_order": explored_order
    }


def compute_distance_matrix(adj, coords, stops, weight=1.0):
    dist_matrix = {}
    path_map = {}
    for u in stops:
        dist_matrix[u] = {}
        for v in stops:
            if u == v:
                dist_matrix[u][v] = 0.0
                path_map[(u, v)] = [u]
            elif (v, u) in path_map:
                dist_matrix[u][v] = dist_matrix[v][u]
                path_map[(u, v)] = path_map[(v, u)][::-1]
            else:
                res = astar_search(adj, coords, u, v, weight=weight)
                dist_matrix[u][v] = res["cost"]
                path_map[(u, v)] = res["path"]
    return dist_matrix, path_map


def tour_cost(tour, dist_matrix):
    if len(tour) < 2:
        return 0.0
    total = 0.0
    n = len(tour)
    for i in range(n):
        u = tour[i]
        v = tour[(i + 1) % n]
        total += dist_matrix[u][v]
    return round(total, 2)


def two_opt_tour(stops, dist_matrix):
    tour = list(stops)
    initial_cost = tour_cost(tour, dist_matrix)
    best_cost = initial_cost
    iterations = 0
    n = len(tour)

    if n <= 3:
        return {
            "tour": tour,
            "initial_cost": initial_cost,
            "cost": best_cost,
            "iterations": 0
        }

    improved = True
    while improved:
        improved = False
        best_candidate = None
        best_candidate_cost = best_cost

        for i in range(1, n - 1):
            for j in range(i + 1, n):
                candidate = tour[:i] + tour[i:j + 1][::-1] + tour[j + 1:]
                c = tour_cost(candidate, dist_matrix)
                if c < best_candidate_cost - 1e-9:
                    best_candidate_cost = c
                    best_candidate = candidate

        if best_candidate is not None:
            tour = best_candidate
            best_cost = best_candidate_cost
            iterations += 1
            improved = True

    return {
        "tour": tour,
        "initial_cost": initial_cost,
        "cost": best_cost,
        "iterations": iterations
    }


def simulated_annealing_tour(stops, dist_matrix, T0=500.0, alpha=0.995, steps=5000, seed=42):
    rng = random.Random(seed)
    curr = list(stops)
    initial_cost = tour_cost(curr, dist_matrix)
    curr_cost = initial_cost
    best = list(curr)
    best_cost = curr_cost
    n = len(curr)

    if n <= 3:
        return {
            "tour": best,
            "initial_cost": initial_cost,
            "cost": best_cost,
            "steps": 0
        }

    T = T0
    for _ in range(steps):
        i = rng.randrange(1, n - 1)
        j = rng.randrange(i + 1, n)
        nxt = curr[:i] + curr[i:j + 1][::-1] + curr[j + 1:]
        nxt_cost = tour_cost(nxt, dist_matrix)
        delta = nxt_cost - curr_cost

        if delta < 0 or rng.random() < math.exp(-delta / T):
            curr = nxt
            curr_cost = nxt_cost
            if curr_cost < best_cost:
                best = list(curr)
                best_cost = curr_cost

        T = max(T * alpha, 1e-9)

    return {
        "tour": best,
        "initial_cost": initial_cost,
        "cost": best_cost,
        "steps": steps
    }


def expand_tour_path(tour, path_map):
    if len(tour) < 2:
        return list(tour)
    full_path = []
    n = len(tour)
    for i in range(n):
        seg = path_map[(tour[i], tour[(i + 1) % n])]
        if not full_path:
            full_path.extend(seg)
        else:
            full_path.extend(seg[1:])
    return full_path


if __name__ == "__main__":
    coords, adj = load_graph("data/small_52.json")
    start_node = "0"
    goal_node = "40"

    r_bfs = bfs_search(adj, start_node, goal_node)
    r_ucs = ucs_search(adj, start_node, goal_node)
    r_ast = astar_search(adj, coords, start_node, goal_node, weight=1.0)
    r_was = astar_search(adj, coords, start_node, goal_node, weight=1.5)

    print(f"BFS          | cost={r_bfs['cost']:8.2f} | expanded={r_bfs['nodes_expanded']:3d} | hops={len(r_bfs['path']) - 1}")
    print(f"UCS          | cost={r_ucs['cost']:8.2f} | expanded={r_ucs['nodes_expanded']:3d} | hops={len(r_ucs['path']) - 1}")
    print(f"A* (w=1.0)   | cost={r_ast['cost']:8.2f} | expanded={r_ast['nodes_expanded']:3d} | hops={len(r_ast['path']) - 1}")
    print(f"WA* (w=1.5)  | cost={r_was['cost']:8.2f} | expanded={r_was['nodes_expanded']:3d} | hops={len(r_was['path']) - 1}")

    stops = ["0", "10", "25", "5", "40", "18", "32", "48"]
    dist_matrix, path_map = compute_distance_matrix(adj, coords, stops)
    r_2opt = two_opt_tour(stops, dist_matrix)
    r_sa = simulated_annealing_tour(stops, dist_matrix)

    print(f"\nMulti-Stop Initial Cost : {r_2opt['initial_cost']:.2f}")
    print(f"2-Opt Optimized Cost    : {r_2opt['cost']:.2f} (iterations={r_2opt['iterations']}, tour={r_2opt['tour']})")
    print(f"Simulated Annealing Cost: {r_sa['cost']:.2f} (tour={r_sa['tour']})")