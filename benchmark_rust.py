import time
import python_baseline as pb
import route_engine


def build_rust_graph(coords, adj):
    node_ids = sorted(coords.keys(), key=int)
    id_to_idx = {}
    idx_to_id = {}
    coord_list = []

    for idx, node_id in enumerate(node_ids):
        id_to_idx[node_id] = idx
        idx_to_id[idx] = node_id
        coord_list.append((float(coords[node_id][0]), float(coords[node_id][1])))

    edges = []
    for u, neighbors in adj.items():
        u_idx = id_to_idx[u]
        for v, w in neighbors.items():
            v_idx = id_to_idx[v]
            edges.append((u_idx, v_idx, float(w)))

    rg = route_engine.RustGraph(coord_list, edges)
    return rg, id_to_idx, idx_to_id


def benchmark_dataset(label, json_path, astar_runs=50, tour_runs=10):
    coords, adj = pb.load_graph(json_path)
    rg, id_to_idx, idx_to_id = build_rust_graph(coords, adj)
    node_ids = sorted(coords.keys(), key=int)

    start_id = node_ids[0]
    goal_id = node_ids[-1]
    start_idx = id_to_idx[start_id]
    goal_idx = id_to_idx[goal_id]

    py_ast = pb.astar_search(adj, coords, start_id, goal_id, weight=1.0)
    rs_path, rs_cost, rs_exp, _ = rg.astar(start_idx, goal_idx, 1.0)
    cost_match = abs(py_ast["cost"] - rs_cost) < 0.05

    t0 = time.perf_counter()
    for _ in range(astar_runs):
        pb.astar_search(adj, coords, start_id, goal_id, weight=1.0)
    py_astar_ms = ((time.perf_counter() - t0) / astar_runs) * 1000.0

    t0 = time.perf_counter()
    for _ in range(astar_runs):
        rg.astar(start_idx, goal_idx, 1.0)
    rs_astar_ms = ((time.perf_counter() - t0) / astar_runs) * 1000.0

    step = max(1, len(node_ids) // 8)
    stops_str = [node_ids[(i * step) % len(node_ids)] for i in range(8)]
    stops_idx = [id_to_idx[s] for s in stops_str]

    dm_check, _ = pb.compute_distance_matrix(adj, coords, stops_str, weight=1.0)
    py_tour = pb.two_opt_tour(stops_str, dm_check)
    _, _, rs_tour_cost, rs_iters, _ = rg.optimize_tour(stops_idx, 1.0)
    tour_match = abs(py_tour["cost"] - rs_tour_cost) < 0.05

    t0 = time.perf_counter()
    for _ in range(tour_runs):
        dm, _ = pb.compute_distance_matrix(adj, coords, stops_str, weight=1.0)
        pb.two_opt_tour(stops_str, dm)
    py_tour_ms = ((time.perf_counter() - t0) / tour_runs) * 1000.0

    t0 = time.perf_counter()
    for _ in range(tour_runs):
        rg.optimize_tour(stops_idx, 1.0)
    rs_tour_ms = ((time.perf_counter() - t0) / tour_runs) * 1000.0

    astar_speedup = py_astar_ms / rs_astar_ms if rs_astar_ms > 0 else 0.0
    tour_speedup = py_tour_ms / rs_tour_ms if rs_tour_ms > 0 else 0.0

    print(f"=== {label} ({len(node_ids)} nodes) ===")
    print(f"A* Parity   : match={cost_match} | Python={py_ast['cost']:.2f} (exp={py_ast['nodes_expanded']}) | Rust={rs_cost:.2f} (exp={rs_exp})")
    print(f"A* Latency  : Python={py_astar_ms:.4f} ms | Rust={rs_astar_ms:.4f} ms | Speedup={astar_speedup:.1f}x")
    print(f"Tour Parity : match={tour_match} | Python={py_tour['cost']:.2f} | Rust={rs_tour_cost:.2f} (iters={rs_iters})")
    print(f"Tour Latency: Python={py_tour_ms:.4f} ms | Rust={rs_tour_ms:.4f} ms | Speedup={tour_speedup:.1f}x\n")


if __name__ == "__main__":
    benchmark_dataset("Small (Berlin-52)", "data/small_52.json")
    benchmark_dataset("Medium (PCB-442)", "data/medium_442.json")
    benchmark_dataset("Large (PR-1002)", "data/large_1002.json")