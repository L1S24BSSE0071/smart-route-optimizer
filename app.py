import json
import os
import time
from flask import Flask, jsonify, request, send_from_directory
from flask_cors import CORS

import python_baseline as pb
import route_engine

app = Flask(__name__, static_folder="frontend", static_url_path="")
CORS(app)

DATASET_FILES = {
    "small_52": "data/small_52.json",
    "medium_442": "data/medium_442.json",
    "large_1002": "data/large_1002.json",
}

GRAPH_CACHE = {}


def load_all_graphs():
    for key, filepath in DATASET_FILES.items():
        if not os.path.exists(filepath):
            print(f"[WARNING] Missing dataset file: {filepath}")
            continue

        with open(filepath, "r") as f:
            data = json.load(f)

        coords = data["nodes"]
        adj = data["adj"]
        node_ids = sorted(coords.keys(), key=int)

        id_to_idx = {}
        idx_to_id = {}
        coord_list = []

        for idx, node_id in enumerate(node_ids):
            id_to_idx[node_id] = idx
            idx_to_id[idx] = node_id
            coord_list.append((float(coords[node_id][0]), float(coords[node_id][1])))

        rust_edges = []
        unique_edges = []
        seen = set()

        for u, neighbors in adj.items():
            u_idx = id_to_idx[u]
            for v, w in neighbors.items():
                v_idx = id_to_idx[v]
                rust_edges.append((u_idx, v_idx, float(w)))

                edge_pair = (u, v) if int(u) < int(v) else (v, u)
                if edge_pair not in seen:
                    seen.add(edge_pair)
                    unique_edges.append([u, v])

        rg = route_engine.RustGraph(coord_list, rust_edges)
        GRAPH_CACHE[key] = {
            "nodes": coords,
            "adj": adj,
            "edges": unique_edges,
            "node_ids": node_ids,
            "rust_graph": rg,
            "id_to_idx": id_to_idx,
            "idx_to_id": idx_to_id,
            "meta": data.get("meta", {}),
        }
        print(f"Loaded {key}: {len(node_ids)} nodes, {len(unique_edges)} undirected edges")


@app.route("/")
def serve_index():
    return send_from_directory("frontend", "index.html")


@app.route("/api/graph/<dataset_name>", methods=["GET"])
def get_graph(dataset_name):
    if dataset_name not in GRAPH_CACHE:
        return jsonify({"error": f"Unknown dataset: {dataset_name}"}), 404

    g = GRAPH_CACHE[dataset_name]
    return jsonify({
        "dataset": dataset_name,
        "nodes": g["nodes"],
        "edges": g["edges"],
        "meta": g["meta"],
    })


def run_python_single(g, algorithm, start, goal, weight):
    t0 = time.perf_counter()
    if algorithm == "bfs":
        res = pb.bfs_search(g["adj"], start, goal)
    elif algorithm == "ucs":
        res = pb.ucs_search(g["adj"], start, goal)
    elif algorithm == "weighted_astar":
        res = pb.astar_search(g["adj"], g["nodes"], start, goal, weight=weight)
    else:
        res = pb.astar_search(g["adj"], g["nodes"], start, goal, weight=1.0)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    return res, elapsed_ms


def run_rust_single(g, algorithm, start, goal, weight):
    s_idx = g["id_to_idx"][start]
    g_idx = g["id_to_idx"][goal]

    if algorithm == "ucs":
        w = 0.0
    elif algorithm == "weighted_astar":
        w = weight
    else:
        w = 1.0

    t0 = time.perf_counter()
    path_idx, cost, expanded, explored_idx = g["rust_graph"].astar(s_idx, g_idx, w)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    idx_to_id = g["idx_to_id"]
    path = [idx_to_id[i] for i in path_idx]
    explored = [idx_to_id[i] for i in explored_idx]

    res = {
        "path": path if len(path) > 0 else None,
        "cost": round(cost, 2),
        "nodes_expanded": expanded,
        "explored_order": explored,
    }
    return res, elapsed_ms


def run_python_tour(g, stops, weight):
    t0 = time.perf_counter()
    dm, path_map = pb.compute_distance_matrix(g["adj"], g["nodes"], stops, weight=weight)
    opt = pb.two_opt_tour(stops, dm)
    full_path = pb.expand_tour_path(opt["tour"], path_map)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    res = {
        "tour_order": opt["tour"],
        "path": full_path,
        "initial_cost": opt["initial_cost"],
        "cost": opt["cost"],
        "iterations": opt["iterations"],
    }
    return res, elapsed_ms


def run_rust_tour(g, stops, weight):
    stops_idx = [g["id_to_idx"][s] for s in stops]
    t0 = time.perf_counter()
    opt_idx, init_cost, best_cost, iters, full_idx = g["rust_graph"].optimize_tour(stops_idx, weight)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    idx_to_id = g["idx_to_id"]
    res = {
        "tour_order": [idx_to_id[i] for i in opt_idx],
        "path": [idx_to_id[i] for i in full_idx],
        "initial_cost": round(init_cost, 2),
        "cost": round(best_cost, 2),
        "iterations": iters,
    }
    return res, elapsed_ms


@app.route("/api/route", methods=["POST"])
def compute_route():
    payload = request.get_json(silent=True) or {}
    dataset_name = payload.get("dataset", "small_52")
    mode = payload.get("mode", "single")
    algorithm = payload.get("algorithm", "astar")
    engine = payload.get("engine", "rust")
    weight = float(payload.get("weight", 1.5))
    stops = [str(s) for s in payload.get("stops", [])]

    if dataset_name not in GRAPH_CACHE:
        return jsonify({"error": f"Dataset '{dataset_name}' not loaded."}), 404

    g = GRAPH_CACHE[dataset_name]

    if len(stops) < 2:
        return jsonify({"error": "Please select at least 2 nodes on the map."}), 400

    for s in stops:
        if s not in g["nodes"]:
            return jsonify({"error": f"Invalid node ID: {s}"}), 400

    py_time_ms = None
    rs_time_ms = None

    if mode == "single":
        start_node = stops[0]
        goal_node = stops[1]

        if algorithm == "bfs":
            result, py_time_ms = run_python_single(g, "bfs", start_node, goal_node, 1.0)
            note = "BFS runs on the Python baseline (Rust engine accelerates weighted A*, UCS, and 2-Opt)."
        elif engine == "python":
            result, py_time_ms = run_python_single(g, algorithm, start_node, goal_node, weight)
            note = f"Ran {algorithm.upper()} on pure Python from node {start_node} to {goal_node}."
        elif engine == "rust":
            result, rs_time_ms = run_rust_single(g, algorithm, start_node, goal_node, weight)
            note = f"Ran {algorithm.upper()} on compiled Rust (PyO3) from node {start_node} to {goal_node}."
        else:
            py_res, py_time_ms = run_python_single(g, algorithm, start_node, goal_node, weight)
            rs_res, rs_time_ms = run_rust_single(g, algorithm, start_node, goal_node, weight)
            result = rs_res
            speedup = round(py_time_ms / rs_time_ms, 1) if rs_time_ms > 0 else 0.0
            parity = "Exact match" if abs(py_res["cost"] - rs_res["cost"]) < 0.05 else "Cost differs"
            note = f"Python vs. Rust ({algorithm.upper()}): Rust was {speedup}x faster ({parity})."

        return jsonify({
            "mode": "single",
            "algorithm": algorithm,
            "path": result["path"],
            "cost": result["cost"],
            "nodes_expanded": result["nodes_expanded"],
            "explored_order": result["explored_order"],
            "py_time_ms": round(py_time_ms, 4) if py_time_ms is not None else None,
            "rs_time_ms": round(rs_time_ms, 4) if rs_time_ms is not None else None,
            "summary": note,
        })

    # Multi-stop delivery tour mode (A* distance matrix + 2-Opt Hill Climbing)
    if algorithm == "weighted_astar":
        tour_weight = weight
    elif algorithm == "ucs":
        tour_weight = 0.0
    else:
        tour_weight = 1.0

    if engine == "python":
        result, py_time_ms = run_python_tour(g, stops, tour_weight)
        saved_pct = 0.0
        if result["initial_cost"] > 0:
            saved_pct = round(100.0 * (1.0 - result["cost"] / result["initial_cost"]), 1)
        note = (
            f"Python 2-Opt ({len(stops)} stops): {result['initial_cost']:.2f} -> "
            f"{result['cost']:.2f} ({saved_pct}% saved in {result['iterations']} iterations)."
        )
    elif engine == "rust":
        result, rs_time_ms = run_rust_tour(g, stops, tour_weight)
        saved_pct = 0.0
        if result["initial_cost"] > 0:
            saved_pct = round(100.0 * (1.0 - result["cost"] / result["initial_cost"]), 1)
        note = (
            f"Rust 2-Opt ({len(stops)} stops): {result['initial_cost']:.2f} -> "
            f"{result['cost']:.2f} ({saved_pct}% saved in {result['iterations']} iterations)."
        )
    else:
        py_res, py_time_ms = run_python_tour(g, stops, tour_weight)
        rs_res, rs_time_ms = run_rust_tour(g, stops, tour_weight)
        result = rs_res
        speedup = round(py_time_ms / rs_time_ms, 1) if rs_time_ms > 0 else 0.0
        saved_pct = 0.0
        if result["initial_cost"] > 0:
            saved_pct = round(100.0 * (1.0 - result["cost"] / result["initial_cost"]), 1)
        note = (
            f"2-Opt ({len(stops)} stops): {result['initial_cost']:.2f} -> {result['cost']:.2f} "
            f"({saved_pct}% saved). Rust was {speedup}x faster than Python."
        )

    return jsonify({
        "mode": "tour",
        "algorithm": algorithm,
        "tour_order": result["tour_order"],
        "path": result["path"],
        "initial_cost": result["initial_cost"],
        "cost": result["cost"],
        "iterations": result["iterations"],
        "nodes_expanded": None,
        "explored_order": [],
        "py_time_ms": round(py_time_ms, 4) if py_time_ms is not None else None,
        "rs_time_ms": round(rs_time_ms, 4) if rs_time_ms is not None else None,
        "summary": note,
    })


if __name__ == "__main__":
    load_all_graphs()
    app.run(host="127.0.0.1", port=5000, debug=True)