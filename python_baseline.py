"""
python_baseline.py
==================
Pure-Python (no Rust) versions of every algorithm in the project.
These are the "baseline" we later compare against the Rust engine.

WHAT IS IN THIS FILE
--------------------
Part 1  Graph helpers        : load a graph, make an adjacency list
Part 2  Single-pair search   : BFS, UCS, A*, Weighted A*  (start -> goal)
Part 3  Multi-stop tour      : distance table, 2-Opt, Simulated Annealing
Part 4  Self-test            : tiny 5-node graph we can check by hand
                               (run:  python python_baseline.py)

HOW THE GRAPH IS STORED
-----------------------
nodes : dict   {node_id: (x, y)}      x, y are coordinates (in km)
edges : list   [(node_a, node_b, distance), ...]   roads are two-way

adjacency list (built from the above):
    {node_id: [(neighbour_id, distance), ...]}

EVERY SEARCH FUNCTION RETURNS A DICTIONARY WITH:
    "path"     : list of node ids from start to goal (None if unreachable)
    "cost"     : total road distance of that path   (None if unreachable)
    "expanded" : how many nodes the search had to "open" (smaller = faster)
    "explored" : the order in which nodes were opened (used for animation)
"""

import heapq          # heap = a list that always gives us the SMALLEST item first
import json           # to read the city graph file
import math           # for sqrt, exp, sin, cos ...
import random         # for Simulated Annealing
import time           # to measure how long things take
from collections import deque   # deque = a fast queue (first in, first out)


# =====================================================================
# PART 1 - GRAPH HELPERS
# =====================================================================

def build_adjacency(nodes, edges):
    """Turn the list of edges into an adjacency list.

    Example: edges [("A","B",4)] becomes
             {"A": [("B", 4)], "B": [("A", 4)]}
    Roads are two-way, so we add each edge in both directions.
    """
    adjacency = {node_id: [] for node_id in nodes}   # every node starts with no neighbours
    for node_a, node_b, distance in edges:
        adjacency[node_a].append((node_b, distance))
        adjacency[node_b].append((node_a, distance))
    return adjacency


def load_graph(file_path):
    """Read a graph from a JSON file (e.g. data/city_graph.json).

    Expected file format:
        {"nodes": {"0": [x, y], ...}, "edges": [[0, 1, 2.5], ...]}
    Returns (nodes, adjacency).
    """
    with open(file_path) as file:
        data = json.load(file)

    # JSON keys are always text, so we turn them back into whole numbers
    nodes = {int(node_id): tuple(xy) for node_id, xy in data["nodes"].items()}
    edges = [(int(a), int(b), float(w)) for a, b, w in data["edges"]]
    return nodes, build_adjacency(nodes, edges)


def straight_line_distance(nodes, node_a, node_b):
    """Euclidean (straight-line) distance between two nodes.

    This is our A* HEURISTIC h(n). It never over-estimates because a road
    can never be shorter than a straight line, so A* stays optimal
    (the technical word is "admissible").
    """
    x1, y1 = nodes[node_a]
    x2, y2 = nodes[node_b]
    return math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)


def haversine_km(lat1, lon1, lat2, lon2):
    """Distance in km between two latitude/longitude points on the Earth.

    Use this when building the real-city graph from OpenStreetMap:
    convert every edge length with it, and store node coordinates in km.
    """
    earth_radius_km = 6371.0
    d_lat = math.radians(lat2 - lat1)
    d_lon = math.radians(lon2 - lon1)
    a = (math.sin(d_lat / 2) ** 2
         + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2))
         * math.sin(d_lon / 2) ** 2)
    return 2 * earth_radius_km * math.asin(math.sqrt(a))


def rebuild_path(came_from, start, goal):
    """Walk backwards from goal to start using the 'came_from' notes.

    During a search, every time we reach a node we write down which node
    we came from. To get the final path we follow those notes backwards
    and then reverse the list so it reads start -> goal.
    """
    path = [goal]
    while path[-1] != start:
        path.append(came_from[path[-1]])
    path.reverse()
    return path


def path_cost(adjacency, path):
    """Add up the road distance along a path (list of node ids)."""
    total = 0
    for i in range(len(path) - 1):
        # find the edge that joins path[i] to path[i+1]
        for neighbour, distance in adjacency[path[i]]:
            if neighbour == path[i + 1]:
                total += distance
                break
    return total


# =====================================================================
# PART 2 - SINGLE-PAIR SEARCH (start -> goal)
# =====================================================================

def bfs(adjacency, start, goal):
    """Breadth-First Search.

    Explores level by level (all neighbours, then their neighbours ...)
    using a QUEUE. It finds the path with the FEWEST ROADS, but it
    ignores distances, so the path is not always the shortest one.
    """
    queue = deque([start])          # nodes waiting to be opened
    came_from = {start: None}       # also acts as the "already seen" list
    explored = []                   # order in which nodes were opened

    while queue:
        current = queue.popleft()   # take the OLDEST node in the queue
        explored.append(current)

        if current == goal:         # found it - build the answer
            path = rebuild_path(came_from, start, goal)
            return {"path": path, "cost": path_cost(adjacency, path),
                    "expanded": len(explored), "explored": explored}

        for neighbour, _distance in adjacency[current]:
            if neighbour not in came_from:      # skip nodes we have seen
                came_from[neighbour] = current
                queue.append(neighbour)

    # queue became empty and goal was never reached
    return {"path": None, "cost": None,
            "expanded": len(explored), "explored": explored}


def best_first_search(adjacency, start, goal, heuristic=None, weight=1.0):
    """Shared engine for UCS, A* and Weighted A*.

    All three use a PRIORITY QUEUE (heap) that always gives the node with
    the smallest score f first:
        f = g + weight * h
    where g = real distance travelled so far
          h = heuristic guess of the distance still left
    - heuristic=None            -> h is 0, so f = g          => UCS
    - heuristic given, weight=1 -> f = g + h                 => A*
    - heuristic given, weight>1 -> f = g + weight * h        => Weighted A*
    """
    # heap items look like (f_score, node). Python compares the first
    # value, so the smallest f_score is always popped first.
    heap = [(0, start)]
    g_cost = {start: 0}             # best known distance from start to each node
    came_from = {start: None}
    closed = set()                  # nodes already opened (finished)
    explored = []

    while heap:
        _f, current = heapq.heappop(heap)   # node with the smallest f

        if current in closed:       # old, worse copy of a node - ignore it
            continue
        closed.add(current)
        explored.append(current)

        if current == goal:
            path = rebuild_path(came_from, start, goal)
            return {"path": path, "cost": g_cost[goal],
                    "expanded": len(explored), "explored": explored}

        for neighbour, distance in adjacency[current]:
            new_g = g_cost[current] + distance      # distance if we go via 'current'

            # only keep this route if it is better than what we knew before
            if neighbour not in g_cost or new_g < g_cost[neighbour]:
                g_cost[neighbour] = new_g
                came_from[neighbour] = current

                h = heuristic(neighbour, goal) if heuristic else 0
                heapq.heappush(heap, (new_g + weight * h, neighbour))

    return {"path": None, "cost": None,
            "expanded": len(explored), "explored": explored}


def ucs(adjacency, start, goal):
    """Uniform Cost Search = always open the node with the smallest g.
    Finds the truly shortest path, but explores in every direction."""
    return best_first_search(adjacency, start, goal)


def astar(adjacency, nodes, start, goal, weight=1.0):
    """A* Search (weight = 1) or Weighted A* Search (weight > 1).

    The straight-line heuristic pulls the search towards the goal, so it
    opens far fewer nodes than UCS. A bigger weight is even faster but may
    return a slightly longer path (speed vs accuracy trade-off).
    """
    def heuristic(node, target):
        return straight_line_distance(nodes, node, target)

    return best_first_search(adjacency, start, goal, heuristic, weight)


# =====================================================================
# PART 3 - MULTI-STOP TOUR (visit many stops and return to the depot)
# =====================================================================
# Plan:
#   1. Use A* to get the road distance between EVERY pair of stops.
#   2. A "tour" is just the order we visit the stops, e.g. [0, 3, 1, 2].
#   3. Improve the order with 2-Opt or Simulated Annealing.

def build_distance_table(adjacency, nodes, stops, weight=1.0):
    """Road distance between every pair of stops (found with A*).

    Returns a dictionary: table[(a, b)] = distance.
    Roads are two-way so table[(a, b)] == table[(b, a)].
    """
    table = {}
    for i in range(len(stops)):
        for j in range(i + 1, len(stops)):
            a, b = stops[i], stops[j]
            result = astar(adjacency, nodes, a, b, weight)
            table[(a, b)] = result["cost"]
            table[(b, a)] = result["cost"]
    return table


def tour_length(tour, table):
    """Total distance of a tour, including the trip back to the start.

    tour = [depot, stop1, stop2, ...]; after the last stop we drive home.
    """
    total = 0
    for i in range(len(tour)):
        current_stop = tour[i]
        next_stop = tour[(i + 1) % len(tour)]   # '%' wraps the last stop back to index 0
        total += table[(current_stop, next_stop)]
    return total


def two_opt(tour, table):
    """2-Opt Hill Climbing.

    Idea: pick two positions i and j and REVERSE the part of the tour
    between them. If the new tour is shorter, keep it. Repeat until no
    reversal helps any more. This removes "crossing" roads.

    The depot (position 0) never moves.
    Weakness: it only ever accepts improvements, so it can get stuck in a
    local minimum (a tour that is not the best, but no single swap helps).
    """
    best_tour = tour[:]                     # work on a copy, keep the original safe
    best_length = tour_length(best_tour, table)
    improved = True

    while improved:                         # keep going while we still find improvements
        improved = False
        for i in range(1, len(best_tour) - 1):
            for j in range(i + 1, len(best_tour)):
                # new tour = same start, reversed middle part, same end
                new_tour = best_tour[:i] + best_tour[i:j + 1][::-1] + best_tour[j + 1:]
                new_length = tour_length(new_tour, table)

                if new_length < best_length:    # shorter? keep it!
                    best_tour = new_tour
                    best_length = new_length
                    improved = True

    return best_tour, best_length


def simulated_annealing(tour, table, start_temp=100.0, cooling=0.995,
                        steps=5000, seed=42):
    """Simulated Annealing.

    Like 2-Opt, but it sometimes ACCEPTS A WORSE tour so it can escape
    local minimums. The chance of accepting a worse tour is:
        probability = e ** (-increase / temperature)
    - Temperature starts high  -> accepts bad moves often (explores)
    - Temperature slowly drops -> accepts them rarely (settles down)
    """
    random.seed(seed)                       # same seed = same result every run
    current = tour[:]
    current_length = tour_length(current, table)
    best, best_length = current[:], current_length
    temperature = start_temp

    for _ in range(steps):
        if len(current) < 3:                # nothing to shuffle
            break
        # choose two random positions (never position 0, the depot)
        i, j = sorted(random.sample(range(1, len(current)), 2))
        candidate = current[:i] + current[i:j + 1][::-1] + current[j + 1:]
        candidate_length = tour_length(candidate, table)
        change = candidate_length - current_length      # negative = better

        # always accept better; accept worse with probability e^(-change/T)
        if change < 0 or random.random() < math.exp(-change / temperature):
            current, current_length = candidate, candidate_length
            if current_length < best_length:            # remember the best ever seen
                best, best_length = current[:], current_length

        temperature = temperature * cooling             # cool down a little

    return best, best_length


def optimize_tour(adjacency, nodes, depot, stops, method="2opt", weight=1.0):
    """One-call helper used by the API: plan a full delivery tour.

    method = "none" (visit in the given order), "2opt" or "sa".
    Returns the tour order, its length before/after, and the time taken.
    """
    started = time.perf_counter()
    all_stops = [depot] + [s for s in stops if s != depot]   # depot is always first
    table = build_distance_table(adjacency, nodes, all_stops, weight)

    before = tour_length(all_stops, table)
    if method == "2opt":
        tour, after = two_opt(all_stops, table)
    elif method == "sa":
        tour, after = simulated_annealing(all_stops, table)
    else:
        tour, after = all_stops, before

    return {"tour": tour, "length_before": before, "length_after": after,
            "time_ms": (time.perf_counter() - started) * 1000}


def time_function(function, *args, **kwargs):
    """Run any function and also report how long it took in milliseconds."""
    started = time.perf_counter()
    result = function(*args, **kwargs)
    return result, (time.perf_counter() - started) * 1000


# =====================================================================
# PART 4 - SELF-TEST ON A 5-NODE GRAPH (hand-checkable)
# =====================================================================
# Nodes (x, y):  A(0,0)  B(2,2)  C(4,0)  D(5,2)  E(7,2)
# Roads (two-way, with distance):
#   A-B 3    A-C 4    B-D 3    C-D 6    D-E 3    C-E 9
#
# Hand trace for A -> E:
#   A-B-D-E = 3+3+3 = 9    <- shortest
#   A-C-D-E = 4+6+3 = 13
#   A-C-E   = 4+9   = 13   <- fewest roads (2), so BFS picks this one!
# Therefore BFS must give cost 13, while UCS and A* must give cost 9.
# (Every road is at least as long as the straight line between its two
#  nodes, so the A* heuristic is admissible on this graph.)

def run_self_test():
    """Check the algorithms against the answers we worked out by hand."""
    nodes = {"A": (0, 0), "B": (2, 2), "C": (4, 0), "D": (5, 2), "E": (7, 2)}
    edges = [("A", "B", 3), ("A", "C", 4), ("B", "D", 3),
             ("C", "D", 6), ("D", "E", 3), ("C", "E", 9)]
    adjacency = build_adjacency(nodes, edges)

    bfs_result = bfs(adjacency, "A", "E")
    ucs_result = ucs(adjacency, "A", "E")
    astar_result = astar(adjacency, nodes, "A", "E")

    # 'assert' stops the program with an error if the statement is False
    assert bfs_result["path"] == ["A", "C", "E"] and bfs_result["cost"] == 13
    assert ucs_result["path"] == ["A", "B", "D", "E"] and ucs_result["cost"] == 9
    assert astar_result["path"] == ["A", "B", "D", "E"] and astar_result["cost"] == 9
    assert astar_result["expanded"] <= ucs_result["expanded"]

    # edge cases: start == goal, and a node that cannot be reached
    assert astar(adjacency, nodes, "A", "A")["path"] == ["A"]
    nodes["Z"] = (50, 50)                       # island with no roads
    adjacency = build_adjacency(nodes, edges)
    assert astar(adjacency, nodes, "A", "Z")["path"] is None

    # multi-stop: 2-Opt and SA must never make the tour longer
    for method in ("2opt", "sa"):
        result = optimize_tour(adjacency, nodes, "A", ["D", "B", "C", "E"], method)
        assert result["length_after"] <= result["length_before"]

    print("All self-tests passed.")
    print("BFS   :", bfs_result["path"], "cost", bfs_result["cost"],
          "expanded", bfs_result["expanded"])
    print("UCS   :", ucs_result["path"], "cost", ucs_result["cost"],
          "expanded", ucs_result["expanded"])
    print("A*    :", astar_result["path"], "cost", astar_result["cost"],
          "expanded", astar_result["expanded"])
    print("Tour  :", result["tour"], "length",
          result["length_before"], "->", result["length_after"])


# This block only runs when you start THIS file directly
# (python python_baseline.py), not when another file imports it.
if __name__ == "__main__":
    run_self_test()
