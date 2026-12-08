# Hand Trace – 5-Node Test Graph (Week 1 Verification)

Purpose: check by hand that `python_baseline.py` gives the same answers as pen-and-paper.
The same graph is used in `run_self_test()` inside `python_baseline.py`.

## The graph

| Node | Position (x, y) |
|---|---|
| A (depot / start) | (0, 0) |
| B | (2, 2) |
| C | (4, 0) |
| D | (5, 2) |
| E (goal) | (7, 2) |

Roads (two-way): `A-B 3`, `A-C 4`, `B-D 3`, `C-D 6`, `D-E 3`, `C-E 9`

All simple paths from A to E:

| Path | Cost | Roads used |
|---|---|---|
| A-B-D-E | 3+3+3 = **9** (shortest) | 3 |
| A-C-D-E | 4+6+3 = 13 | 3 |
| A-C-E | 4+9 = 13 | **2** (fewest) |

## 1. BFS (queue, ignores distance)

| Step | Open node | Queue after step | Note |
|---|---|---|---|
| 1 | A | B, C | |
| 2 | B | C, D | D reached from B |
| 3 | C | D, E | E reached from **C** (D already seen) |
| 4 | D | E | E already seen |
| 5 | E | – | goal |

Order opened: A, B, C, D, E. Path = **A-C-E, cost 13**, 5 expanded.
BFS minimises the number of roads, not distance, so it is not the shortest path.

## 2. UCS (priority = g, the distance travelled so far)

| Step | Open node (g) | Heap after step (node: g) | Note |
|---|---|---|---|
| 1 | A (0) | B:3, C:4 | |
| 2 | B (3) | C:4, D:6 | |
| 3 | C (4) | D:6, E:13 | D via C = 10, worse than 6, ignored |
| 4 | D (6) | E:9 (new best), E:13 (old) | E improved 13 → 9 |
| 5 | E (9) | – | goal |

Path = **A-B-D-E, cost 9**, 5 expanded.

## 3. A* (priority f = g + h, h = straight-line distance to E)

Heuristic values to E(7,2): h(A)=√(49+4)=7.28, h(B)=5.00, h(C)=√(9+4)=3.61, h(D)=2.00, h(E)=0.
Every h is at most the true remaining road distance, so h is admissible.

| Step | Open node | Pushed (node: g, f) | Note |
|---|---|---|---|
| 1 | A (f 7.28) | B: g3 f8.00, C: g4 f7.61 | |
| 2 | C (f 7.61, smallest) | D: g10 f12.00, E: g13 f13.00 | |
| 3 | B (f 8.00) | D: g6 f8.00 | better than g10, D updated |
| 4 | D (f 8.00) | E: g9 f9.00 | better than g13, E updated |
| 5 | E (f 9.00) | – | goal |

Order opened: A, C, B, D, E. Path = **A-B-D-E, cost 9**, 5 expanded.
(On a 5-node graph A* has no room to skip nodes; on the real maps it expands far fewer than UCS.)

## 4. 2-Opt on a multi-stop tour

Depot A, stops D, B, C, E, visited in the given order `[A, D, B, C, E]` then back to A.
Shortest road distances between stops (found by A*):
A-B 3, A-C 4, A-D 6, A-E 9, B-C 7, B-D 3, B-E 6, C-D 6, C-E 9, D-E 3.

| Tour | Calculation | Length |
|---|---|---|
| A, D, B, C, E (before) | 6 + 3 + 7 + 9 + 9 | **34** |
| A, C, E, D, B (after 2-Opt) | 4 + 9 + 3 + 3 + 3 | **22** |

2-Opt reverses parts of the tour until no reversal makes it shorter; the code
reports the same 34 → 22. (A, C, E, D, B is the same loop as A, B, D, E, C driven in the opposite direction, also 3+3+3+9+4 = 22.)

## Result

| Check | By hand | Python output | Match |
|---|---|---|---|
| BFS path and cost | A-C-E, 13 | A-C-E, 13 | ✔ |
| UCS path and cost | A-B-D-E, 9 | A-B-D-E, 9 | ✔ |
| A* path and cost | A-B-D-E, 9 | A-B-D-E, 9 | ✔ |
| Tour length before → after | 34 → 22 | 34 → 22 | ✔ |
