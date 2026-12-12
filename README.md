# Smart Logistics & Multi-Stop Route Optimizer

An interactive delivery and fleet route optimization system built for **AL-351 Artificial Intelligence Lab** (University of Central Punjab, Lahore). The application combines informed graph search (**A\*** and **Weighted A\***) with meta-heuristic local search (**2-Opt Hill Climbing** and **Simulated Annealing**), using a compiled **Rust (`PyO3`)** search engine to accelerate CPU-intensive pathfinding and multi-stop tour optimization over weighted road networks.

---

## Central AI Query

> *Can combining informed graph search (A\*) with meta-heuristic local search (2-Opt Hill Climbing and Simulated Annealing) compute near-optimal multi-stop delivery routes in real time, and how much latency does offloading the core search engine to Rust save compared to pure Python?*

---

## Core AI Concepts Implemented

* **Uninformed Search (Baselines):**
  * **Breadth-First Search (BFS)** — explores unweighted level-by-level hop paths using a FIFO queue (`collections.deque`) and validates graph connectivity during preprocessing.
  * **Uniform Cost Search (UCS)** — guarantees minimum-cost paths on weighted road networks using a min-heap (`heapq`), applying the goal test upon node removal.
* **Informed Search:**
  * **A\* Search** — minimizes $f(n) = g(n) + h(n)$ using an admissible and consistent straight-line Euclidean distance heuristic $h(n)$.
  * **Weighted A\* Search** — minimizes $f(n) = g(n) + w \cdot h(n)$ ($w > 1$) to aggressively prune node expansions while keeping path cost bounded within $w \times \text{optimal}$.
* **Meta-Heuristics / Local Search:**
  * **2-Opt Hill Climbing** — iteratively reverses tour sub-segments `tour[i..j]` over exact pairwise A\* road distances to untangle crossing delivery segments.
  * **Simulated Annealing** — probabilistically accepts worse moves at higher temperatures ($e^{-\Delta / T}$) while cooling $T \leftarrow T \cdot \alpha$, escaping local minima where greedy 2-Opt stalls.

---

## Datasets (TSPLIB95)

Three public coordinate benchmarks from **TSPLIB95** (`mastqe/tsplib`) are preprocessed via `preprocess.py` into undirected $k$-nearest-neighbor ($k = 6$) weighted road graphs, retaining the largest BFS connected component and verifying strictly positive edge weights:

| Scale | Raw Source File | Preprocessed Graph | Nodes | Undirected Edges | Role in Evaluation |
| :--- | :--- | :--- | :---: | :---: | :--- |
| **Small** | `data/berlin52.tsp` | `data/small_52.json` | 52 | 210 | Real Berlin locations; manual verification, visual 2-Opt inspection, and interactive demo |
| **Medium** | `data/pcb442.tsp` | `data/medium_442.json` | 442 | 1,568 | Mid-scale comparison of heuristic pruning and local-minimum escape |
| **Large** | `data/pr1002.tsp` | `data/large_1002.json` | 1,002 | 3,729 | Stress test highlighting Python vs. compiled Rust (`PyO3`) speed-ups |

---

## System Architecture

```text
[ Raw TSPLIB Datasets (data/*.tsp) ]
                │  preprocess.py (k-NN k=6 + BFS connectivity check)
                ▼
[ Clean Weighted Road Graphs (data/small_52.json, medium_442.json, large_1002.json) ]
                │
        ┌───────┴───────────────────────────────┐
        ▼                                       ▼
[ Python Baseline (python_baseline.py) ]   [ Rust Core (route_engine/src/lib.rs) ]
  • BFS, UCS, A*, Weighted A*                • Compiled via PyO3 + maturin (--release)
  • 2-Opt Hill Climbing & SA                 • Integer-scaled BinaryHeap A* & 2-Opt
        └───────┬───────────────────────────────┘
                ▼
[ Flask Backend (app.py) & 19-Section Notebook (Project_Notebook.ipynb) ]
  • Serves frontend & REST endpoints (/api/graph/<dataset>, /api/route)
                │  HTTP JSON fetch()
                ▼
[ Interactive Vanilla JS Frontend (frontend/index.html, style.css, app.js) ]
  • Click map to set depot and delivery stops (or load sample stops)
  • Switch dataset, mode, algorithm, weight slider (w), and engine (Python / Rust / Compare)
  • Animate explored frontier nodes, final optimal route, and live runtime metrics
```

---

## Repository Structure

```text
smart-route-optimizer/
├── data/
│   ├── berlin52.tsp          # Raw TSPLIB datasets
│   ├── pcb442.tsp
│   ├── pr1002.tsp
│   ├── small_52.json         # Preprocessed connected weighted graphs
│   ├── medium_442.json
│   └── large_1002.json
├── frontend/
│   ├── index.html            # Interactive web UI
│   ├── style.css             # Responsive styling and metrics cards
│   └── app.js                # HTML5 <canvas> renderer, animation & API client
├── route_engine/             # Rust PyO3 extension crate
│   ├── Cargo.toml
│   ├── pyproject.toml
│   └── src/
│       └── lib.rs            # Compiled RustGraph (A* and 2-Opt engine)
├── preprocess.py             # Raw .tsp to k-NN weighted JSON graph builder
├── python_baseline.py        # Pure Python BFS, UCS, A*, Weighted A*, 2-Opt, SA
├── benchmark_rust.py         # Standalone Python vs. Rust parity & latency script
├── app.py                    # Flask backend serving the web UI and REST API
├── Project_Notebook.ipynb    # Complete 19-section technical notebook & charts
├── requirements.txt          # Python dependencies
├── LICENSE
└── README.md
```

---

## Prerequisites & Setup

### 1. Prerequisites
* **Anaconda / Python 3.11+**
* **Rust toolchain** (`rustup`, `rustc`, `cargo`) + Windows C++ Build Tools

### 2. Clone the Repository
```bash
git clone https://github.com/L1S24BSSE0071/smart-route-optimizer.git
cd smart-route-optimizer
```

### 3. Activate Environment & Install Python Dependencies
```bash
conda create -n ailab python=3.11 -y
conda activate ailab
pip install -r requirements.txt
```

### 4. Build the Rust Extension (`route_engine`)
```bash
cd route_engine
maturin develop --release
cd ..
```
Verify the compiled Rust module imports cleanly in Python:
```bash
python -c "import route_engine; print('Rust engine loaded:', dir(route_engine))"
```

---

## Running the Project

### Option A: Launch the Interactive Web Application
1. Start the Flask backend server:
   ```bash
   python app.py
   ```
2. Open **`http://127.0.0.1:5000`** in your browser *(or open `frontend/index.html` with VS Code Live Server while `app.py` is running)*.
3. Select a dataset, click nodes on the canvas (or press **Load Sample Stops**), choose an algorithm and execution engine (**Rust**, **Python**, or **Compare Both**), and click **Run Optimizer**.

### Option B: Run the 19-Section Technical Jupyter Notebook
```bash
jupyter notebook Project_Notebook.ipynb
```
Select the `ailab` kernel and run **Kernel → Restart & Run All** to reproduce all preprocessing checks, parity tests, benchmark tables, and Matplotlib figures from top to bottom.

### Option C: Run Standalone Scripts
```bash
python preprocess.py       # Regenerate JSON road graphs from data/*.tsp
python python_baseline.py  # Verify pure Python baselines on Berlin-52
python benchmark_rust.py   # Run Python vs. Rust parity and speed-up checks
```

---

## Experimental Results & Benchmarks

All results below were measured from **Section 13** of `Project_Notebook.ipynb` across the geometrically farthest `(start, goal)` node pair and 8-stop delivery batches on each graph.

### Experiment A: Point-to-Point Search Efficiency (Pure Python)

| Dataset | Nodes | Algorithm | Path Cost | Hops | Nodes Expanded | Avg Time (ms) |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: |
| Small (Berlin-52) | 52 | BFS | 1,816.35 | 5 | 34 | 0.1302 |
| Small (Berlin-52) | 52 | UCS | 1,557.30 | 7 | 46 | 0.4730 |
| Small (Berlin-52) | 52 | A\* (`w = 1.0`) | **1,557.30** | 7 | 18 | 0.1060 |
| Small (Berlin-52) | 52 | Weighted A\* (`w = 1.5`) | 1,559.48 | 6 | 7 | 0.0878 |
| Small (Berlin-52) | 52 | Weighted A\* (`w = 2.0`) | 1,559.48 | 6 | 7 | 0.0766 |
| Medium (PCB-442) | 442 | BFS | 5,696.65 | 23 | 442 | 1.6368 |
| Medium (PCB-442) | 442 | UCS | 5,427.69 | 24 | 442 | 3.1203 |
| Medium (PCB-442) | 442 | A\* (`w = 1.0`) | **5,427.69** | 24 | 226 | 3.1346 |
| Medium (PCB-442) | 442 | Weighted A\* (`w = 1.5`) | 5,579.61 | 26 | 30 | 0.5036 |
| Medium (PCB-442) | 442 | Weighted A\* (`w = 2.0`) | 5,682.40 | 25 | 28 | 0.5927 |
| Large (PR-1002) | 1,002 | BFS | 23,066.80 | 35 | 989 | 4.7036 |
| Large (PR-1002) | 1,002 | UCS | 20,680.64 | 39 | 1,002 | 8.7334 |
| Large (PR-1002) | 1,002 | A\* (`w = 1.0`) | **20,680.64** | 39 | 467 | 7.8309 |
| Large (PR-1002) | 1,002 | Weighted A\* (`w = 1.5`) | 21,040.46 | 41 | 71 | 1.8398 |
| Large (PR-1002) | 1,002 | Weighted A\* (`w = 2.0`) | 21,633.77 | 42 | 51 | 1.1558 |

### Experiment B: 8-Stop Multi-Stop Tour Optimization (2-Opt vs. Simulated Annealing)

| Dataset | Nodes | Initial Cost | 2-Opt Cost | 2-Opt Saved (%) | 2-Opt Iters | SA Cost | SA Saved (%) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Small (Berlin-52) | 52 | 5,988.10 | 4,096.92 | **31.58%** | 4 | 4,096.92 | **31.58%** |
| Medium (PCB-442) | 442 | 13,877.72 | 12,632.90 | 8.97% | 1 | **12,545.72** | **9.60%** |
| Large (PR-1002) | 1,002 | 60,736.05 | 44,668.72 | **26.45%** | 2 | 44,668.72 | **26.45%** |

### Experiment C: Pure Python vs. Compiled Rust (`PyO3`) Speed-Up

| Dataset | Nodes | Python A\* (ms) | Rust A\* (ms) | A\* Speed-Up | Python 2-Opt Tour (ms) | Rust 2-Opt Tour (ms) | Tour Speed-Up |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Small (Berlin-52) | 52 | 0.2473 | 0.0099 | **24.9x** | 4.2805 | 0.1657 | **25.8x** |
| Medium (PCB-442) | 442 | 2.2680 | 0.1113 | **20.4x** | 20.5467 | 0.6307 | **32.6x** |
| Large (PR-1002) | 1,002 | 4.2724 | 0.1215 | **35.2x** | 22.5397 | 1.1417 | **19.7x** |

### Key Findings
* **Heuristic Pruning with Exact Optimality:** `A* (w = 1.0)` matched `UCS`'s exact optimal cost on every map while reducing expanded nodes by **60.9%** on Berlin-52 (`46 → 18`), **48.9%** on PCB-442 (`442 → 226`), and **53.4%** on PR-1002 (`1,002 → 467`).
* **Weighted A\* Speed-vs-Cost Trade-Off:** On PR-1002, `Weighted A* (w = 2.0)` cut expansions by **94.9%** vs. UCS (`1,002 → 51`) for only **4.6%** extra route cost (`20,680.64 → 21,633.77`).
* **Escaping Local Optima:** On PCB-442, greedy `2-Opt` stopped at a local minimum (`12,632.90`), whereas **Simulated Annealing** escaped the trap and found a shorter delivery tour (`12,545.72`, **9.60%** saved).
* **Rust (`PyO3`) Acceleration:** Offloading `A*` and `2-Opt` to compiled Rust delivered **20.4x–35.2x** speed-ups on single-pair `A*` and **19.7x–32.6x** speed-ups on full 8-stop `2-Opt` routing—keeping end-to-end 1,002-node multi-stop optimization near **1 millisecond**.

---

## Team & Course Information

* **Course:** AL-351 Artificial Intelligence Lab (BSSE) — University of Central Punjab, Lahore
* **Lab Instructor:** Mr. Khizar Iqbal
* **Course Theory Instructor:** Mr. Haider Quraeshi

| Member | Roll Number | Role |
| :--- | :--- | :--- |
| **Zohaib Akmal** | `L1S24BSSE0071` | Technical Lead (Python AI Algorithms, Rust `PyO3` Engine, Flask API, Benchmarks) |
| **Zunaira Sadiq** | `L1S25BSSE0042` | Documentation, UI & QA Lead (19-Section Notebook, Frontend Layout, QA Verification) |

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
