<<<<<<< HEAD
# Smart Logistics & Multi-Stop Route Optimizer

An interactive delivery and fleet route optimization system built for **AL-351 Artificial Intelligence Lab** (University of Central Punjab). The application combines informed graph search (**A\***) with meta-heuristic local search (**2-Opt Hill Climbing** and **Simulated Annealing**), using a compiled **Rust (`PyO3`)** search engine to accelerate CPU-intensive pathfinding and tour optimization over real-world road networks.

---

## Central AI Query

> *Can combining informed graph search (A\*) with meta-heuristic local search (2-Opt Hill Climbing and Simulated Annealing) compute near-optimal multi-stop delivery routes in real time, and how much latency does offloading the core search algorithms to Rust save compared to pure Python?*

---

## Core AI Concepts Implemented

* **Uninformed Search (Baseline):**
  * **Breadth-First Search (BFS)** — explores unweighted level-by-level paths using a FIFO queue (`collections.deque`).
  * **Uniform Cost Search (UCS)** — guarantees minimum-cost paths on weighted road networks using a min-heap (`heapq`).
* **Informed Search:**
  * **A\* Search** — minimizes $f(n) = g(n) + h(n)$ using an admissible straight-line distance heuristic (Euclidean / Haversine).
  * **Weighted A\* Search** — minimizes $f(n) = g(n) + w \cdot h(n)$ ($w > 1$) to trade strict optimality for faster expansion.
* **Meta-Heuristics / Local Search:**
  * **2-Opt Hill Climbing** — iteratively reverses tour segments to eliminate crossing paths and reduce total multi-stop distance.
  * **Simulated Annealing** — probabilistically accepts worse moves at high temperatures ($e^{-\Delta / T}$) to escape local optima.

---

## System Architecture

```text
[ Rust Core (route_engine/src/lib.rs) ]
          │  compiled via PyO3 + maturin
          ▼
[ Python Backend (app.py & Project_Notebook.ipynb) ]
  • Loads & preprocesses city road graph (data/city_graph.json)
  • Runs Python vs. Rust benchmarks and Matplotlib analysis
  • Exposes JSON API endpoints (POST /route) and serves the frontend
          │  HTTP fetch()
          ▼
[ Vanilla JS Interactive Frontend (frontend/) ]
  • Click map to set depot and delivery stops
  • Switch algorithms (BFS, UCS, A*, Weighted A*) & engine (Python vs. Rust)
  • Animate explored nodes, final routes, and live runtime metrics
```

---

## Repository Structure

```text
smart-route-optimizer/
├── route_engine/             # Rust PyO3 extension crate
│   ├── Cargo.toml
│   ├── pyproject.toml
│   └── src/
│       └── lib.rs            # Performance-critical A* and 2-Opt implementations
├── data/
│   └── city_graph.json       # Cleaned road network nodes & weighted edges
├── frontend/
│   ├── index.html            # Interactive web UI
│   ├── style.css             # Styling and metrics layout
│   └── app.js                # Canvas/map rendering and API integration
├── python_baseline.py        # Pure Python implementations for comparison
├── app.py                    # Flask backend serving the AI engine
├── Project_Notebook.ipynb    # Complete 19-section technical documentation & experiments
├── requirements.txt          # Python dependencies
└── README.md
```

---

## Prerequisites & Setup

### 1. Prerequisites
* **Anaconda / Python 3.11+ (an active conda/venv is required for `maturin develop`)**
* **Rust toolchain** (`rustup`, `rustc`, `cargo`) + Windows C++ Build Tools

### 2. Clone the Repository
```bash
git clone https://github.com/L1S24BSSE0071/smart-route-optimizer.git
cd smart-route-optimizer
```

### 3. Activate Environment & Install Python Dependencies
```bash
conda activate ailab
pip install -r requirements.txt
```
*(The Rust extension must be built inside this same active conda/venv — `maturin develop` installs into the current environment and fails without one.)*

### 4. Build the Rust Extension (`route_engine`)
```bash
cd route_engine
maturin develop --release
cd ..
```
Verify the compiled Rust module imports cleanly in Python:
```bash
python -c "import route_engine; print('Rust engine loaded successfully')"
```

---

## Running the Project

### Option A: Launch the Interactive Web Application
1. Start the Python backend server:
   ```bash
   python app.py
   ```
2. Open http://localhost:5000 in your browser (Flask serves `frontend/` and enables CORS, so no separate web server is needed).
3. Click the map to select a depot and delivery stops, choose an algorithm and engine (**Python** or **Rust**), and view the live route and performance metrics.

### Option B: Run the Technical Jupyter Notebook
```bash
jupyter notebook Project_Notebook.ipynb
```
Run **Kernel → Restart & Run All** to reproduce all data preprocessing steps, algorithm comparisons, and benchmark visualizations across all 19 sections.

---

## Performance Benchmarks *(Update in Week 4)*

| Algorithm / Engine | Map Size (Nodes) | Path Cost | Nodes Expanded | Execution Time (ms) |
| :--- | :---: | :---: | :---: | :---: |
| BFS (Python) | — | — | — | — |
| UCS (Python) | — | — | — | — |
| A\* (Python) | — | — | — | — |
| Weighted A\* (`w = 1.5`, Python) | — | — | — | — |
| A\* (Rust `PyO3`) | — | — | — | — |
| 2-Opt Multi-Stop (Python vs. Rust) | — | — | — | — |

---

## Team & Course Information

* **Course:** AL-351 Artificial Intelligence Lab (BSSE) — University of Central Punjab, Lahore
* **Lab Instructor:** Khizar Iqbal
* **Course Theory Instructor:** Mr. Haider Sultan Ahad

| Member | Roll Number | Role |
| :--- | :--- | :--- |
| **Zohaib Akmal** | `L1S24BSSE0071` | Technical Lead (Python AI Algorithms, Rust `PyO3` Engine, Backend API) |
| **Zunaira Sadiq** | `L1S25BSSE0042` | Documentation, UI & QA Lead (19-Section Notebook, Frontend UI, Manual Testing) |

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
=======
# smart-route-optimizer
AI Lab Project: Multi-stop delivery route optimizer using A* Search, 2-Opt Local Search, Python, Rust (PyO3), and Vanilla JS.
>>>>>>> parent of ea1ec8e (Revise README with comprehensive project details)
