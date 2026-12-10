use pyo3::prelude::*;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

#[pyclass]
pub struct RustGraph {
    coords: Vec<(f64, f64)>,
    adj: Vec<Vec<(usize, i64)>>,
}

impl RustGraph {
    fn heuristic_scaled(&self, u: usize, v: usize, weight: f64) -> i64 {
        let dx = self.coords[u].0 - self.coords[v].0;
        let dy = self.coords[u].1 - self.coords[v].1;
        (dx.hypot(dy) * weight * 100.0).floor() as i64
    }

    fn astar_internal(
        &self,
        start: usize,
        goal: usize,
        weight: f64,
    ) -> (Vec<usize>, f64, usize, Vec<usize>) {
        let n = self.coords.len();
        if start >= n || goal >= n {
            return (Vec::new(), f64::INFINITY, 0, Vec::new());
        }

        let mut best_g = vec![i64::MAX; n];
        let mut parent: Vec<Option<usize>> = vec![None; n];
        let mut explored_order: Vec<usize> = Vec::new();
        let mut frontier: BinaryHeap<Reverse<(i64, i64, usize)>> = BinaryHeap::new();

        best_g[start] = 0;
        let f0 = self.heuristic_scaled(start, goal, weight);
        frontier.push(Reverse((f0, 0, start)));

        while let Some(Reverse((_f, g, node))) = frontier.pop() {
            if g > best_g[node] {
                continue;
            }
            explored_order.push(node);

            if node == goal {
                let mut path = Vec::new();
                let mut curr = Some(goal);
                while let Some(u) = curr {
                    path.push(u);
                    curr = parent[u];
                }
                path.reverse();
                let cost = (g as f64) / 100.0;
                let expanded = explored_order.len();
                return (path, cost, expanded, explored_order);
            }

            for &(nxt, w) in &self.adj[node] {
                let new_g = g + w;
                if new_g < best_g[nxt] {
                    best_g[nxt] = new_g;
                    parent[nxt] = Some(node);
                    let new_f = new_g + self.heuristic_scaled(nxt, goal, weight);
                    frontier.push(Reverse((new_f, new_g, nxt)));
                }
            }
        }

        let expanded = explored_order.len();
        (Vec::new(), f64::INFINITY, expanded, explored_order)
    }
}

fn calc_tour_cost(tour: &[usize], dist_matrix: &[Vec<f64>]) -> f64 {
    let n = tour.len();
    if n < 2 {
        return 0.0;
    }
    let mut total = 0.0;
    for i in 0..n {
        let u = tour[i];
        let v = tour[(i + 1) % n];
        total += dist_matrix[u][v];
    }
    (total * 100.0).round() / 100.0
}

fn run_two_opt(stops: &[usize], dist_matrix: &[Vec<f64>]) -> (Vec<usize>, f64, f64, usize) {
    let mut tour = stops.to_vec();
    let initial_cost = calc_tour_cost(&tour, dist_matrix);
    let mut best_cost = initial_cost;
    let mut iterations = 0;
    let n = tour.len();

    if n <= 3 {
        return (tour, initial_cost, best_cost, 0);
    }

    let mut improved = true;
    while improved {
        improved = false;
        let mut best_candidate: Option<Vec<usize>> = None;
        let mut best_candidate_cost = best_cost;

        for i in 1..(n - 1) {
            for j in (i + 1)..n {
                let mut candidate = tour.clone();
                candidate[i..=j].reverse();
                let c = calc_tour_cost(&candidate, dist_matrix);
                if c < best_candidate_cost - 1e-9 {
                    best_candidate_cost = c;
                    best_candidate = Some(candidate);
                }
            }
        }

        if let Some(next_tour) = best_candidate {
            tour = next_tour;
            best_cost = best_candidate_cost;
            iterations += 1;
            improved = true;
        }
    }

    (tour, initial_cost, best_cost, iterations)
}

#[pymethods]
impl RustGraph {
    #[new]
    fn new(coords: Vec<(f64, f64)>, edges: Vec<(usize, usize, f64)>) -> Self {
        let n = coords.len();
        let mut adj: Vec<Vec<(usize, i64)>> = vec![Vec::new(); n];
        for (u, v, w) in edges {
            if u < n && v < n {
                let scaled_w = (w * 100.0).round() as i64;
                adj[u].push((v, scaled_w));
            }
        }
        for neighbors in &mut adj {
            neighbors.sort_by_key(|&(v, _)| v);
        }
        RustGraph { coords, adj }
    }

    fn astar(
        &self,
        start: usize,
        goal: usize,
        weight: f64,
    ) -> (Vec<usize>, f64, usize, Vec<usize>) {
        self.astar_internal(start, goal, weight)
    }

    fn optimize_tour(
        &self,
        stops: Vec<usize>,
        weight: f64,
    ) -> (Vec<usize>, f64, f64, usize, Vec<usize>) {
        let m = stops.len();
        let mut dist_matrix = vec![vec![0.0; m]; m];
        let mut path_matrix: Vec<Vec<Vec<usize>>> = vec![vec![Vec::new(); m]; m];

        for i in 0..m {
            for j in 0..m {
                if i == j {
                    dist_matrix[i][j] = 0.0;
                    path_matrix[i][j] = vec![stops[i]];
                } else if j > i {
                    let (path, cost, _, _) = self.astar_internal(stops[i], stops[j], weight);
                    dist_matrix[i][j] = cost;
                    dist_matrix[j][i] = cost;
                    let mut rev_path = path.clone();
                    rev_path.reverse();
                    path_matrix[i][j] = path;
                    path_matrix[j][i] = rev_path;
                }
            }
        }

        let idx_stops: Vec<usize> = (0..m).collect();
        let (opt_idx_tour, initial_cost, best_cost, iterations) =
            run_two_opt(&idx_stops, &dist_matrix);

        let mut opt_stops = Vec::with_capacity(m);
        for &idx in &opt_idx_tour {
            opt_stops.push(stops[idx]);
        }

        let mut full_path: Vec<usize> = Vec::new();
        if m >= 2 {
            for k in 0..m {
                let a = opt_idx_tour[k];
                let b = opt_idx_tour[(k + 1) % m];
                let seg = &path_matrix[a][b];
                if full_path.is_empty() {
                    full_path.extend_from_slice(seg);
                } else if seg.len() > 1 {
                    full_path.extend_from_slice(&seg[1..]);
                }
            }
        } else if m == 1 {
            full_path.push(stops[0]);
        }

        (opt_stops, initial_cost, best_cost, iterations, full_path)
    }
}

#[pyfunction]
fn two_opt_matrix(stops: Vec<usize>, dist_matrix: Vec<Vec<f64>>) -> (Vec<usize>, f64, f64, usize) {
    run_two_opt(&stops, &dist_matrix)
}

#[pymodule]
fn route_engine(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<RustGraph>()?;
    m.add_function(wrap_pyfunction!(two_opt_matrix, m)?)?;
    Ok(())
}
