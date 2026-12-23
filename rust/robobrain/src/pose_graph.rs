//! 2D pose graph optimisation on SE(2) with node 0 fixed, robust loop rejection, and a block-sparse
//! Cholesky solver ordered by greedy minimum degree. Uses only `std`, no external crates, and never
//! panics on invalid inputs.
//!
//! Why block-sparse Cholesky over preconditioned conjugate gradient (PCG): a robot trajectory is
//! mostly a degree-2 chain with relatively few loop shortcuts. Minimum degree eliminates every chain
//! segment with O(1) fill per node, leaving a tiny reduced core of loop-junction nodes. Direct 3x3
//! block Cholesky solves that in well under a millisecond per Gauss-Newton step on a phone CPU for
//! 500 nodes and 30 loops, and stays accurate even when tight loops sit next to loose odometry
//! (where Jacobi-PCG stalls because the chain condition number grows as O(N^2)).
//!
//! Why graduated non-convexity (GNC) with Geman-McClure weights over bare dynamic covariance scaling
//! (DCS): a true loop after tens of metres of drift can start 10-40 sigma away from raw odometry,
//! where a fixed-scale DCS immediately crushes its weight near zero and fails to close the loop.
//! Annealing the Geman-McClure scale lets consistent loops pull the chain closed before rejecting
//! inconsistent ones. Checking the final robust objective against the original pose array catches
//! the isolated single-bad-loop trap where annealing turns a lone outlier on.

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::f64::consts::{PI, TAU};

/// Loops whose unweighted Mahalanobis residual exceeds this many sigma are dropped and re-solved.
const LOOP_REJECT_SIGMAS: f64 = 4.0;
/// Squared Mahalanobis threshold matching `LOOP_REJECT_SIGMAS` (Geman-McClure scale at mu = 1).
const GM_SCALE_FINAL: f64 = LOOP_REJECT_SIGMAS * LOOP_REJECT_SIGMAS;
/// Mean odometry Mahalanobis residual above this marks the result as failed.
const MAX_ODOM_AVG_SIGMA: f64 = 5.0;
/// Maximum number of re-solve rounds after dropping loops over `LOOP_REJECT_SIGMAS`.
const MAX_PRUNE_ROUNDS: usize = 5;

/// Multiplicative decay of the Geman-McClure scale between GNC stages.
const GNC_MU_DECAY: f64 = 1.8;
/// Safety cap on GNC annealing stages (1.8^24 covers scales down from 1e6 to 16).
const GNC_MAX_STAGES: usize = 24;
/// Upper bound on the initial Geman-McClure scale so huge outliers cannot overflow weights.
const GNC_MAX_SCALE: f64 = 1.0e6;
/// Inner Levenberg-Marquardt steps per GNC annealing stage.
const GNC_STAGE_ITERS: usize = 2;

/// Starting, minimum and maximum Levenberg-Marquardt damping factors.
const INITIAL_LM_LAMBDA: f64 = 1.0e-4;
const MIN_LM_LAMBDA: f64 = 1.0e-7;
const MAX_LM_LAMBDA: f64 = 1.0e9;
const LM_GROW: f64 = 10.0;
const LM_SHRINK: f64 = 0.2;
/// Floor for Marquardt diagonal scaling so isolated nodes remain strictly positive definite.
const MARQUARDT_FLOOR: f64 = 1.0e-2;
/// Minimum accepted 3x3 Cholesky pivot before retrying with larger damping.
const PIVOT_MIN: f64 = 1.0e-15;

/// Stop when the largest pose delta or relative cost drop falls below these tolerances.
const STEP_TOL: f64 = 1.0e-7;
const REL_COST_TOL: f64 = 1.0e-9;

/// Cap on nonzero 3x3 blocks in the upper factor (~29 MB) to refuse pathological dense fill-in.
const MAX_FACTOR_BLOCKS: usize = 400_000;

type Vec3 = [f64; 3];
type Mat3 = [[f64; 3]; 3];

/// Measured relative pose of `to` expressed in the local frame of `from`.
#[derive(Clone, Copy, Debug)]
pub struct Edge {
    pub from: usize,
    pub to: usize,
    pub dx: f64,
    pub dy: f64,
    pub dyaw: f64,
    pub sigma_xy: f64,
    pub sigma_yaw: f64,
    pub is_loop: bool,
}

/// Output of [`solve`].
///
/// `used_loops` has the same length as the input `edges`: an entry is `true` only when that edge
/// has `is_loop == true` and survived the final 4-sigma residual check (always `false` for
/// odometry edges, rejected loops, or when `ok == false`).
///
/// `error_before` and `error_after` are the unweighted sum of squared Mahalanobis residuals over
/// the final surviving active edges (all odometry edges plus kept loops), evaluated on the input
/// poses and the solved poses respectively.
#[derive(Clone, Debug)]
pub struct Solved {
    pub nodes: Vec<[f64; 3]>,
    pub used_loops: Vec<bool>,
    pub error_before: f64,
    pub error_after: f64,
    pub ok: bool,
}

struct PreparedEdge {
    from: usize,
    to: usize,
    dx: f64,
    dy: f64,
    dyaw: f64,
    info_xy: f64,
    info_yaw: f64,
    is_loop: bool,
}

struct Residual {
    e_wx: f64,
    e_wy: f64,
    etheta: f64,
    dx_w: f64,
    dy_w: f64,
    s2: f64,
}

/// Symbolic upper-triangular block sparsity pattern of the Cholesky factor `R` (`H = R^T R`).
/// Variables `0..n` are original nodes `1..nodes.len()` permuted by minimum degree; node 0 is fixed.
struct FactorPattern {
    n: usize,
    /// Maps unfixed variable `node - 1` to its elimination rank in `0..n`.
    rank: Vec<usize>,
    /// CSR row pointers of length `n + 1` into `col_idx` and value arrays.
    row_ptr: Vec<usize>,
    /// Strictly ascending off-diagonal column ranks (`> row` and `< n`) for each eliminated row.
    col_idx: Vec<usize>,
}

struct SolverBuffers {
    base_diag: Vec<Mat3>,
    base_vals: Vec<Mat3>,
    work_diag: Vec<Mat3>,
    work_vals: Vec<Mat3>,
    rhs: Vec<Vec3>,
    step: Vec<Vec3>,
    trial: Vec<[f64; 3]>,
}

impl SolverBuffers {
    fn new(pattern: &FactorPattern, node_count: usize) -> Self {
        let n = pattern.n;
        let nnz = pattern.col_idx.len();
        let zero_mat = [[0.0; 3]; 3];
        SolverBuffers {
            base_diag: vec![zero_mat; n],
            base_vals: vec![zero_mat; nnz],
            work_diag: vec![zero_mat; n],
            work_vals: vec![zero_mat; nnz],
            rhs: vec![[0.0; 3]; n],
            step: vec![[0.0; 3]; n],
            trial: vec![[0.0; 3]; node_count],
        }
    }

    fn clear_system(&mut self) {
        let zero_mat = [[0.0; 3]; 3];
        self.base_diag.fill(zero_mat);
        self.base_vals.fill(zero_mat);
        self.rhs.fill([0.0; 3]);
    }
}

/// Solves a 2D pose graph with node 0 held fixed, robust loop rejection, and up to
/// [`MAX_PRUNE_ROUNDS`] re-solve rounds after removing loops above [`LOOP_REJECT_SIGMAS`].
pub fn solve(nodes: &[[f64; 3]], edges: &[Edge], max_iterations: usize) -> Solved {
    if nodes.is_empty() || !all_nodes_finite(nodes) {
        return failed(nodes, edges.len(), 0.0, 0.0);
    }

    let Some(prepared) = prepare_edges(edges, nodes.len()) else {
        return failed(nodes, edges.len(), 0.0, 0.0);
    };

    let mut active = vec![true; prepared.len()];
    let mut state = nodes.to_vec();
    let has_any_loop = prepared.iter().any(|e| e.is_loop);

    if has_any_loop && max_iterations > 0 {
        let n = nodes.len() - 1;
        let mut round = 0usize;
        loop {
            // Restart each pruning round from the original poses so a dropped outlier cannot leave
            // residual bias behind for the remaining loops.
            state.copy_from_slice(nodes);
            let has_active_loop = prepared
                .iter()
                .enumerate()
                .any(|(i, e)| e.is_loop && active[i]);
            if !has_active_loop {
                break;
            }

            let Some(pattern) = build_pattern(n, &prepared, &active) else {
                return failed(nodes, edges.len(), 0.0, 0.0);
            };
            let mut buffers = SolverBuffers::new(&pattern, nodes.len());

            // Phase 1: GNC with Geman-McClure weights so distant true loops can close before
            // inconsistent loops are downweighted.
            let max_s2 = max_active_loop_s2(&state, &prepared, &active);
            let Some(max_s2) = max_s2 else {
                return failed(nodes, edges.len(), 0.0, 0.0);
            };
            if max_s2 > GM_SCALE_FINAL {
                let mut scale = (2.0 * max_s2).min(GNC_MAX_SCALE);
                for _ in 0..GNC_MAX_STAGES {
                    if !run_lm_steps(
                        &mut state,
                        &prepared,
                        &active,
                        &pattern,
                        Some(scale),
                        GNC_STAGE_ITERS,
                        INITIAL_LM_LAMBDA,
                        &mut buffers,
                    ) {
                        return failed(nodes, edges.len(), 0.0, 0.0);
                    }
                    let Some(cur_max_s2) = max_active_loop_s2(&state, &prepared, &active) else {
                        return failed(nodes, edges.len(), 0.0, 0.0);
                    };
                    if cur_max_s2 <= GM_SCALE_FINAL || scale <= GM_SCALE_FINAL {
                        break;
                    }
                    scale = (scale / GNC_MU_DECAY).max(GM_SCALE_FINAL);
                }
            }

            if !run_lm_steps(
                &mut state,
                &prepared,
                &active,
                &pattern,
                Some(GM_SCALE_FINAL),
                max_iterations,
                INITIAL_LM_LAMBDA,
                &mut buffers,
            ) {
                return failed(nodes, edges.len(), 0.0, 0.0);
            }

            // Catch the lone-outlier local minimum where GNC bent the odometry chain further than
            // the capped Geman-McClure penalty of simply leaving the outlier unmatched.
            let orig_robust = total_cost(nodes, &prepared, &active, Some(GM_SCALE_FINAL));
            let solved_robust = total_cost(&state, &prepared, &active, Some(GM_SCALE_FINAL));
            if !orig_robust.is_finite() || !solved_robust.is_finite() {
                return failed(nodes, edges.len(), 0.0, 0.0);
            }
            let fell_back = orig_robust + 1.0e-12 < solved_robust;
            if fell_back {
                state.copy_from_slice(nodes);
            }

            // Phase 2: prune loops above 4 sigma. After a fallback, drop only the single worst
            // loop so any good loop present alongside a massive outlier gets another chance.
            let Some(mut pruned_any) =
                prune_loops(&state, &prepared, &mut active, fell_back)
            else {
                return failed(nodes, edges.len(), 0.0, 0.0);
            };

            if !pruned_any {
                // Remove the mild shrinkage bias of the Geman-McClure kernel on surviving loops.
                if !run_lm_steps(
                    &mut state,
                    &prepared,
                    &active,
                    &pattern,
                    None,
                    max_iterations,
                    INITIAL_LM_LAMBDA,
                    &mut buffers,
                ) {
                    return failed(nodes, edges.len(), 0.0, 0.0);
                }
                if round < MAX_PRUNE_ROUNDS {
                    let Some(post_pruned) =
                        prune_loops(&state, &prepared, &mut active, false)
                    else {
                        return failed(nodes, edges.len(), 0.0, 0.0);
                    };
                    pruned_any = post_pruned;
                }
            }

            if !pruned_any {
                break;
            }
            if round >= MAX_PRUNE_ROUNDS {
                // Re-solve cleanly without the loops dropped on the final allowed round so the
                // returned poses match `used_loops`.
                state.copy_from_slice(nodes);
                let still_has_loop = prepared
                    .iter()
                    .enumerate()
                    .any(|(i, e)| e.is_loop && active[i]);
                if still_has_loop {
                    let Some(final_pattern) = build_pattern(n, &prepared, &active) else {
                        return failed(nodes, edges.len(), 0.0, 0.0);
                    };
                    let mut final_buffers = SolverBuffers::new(&final_pattern, nodes.len());
                    if !run_lm_steps(
                        &mut state,
                        &prepared,
                        &active,
                        &final_pattern,
                        None,
                        max_iterations,
                        INITIAL_LM_LAMBDA,
                        &mut final_buffers,
                    ) {
                        return failed(nodes, edges.len(), 0.0, 0.0);
                    }
                }
                break;
            }
            round += 1;
        }
    } else if has_any_loop {
        // With `max_iterations == 0`, skip optimization but still reject loops over 4 sigma.
        if prune_loops(&state, &prepared, &mut active, false).is_none() {
            return failed(nodes, edges.len(), 0.0, 0.0);
        }
    }

    if !all_nodes_finite(&state) {
        return failed(nodes, edges.len(), 0.0, 0.0);
    }

    let error_before = total_cost(nodes, &prepared, &active, None);
    let error_after = total_cost(&state, &prepared, &active, None);
    if !error_before.is_finite() || !error_after.is_finite() {
        return failed(nodes, edges.len(), 0.0, 0.0);
    }

    let mut odom_sigma_sum = 0.0;
    let mut odom_count = 0usize;
    for edge in &prepared {
        if !edge.is_loop {
            let res = edge_residual(state[edge.from], state[edge.to], edge);
            if !res.s2.is_finite() || res.s2 < 0.0 {
                return failed(nodes, edges.len(), 0.0, 0.0);
            }
            odom_sigma_sum += res.s2.sqrt();
            odom_count += 1;
        }
    }
    let avg_odom_sigma = if odom_count > 0 {
        odom_sigma_sum / odom_count as f64
    } else {
        0.0
    };
    if !avg_odom_sigma.is_finite() || avg_odom_sigma > MAX_ODOM_AVG_SIGMA {
        return failed(nodes, edges.len(), error_before, error_after);
    }

    let used_loops = prepared
        .iter()
        .enumerate()
        .map(|(i, e)| e.is_loop && active[i])
        .collect();

    Solved {
        nodes: state,
        used_loops,
        error_before,
        error_after,
        ok: true,
    }
}

/// Moves a world-frame map point `(x, y)` measured near `node` rigidly with that node's change
/// from `old[node]` to `new[node]`. Returns `(x, y)` unchanged on bad indices, mismatched slice
/// lengths, or non-finite inputs.
pub fn correct_point(
    x: f64,
    y: f64,
    old: &[[f64; 3]],
    new: &[[f64; 3]],
    node: usize,
) -> (f64, f64) {
    if old.len() != new.len() || node >= old.len() || !x.is_finite() || !y.is_finite() {
        return (x, y);
    }
    let old_pose = old[node];
    let new_pose = new[node];
    if !pose_is_finite(old_pose) || !pose_is_finite(new_pose) {
        return (x, y);
    }
    let dtheta = wrap_angle(new_pose[2] - old_pose[2]);
    let (sin_d, cos_d) = dtheta.sin_cos();
    let dx = x - old_pose[0];
    let dy = y - old_pose[1];
    let nx = new_pose[0] + cos_d * dx - sin_d * dy;
    let ny = new_pose[1] + sin_d * dx + cos_d * dy;
    if nx.is_finite() && ny.is_finite() {
        (nx, ny)
    } else {
        (x, y)
    }
}

/// Wraps an angle in radians into `[-PI, PI]` in constant time.
fn wrap_angle(angle: f64) -> f64 {
    let mut a = (angle + PI) % TAU;
    if a < 0.0 {
        a += TAU;
    }
    a - PI
}

fn pose_is_finite(pose: [f64; 3]) -> bool {
    pose[0].is_finite() && pose[1].is_finite() && pose[2].is_finite()
}

fn all_nodes_finite(nodes: &[[f64; 3]]) -> bool {
    nodes.iter().all(|&p| pose_is_finite(p))
}

fn failed(nodes: &[[f64; 3]], edge_count: usize, error_before: f64, error_after: f64) -> Solved {
    Solved {
        nodes: nodes.to_vec(),
        used_loops: vec![false; edge_count],
        error_before,
        error_after,
        ok: false,
    }
}

fn prepare_edges(edges: &[Edge], node_count: usize) -> Option<Vec<PreparedEdge>> {
    let mut out = Vec::with_capacity(edges.len());
    for e in edges {
        if e.from >= node_count || e.to >= node_count {
            return None;
        }
        if !e.dx.is_finite() || !e.dy.is_finite() || !e.dyaw.is_finite() {
            return None;
        }
        if !e.sigma_xy.is_finite() || e.sigma_xy <= 0.0 {
            return None;
        }
        if !e.sigma_yaw.is_finite() || e.sigma_yaw <= 0.0 {
            return None;
        }
        let inv_xy = 1.0 / e.sigma_xy;
        let inv_yaw = 1.0 / e.sigma_yaw;
        let info_xy = inv_xy * inv_xy;
        let info_yaw = inv_yaw * inv_yaw;
        if !info_xy.is_finite() || !info_yaw.is_finite() || info_xy <= 0.0 || info_yaw <= 0.0 {
            return None;
        }
        out.push(PreparedEdge {
            from: e.from,
            to: e.to,
            dx: e.dx,
            dy: e.dy,
            dyaw: e.dyaw,
            info_xy,
            info_yaw,
            is_loop: e.is_loop,
        });
    }
    Some(out)
}

/// Computes the world-frame translation error `e_w = (t_to - t_from) - R(yaw_from) * t_meas` and
/// wrapped yaw error. Because `sigma_xy` is isotropic, `||e_w||^2` equals the squared translation
/// error in the frame of `from`.
fn edge_residual(from: [f64; 3], to: [f64; 3], edge: &PreparedEdge) -> Residual {
    let (sin_i, cos_i) = from[2].sin_cos();
    let dx_w = to[0] - from[0];
    let dy_w = to[1] - from[1];
    let e_wx = dx_w - (cos_i * edge.dx - sin_i * edge.dy);
    let e_wy = dy_w - (sin_i * edge.dx + cos_i * edge.dy);
    let etheta = wrap_angle(to[2] - from[2] - edge.dyaw);
    let s2 = (e_wx * e_wx + e_wy * e_wy) * edge.info_xy + etheta * etheta * edge.info_yaw;
    Residual {
        e_wx,
        e_wy,
        etheta,
        dx_w,
        dy_w,
        s2,
    }
}

fn gm_cost(s2: f64, scale: f64) -> f64 {
    if !s2.is_finite() {
        return f64::INFINITY;
    }
    if s2 >= scale * 1.0e16 {
        return scale;
    }
    scale * (s2 / (scale + s2))
}

fn gm_weight(s2: f64, scale: f64) -> f64 {
    if !s2.is_finite() || s2 >= scale * 1.0e150 {
        return 0.0;
    }
    let ratio = scale / (scale + s2);
    ratio * ratio
}

fn total_cost(
    state: &[[f64; 3]],
    edges: &[PreparedEdge],
    active: &[bool],
    gm_scale: Option<f64>,
) -> f64 {
    let mut sum = 0.0;
    for (idx, edge) in edges.iter().enumerate() {
        if !active[idx] {
            continue;
        }
        let s2 = edge_residual(state[edge.from], state[edge.to], edge).s2;
        if !s2.is_finite() || s2 < 0.0 {
            return f64::INFINITY;
        }
        sum += match (edge.is_loop, gm_scale) {
            (true, Some(scale)) => gm_cost(s2, scale),
            _ => s2,
        };
    }
    sum
}

fn max_active_loop_s2(state: &[[f64; 3]], edges: &[PreparedEdge], active: &[bool]) -> Option<f64> {
    let mut max_s2 = 0.0_f64;
    for (idx, edge) in edges.iter().enumerate() {
        if !active[idx] || !edge.is_loop {
            continue;
        }
        let s2 = edge_residual(state[edge.from], state[edge.to], edge).s2;
        if !s2.is_finite() || s2 < 0.0 {
            return None;
        }
        if s2 > max_s2 {
            max_s2 = s2;
        }
    }
    Some(max_s2)
}

/// Drops active loops whose unweighted residual exceeds [`LOOP_REJECT_SIGMAS`]. When `only_worst`
/// is set, removes at most the single largest offending loop. Returns `None` on non-finite error.
fn prune_loops(
    state: &[[f64; 3]],
    edges: &[PreparedEdge],
    active: &mut [bool],
    only_worst: bool,
) -> Option<bool> {
    let mut worst_idx = None;
    let mut worst_s2 = GM_SCALE_FINAL;
    let mut pruned = false;

    for (idx, edge) in edges.iter().enumerate() {
        if !active[idx] || !edge.is_loop {
            continue;
        }
        let s2 = edge_residual(state[edge.from], state[edge.to], edge).s2;
        if !s2.is_finite() || s2 < 0.0 {
            return None;
        }
        if s2 > GM_SCALE_FINAL {
            if only_worst {
                if s2 > worst_s2 {
                    worst_s2 = s2;
                    worst_idx = Some(idx);
                }
            } else {
                active[idx] = false;
                pruned = true;
            }
        }
    }

    if let Some(idx) = worst_idx {
        active[idx] = false;
        pruned = true;
    }
    Some(pruned)
}

/// Runs Levenberg-Marquardt steps on either the Geman-McClure objective (`Some(scale)`) or the
/// unweighted least-squares objective (`None`).
#[allow(clippy::too_many_arguments)]
fn run_lm_steps(
    state: &mut [[f64; 3]],
    edges: &[PreparedEdge],
    active: &[bool],
    pattern: &FactorPattern,
    gm_scale: Option<f64>,
    max_steps: usize,
    lambda_init: f64,
    buffers: &mut SolverBuffers,
) -> bool {
    let mut current_cost = total_cost(state, edges, active, gm_scale);
    if !current_cost.is_finite() {
        return false;
    }
    let mut lambda = lambda_init;

    for _ in 0..max_steps {
        if !assemble_system(state, edges, active, pattern, gm_scale, buffers) {
            return false;
        }
        let mut accepted = false;
        let mut converged = false;

        while lambda <= MAX_LM_LAMBDA {
            let max_step = match factor_and_solve(pattern, lambda, buffers) {
                Ok(step) if step.is_finite() => step,
                _ => {
                    lambda *= LM_GROW;
                    continue;
                }
            };
            if max_step < STEP_TOL {
                converged = true;
                break;
            }

            buffers.trial.copy_from_slice(state);
            for (node_idx, pose) in buffers.trial.iter_mut().enumerate().skip(1) {
                let delta = buffers.step[pattern.rank[node_idx - 1]];
                pose[0] += delta[0];
                pose[1] += delta[1];
                pose[2] = wrap_angle(pose[2] + delta[2]);
            }

            let trial_cost = if all_nodes_finite(&buffers.trial) {
                total_cost(&buffers.trial, edges, active, gm_scale)
            } else {
                f64::INFINITY
            };

            if trial_cost.is_finite() && trial_cost < current_cost {
                let rel_drop = if current_cost > 0.0 {
                    (current_cost - trial_cost) / current_cost
                } else {
                    0.0
                };
                state.copy_from_slice(&buffers.trial);
                current_cost = trial_cost;
                lambda = (lambda * LM_SHRINK).max(MIN_LM_LAMBDA);
                accepted = true;
                if rel_drop < REL_COST_TOL {
                    converged = true;
                }
                break;
            }
            lambda *= LM_GROW;
        }

        if converged || !accepted {
            break;
        }
    }
    true
}

/// Computes the elimination ordering and exact symbolic fill-in pattern of the upper factor `R`
/// via greedy minimum degree on the unfixed block graph (nodes `1..`).
fn build_pattern(n: usize, edges: &[PreparedEdge], active: &[bool]) -> Option<FactorPattern> {
    if n == 0 {
        return Some(FactorPattern {
            n: 0,
            rank: Vec::new(),
            row_ptr: vec![0],
            col_idx: Vec::new(),
        });
    }

    let mut adj = vec![Vec::<usize>::new(); n];
    for (idx, edge) in edges.iter().enumerate() {
        if !active[idx] || edge.from == edge.to || edge.from == 0 || edge.to == 0 {
            continue;
        }
        let u = edge.from - 1;
        let v = edge.to - 1;
        adj[u].push(v);
        adj[v].push(u);
    }
    for row in &mut adj {
        row.sort_unstable();
        row.dedup();
    }

    let mut alive = vec![true; n];
    let mut heap = BinaryHeap::with_capacity(n);
    for (v, row) in adj.iter().enumerate() {
        heap.push(Reverse((row.len(), v)));
    }

    let mut rank = vec![0usize; n];
    let mut upper_orig = Vec::with_capacity(n);
    let mut merged = Vec::new();
    let mut eliminated = 0usize;

    while let Some(Reverse((deg, v))) = heap.pop() {
        if !alive[v] || deg != adj[v].len() {
            continue;
        }
        alive[v] = false;
        rank[v] = eliminated;
        eliminated += 1;

        let nbrs = std::mem::take(&mut adj[v]);
        for &w in &nbrs {
            let old_len = adj[w].len();
            merge_clique_row(&adj[w], &nbrs, v, w, &mut merged);
            std::mem::swap(&mut adj[w], &mut merged);
            let new_len = adj[w].len();
            if new_len != old_len {
                heap.push(Reverse((new_len, w)));
            }
        }
        upper_orig.push(nbrs);
    }

    if eliminated != n {
        return None;
    }

    let mut row_ptr = Vec::with_capacity(n + 1);
    let mut col_idx = Vec::new();
    row_ptr.push(0);
    for mut nbrs in upper_orig {
        for u in &mut nbrs {
            *u = rank[*u];
        }
        nbrs.sort_unstable();
        if col_idx.len().saturating_add(nbrs.len()) > MAX_FACTOR_BLOCKS {
            return None;
        }
        col_idx.extend_from_slice(&nbrs);
        row_ptr.push(col_idx.len());
    }

    Some(FactorPattern {
        n,
        rank,
        row_ptr,
        col_idx,
    })
}

/// Computes the sorted set `(old \ {skip_v}) U (nbrs \ {skip_w})` into `out`.
fn merge_clique_row(old: &[usize], nbrs: &[usize], skip_v: usize, skip_w: usize, out: &mut Vec<usize>) {
    out.clear();
    let (mut i, mut j) = (0usize, 0usize);
    while i < old.len() && j < nbrs.len() {
        let a = old[i];
        if a == skip_v {
            i += 1;
            continue;
        }
        let b = nbrs[j];
        if b == skip_w {
            j += 1;
            continue;
        }
        if a < b {
            out.push(a);
            i += 1;
        } else if b < a {
            out.push(b);
            j += 1;
        } else {
            out.push(a);
            i += 1;
            j += 1;
        }
    }
    while i < old.len() {
        let a = old[i];
        if a != skip_v {
            out.push(a);
        }
        i += 1;
    }
    while j < nbrs.len() {
        let b = nbrs[j];
        if b != skip_w {
            out.push(b);
        }
        j += 1;
    }
}

fn find_slot(pattern: &FactorPattern, row: usize, col: usize) -> Option<usize> {
    let start = pattern.row_ptr[row];
    let end = pattern.row_ptr[row + 1];
    pattern.col_idx[start..end]
        .binary_search(&col)
        .ok()
        .map(|offset| start + offset)
}

/// Assembles the upper-triangular Gauss-Newton normal matrix `H = J^T W J` and right-hand side
/// `b = -J^T W e` in the permuted elimination order.
///
/// With `e_w = (t_j - t_i) - R(yaw_i) * t_z` and `e_yaw = wrap(yaw_j - yaw_i - dyaw_z)`, the
/// Jacobians simplify through `cos^2 + sin^2 = 1` so `H_ii`, `H_jj`, `H_ij`, `b_i` and `b_j` need
/// no trigonometric terms beyond the residual itself.
fn assemble_system(
    state: &[[f64; 3]],
    edges: &[PreparedEdge],
    active: &[bool],
    pattern: &FactorPattern,
    gm_scale: Option<f64>,
    buffers: &mut SolverBuffers,
) -> bool {
    buffers.clear_system();
    for (idx, edge) in edges.iter().enumerate() {
        if !active[idx] {
            continue;
        }
        let res = edge_residual(state[edge.from], state[edge.to], edge);
        if !res.s2.is_finite() || res.s2 < 0.0 {
            return false;
        }
        // Self-loops have zero Jacobian with respect to the pose.
        if edge.from == edge.to {
            continue;
        }
        let w = match (edge.is_loop, gm_scale) {
            (true, Some(scale)) => gm_weight(res.s2, scale),
            _ => 1.0,
        };
        if w == 0.0 {
            continue;
        }
        let w_xy = w * edge.info_xy;
        let w_yaw = w * edge.info_yaw;
        if !w_xy.is_finite() || !w_yaw.is_finite() {
            return false;
        }

        if edge.from > 0 {
            let ru = pattern.rank[edge.from - 1];
            let d = &mut buffers.base_diag[ru];
            let c_x = w_xy * res.dx_w;
            let c_y = w_xy * res.dy_w;
            d[0][0] += w_xy;
            d[0][2] -= c_y;
            d[1][1] += w_xy;
            d[1][2] += c_x;
            d[2][0] -= c_y;
            d[2][1] += c_x;
            d[2][2] += c_x * res.dx_w + c_y * res.dy_w + w_yaw;

            let rhs = &mut buffers.rhs[ru];
            rhs[0] += w_xy * res.e_wx;
            rhs[1] += w_xy * res.e_wy;
            rhs[2] += w_xy * (res.dx_w * res.e_wy - res.dy_w * res.e_wx) + w_yaw * res.etheta;
        }

        if edge.to > 0 {
            let rv = pattern.rank[edge.to - 1];
            let d = &mut buffers.base_diag[rv];
            d[0][0] += w_xy;
            d[1][1] += w_xy;
            d[2][2] += w_yaw;

            let rhs = &mut buffers.rhs[rv];
            rhs[0] -= w_xy * res.e_wx;
            rhs[1] -= w_xy * res.e_wy;
            rhs[2] -= w_yaw * res.etheta;
        }

        if edge.from > 0 && edge.to > 0 {
            let ru = pattern.rank[edge.from - 1];
            let rv = pattern.rank[edge.to - 1];
            if ru < rv {
                let Some(slot) = find_slot(pattern, ru, rv) else {
                    return false;
                };
                let b = &mut buffers.base_vals[slot];
                b[0][0] -= w_xy;
                b[1][1] -= w_xy;
                b[2][0] += w_xy * res.dy_w;
                b[2][1] -= w_xy * res.dx_w;
                b[2][2] -= w_yaw;
            } else {
                let Some(slot) = find_slot(pattern, rv, ru) else {
                    return false;
                };
                let b = &mut buffers.base_vals[slot];
                b[0][0] -= w_xy;
                b[0][2] += w_xy * res.dy_w;
                b[1][1] -= w_xy;
                b[1][2] -= w_xy * res.dx_w;
                b[2][2] -= w_yaw;
            }
        }
    }
    true
}

/// Factors `(H + lambda * D) = R^T R` in place on the scratch arrays and solves `R^T R step = rhs`.
/// Returns the largest absolute step component across all free nodes.
fn factor_and_solve(
    pattern: &FactorPattern,
    lambda: f64,
    buffers: &mut SolverBuffers,
) -> Result<f64, ()> {
    let n = pattern.n;
    for (dst, src) in buffers.work_diag.iter_mut().zip(&buffers.base_diag) {
        *dst = *src;
        for k in 0..3 {
            let scale = src[k][k].max(MARQUARDT_FLOOR);
            dst[k][k] += lambda * scale;
        }
    }
    buffers.work_vals.copy_from_slice(&buffers.base_vals);

    for i in 0..n {
        let r_ii = chol3(&buffers.work_diag[i])?;
        buffers.work_diag[i] = r_ii;

        let i_start = pattern.row_ptr[i];
        let i_end = pattern.row_ptr[i + 1];
        for a in i_start..i_end {
            buffers.work_vals[a] = solve_rt_mat3(&r_ii, &buffers.work_vals[a]);
        }

        // Right-looking Schur complement update: S[j, k] -= R[i, j]^T * R[i, k] for j <= k.
        for a in i_start..i_end {
            let j = pattern.col_idx[a];
            let r_ij = buffers.work_vals[a];
            sub_at_b(&mut buffers.work_diag[j], &r_ij, &r_ij);

            let mut p = pattern.row_ptr[j];
            let j_end = pattern.row_ptr[j + 1];
            for b in (a + 1)..i_end {
                let k = pattern.col_idx[b];
                while p < j_end && pattern.col_idx[p] < k {
                    p += 1;
                }
                if p >= j_end || pattern.col_idx[p] != k {
                    return Err(());
                }
                let r_ik = buffers.work_vals[b];
                sub_at_b(&mut buffers.work_vals[p], &r_ij, &r_ik);
                p += 1;
            }
        }
    }

    // Forward substitution: R^T y = rhs.
    buffers.step.copy_from_slice(&buffers.rhs);
    for i in 0..n {
        let yi = solve_rt_vec3(&buffers.work_diag[i], buffers.step[i]);
        buffers.step[i] = yi;
        let i_start = pattern.row_ptr[i];
        let i_end = pattern.row_ptr[i + 1];
        for idx in i_start..i_end {
            let j = pattern.col_idx[idx];
            sub_rt_vec3(&mut buffers.step[j], &buffers.work_vals[idx], yi);
        }
    }

    // Back substitution: R x = y.
    let mut max_step = 0.0_f64;
    for i in (0..n).rev() {
        let mut xi = buffers.step[i];
        let i_start = pattern.row_ptr[i];
        let i_end = pattern.row_ptr[i + 1];
        for idx in i_start..i_end {
            let j = pattern.col_idx[idx];
            sub_r_vec3(&mut xi, &buffers.work_vals[idx], buffers.step[j]);
        }
        let solved = solve_r_vec3(&buffers.work_diag[i], xi);
        for v in solved {
            if !v.is_finite() {
                return Err(());
            }
            let av = v.abs();
            if av > max_step {
                max_step = av;
            }
        }
        buffers.step[i] = solved;
    }

    Ok(max_step)
}

/// Upper-triangular Cholesky factor `r` satisfying `r^T r = a` for a symmetric 3x3 block.
fn chol3(a: &Mat3) -> Result<Mat3, ()> {
    let d00 = a[0][0];
    if !d00.is_finite() || d00 <= PIVOT_MIN {
        return Err(());
    }
    let r00 = d00.sqrt();
    let r01 = a[0][1] / r00;
    let r02 = a[0][2] / r00;

    let d11 = a[1][1] - r01 * r01;
    if !d11.is_finite() || d11 <= PIVOT_MIN {
        return Err(());
    }
    let r11 = d11.sqrt();
    let r12 = (a[1][2] - r01 * r02) / r11;

    let d22 = a[2][2] - r02 * r02 - r12 * r12;
    if !d22.is_finite() || d22 <= PIVOT_MIN {
        return Err(());
    }
    let r22 = d22.sqrt();

    Ok([[r00, r01, r02], [0.0, r11, r12], [0.0, 0.0, r22]])
}

fn solve_rt_mat3(r: &Mat3, s: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for col in 0..3 {
        let x0 = s[0][col] / r[0][0];
        let x1 = (s[1][col] - r[0][1] * x0) / r[1][1];
        let x2 = (s[2][col] - r[0][2] * x0 - r[1][2] * x1) / r[2][2];
        out[0][col] = x0;
        out[1][col] = x1;
        out[2][col] = x2;
    }
    out
}

fn solve_rt_vec3(r: &Mat3, b: Vec3) -> Vec3 {
    let x0 = b[0] / r[0][0];
    let x1 = (b[1] - r[0][1] * x0) / r[1][1];
    let x2 = (b[2] - r[0][2] * x0 - r[1][2] * x1) / r[2][2];
    [x0, x1, x2]
}

fn solve_r_vec3(r: &Mat3, b: Vec3) -> Vec3 {
    let x2 = b[2] / r[2][2];
    let x1 = (b[1] - r[1][2] * x2) / r[1][1];
    let x0 = (b[0] - r[0][1] * x1 - r[0][2] * x2) / r[0][0];
    [x0, x1, x2]
}

fn sub_at_b(target: &mut Mat3, a: &Mat3, b: &Mat3) {
    for p in 0..3 {
        for q in 0..3 {
            target[p][q] -= a[0][p] * b[0][q] + a[1][p] * b[1][q] + a[2][p] * b[2][q];
        }
    }
}

fn sub_rt_vec3(target: &mut Vec3, r: &Mat3, v: Vec3) {
    for p in 0..3 {
        target[p] -= r[0][p] * v[0] + r[1][p] * v[1] + r[2][p] * v[2];
    }
}

fn sub_r_vec3(target: &mut Vec3, r: &Mat3, v: Vec3) {
    for p in 0..3 {
        target[p] -= r[p][0] * v[0] + r[p][1] * v[1] + r[p][2] * v[2];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn chain_pose(from: [f64; 3], dx: f64, dy: f64, dyaw: f64) -> [f64; 3] {
        let (s, c) = from[2].sin_cos();
        [
            from[0] + c * dx - s * dy,
            from[1] + s * dx + c * dy,
            wrap_angle(from[2] + dyaw),
        ]
    }

    fn relative_pose(from: [f64; 3], to: [f64; 3]) -> (f64, f64, f64) {
        let (s, c) = from[2].sin_cos();
        let dx_w = to[0] - from[0];
        let dy_w = to[1] - from[1];
        (
            c * dx_w + s * dy_w,
            -s * dx_w + c * dy_w,
            wrap_angle(to[2] - from[2]),
        )
    }

    fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
        (a[0] - b[0]).hypot(a[1] - b[1])
    }

    /// Builds a 40 m square (4 sides of 10 m, 32 steps per side = 128 edges, 129 nodes) with 2%
    /// distance scale error and -3 degrees total heading drift.
    fn drifted_square(sigma_xy: f64, sigma_yaw: f64) -> (Vec<[f64; 3]>, Vec<[f64; 3]>, Vec<Edge>) {
        const STEPS_PER_SIDE: usize = 32;
        const TOTAL_STEPS: usize = STEPS_PER_SIDE * 4;
        let step_m = 10.0 / STEPS_PER_SIDE as f64;
        let yaw_drift_per_step = -3.0_f64.to_radians() / TOTAL_STEPS as f64;

        let mut truth = Vec::with_capacity(TOTAL_STEPS + 1);
        let mut odom = Vec::with_capacity(TOTAL_STEPS + 1);
        let mut edges = Vec::with_capacity(TOTAL_STEPS);
        truth.push([0.0, 0.0, 0.0]);
        odom.push([0.0, 0.0, 0.0]);

        for k in 0..TOTAL_STEPS {
            let turn = if (k + 1) % STEPS_PER_SIDE == 0 {
                FRAC_PI_2
            } else {
                0.0
            };
            truth.push(chain_pose(truth[k], step_m, 0.0, turn));

            let dx = step_m * 1.02;
            let dyaw = turn + yaw_drift_per_step;
            odom.push(chain_pose(odom[k], dx, 0.0, dyaw));
            edges.push(Edge {
                from: k,
                to: k + 1,
                dx,
                dy: 0.0,
                dyaw,
                sigma_xy,
                sigma_yaw,
                is_loop: false,
            });
        }
        (truth, odom, edges)
    }

    #[test]
    fn square_loop_cuts_end_error_and_improves_middle() {
        let (truth, odom, mut edges) = drifted_square(0.02, 0.01);
        let last = odom.len() - 1;
        let end_before = dist(odom[last], truth[last]);
        assert!(end_before > 0.3);

        edges.push(Edge {
            from: last,
            to: 0,
            dx: 0.0,
            dy: 0.0,
            dyaw: 0.0,
            sigma_xy: 0.01,
            sigma_yaw: 0.005,
            is_loop: true,
        });

        let solved = solve(&odom, &edges, 25);
        assert!(solved.ok);
        assert!(solved.used_loops[last]);
        assert_eq!(solved.used_loops.iter().filter(|&&u| u).count(), 1);

        let end_after = dist(solved.nodes[last], truth[last]);
        assert!(
            end_after < 0.1 * end_before,
            "end error did not drop by >90%: before={end_before}, after={end_after}"
        );
        assert!(solved.error_after < 0.1 * solved.error_before);

        for k in 0..=last {
            let err_before = dist(odom[k], truth[k]);
            let err_after = dist(solved.nodes[k], truth[k]);
            assert!(
                err_after <= err_before + 1.0e-3,
                "node {k} got worse: before={err_before}, after={err_after}"
            );
        }
    }

    #[test]
    fn rejects_wrong_loop_and_keeps_right_loop() {
        let (truth, odom, mut edges) = drifted_square(0.02, 0.02);
        let last = odom.len() - 1;
        let good_idx = edges.len();
        edges.push(Edge {
            from: last,
            to: 0,
            dx: 0.0,
            dy: 0.0,
            dyaw: 0.0,
            sigma_xy: 0.05,
            sigma_yaw: 0.02,
            is_loop: true,
        });
        let bad_idx = edges.len();
        edges.push(Edge {
            from: last,
            to: 0,
            dx: 1.5,
            dy: 0.0,
            dyaw: 0.0,
            sigma_xy: 0.05,
            sigma_yaw: 0.02,
            is_loop: true,
        });

        let solved = solve(&odom, &edges, 30);
        assert!(solved.ok);
        assert!(solved.used_loops[good_idx], "good loop should remain");
        assert!(!solved.used_loops[bad_idx], "wrong loop should be dropped");
        assert!(dist(solved.nodes[last], truth[last]) < 0.05);
    }

    #[test]
    fn rejects_isolated_wrong_loop() {
        let (truth, _odom, mut edges) = drifted_square(0.02, 0.02);
        // Rebuild exact clean odometry along the true square so only the bad loop disagrees.
        let last = truth.len() - 1;
        edges.clear();
        for k in 0..last {
            let (dx, dy, dyaw) = relative_pose(truth[k], truth[k + 1]);
            edges.push(Edge {
                from: k,
                to: k + 1,
                dx,
                dy,
                dyaw,
                sigma_xy: 0.004,
                sigma_yaw: 0.002,
                is_loop: false,
            });
        }
        let bad_idx = edges.len();
        edges.push(Edge {
            from: last,
            to: 0,
            dx: 1.5,
            dy: 0.0,
            dyaw: 0.0,
            sigma_xy: 0.05,
            sigma_yaw: 0.02,
            is_loop: true,
        });

        let solved = solve(&truth, &edges, 30);
        assert!(solved.ok);
        assert!(!solved.used_loops[bad_idx]);
        assert!(dist(solved.nodes[last], truth[last]) < 1.0e-6);
    }

    #[test]
    fn no_loops_leaves_nodes_unchanged() {
        let (_truth, odom, edges) = drifted_square(0.02, 0.01);
        let solved = solve(&odom, &edges, 20);
        assert!(solved.ok);
        assert!(solved.used_loops.iter().all(|&u| !u));
        for (a, b) in solved.nodes.iter().zip(&odom) {
            assert!((a[0] - b[0]).abs() < 1.0e-9);
            assert!((a[1] - b[1]).abs() < 1.0e-9);
            assert!((a[2] - b[2]).abs() < 1.0e-9);
        }
    }

    #[test]
    fn wraps_angles_across_pi_boundary() {
        assert!((wrap_angle(PI + 0.1) - (-PI + 0.1)).abs() < 1.0e-12);
        assert!((wrap_angle(-PI - 0.1) - (PI - 0.1)).abs() < 1.0e-12);
        assert!((wrap_angle(3.0 * PI) - (-PI)).abs() < 1.0e-12);
        assert!(wrap_angle(-3.0 * PI).abs() <= PI);

        let steps = 10usize;
        let mut truth = Vec::with_capacity(steps + 1);
        let mut odom = Vec::with_capacity(steps + 1);
        let mut edges = Vec::with_capacity(steps + 1);
        truth.push([0.0, 0.0, PI - 0.1]);
        odom.push([0.0, 0.0, PI - 0.1]);

        for k in 0..steps {
            let dyaw_true = 0.05;
            truth.push(chain_pose(truth[k], 0.3, 0.0, dyaw_true));
            let dyaw_meas = dyaw_true + 0.01;
            odom.push(chain_pose(odom[k], 0.3, 0.0, dyaw_meas));
            edges.push(Edge {
                from: k,
                to: k + 1,
                dx: 0.3,
                dy: 0.0,
                dyaw: dyaw_meas,
                sigma_xy: 0.02,
                sigma_yaw: 0.02,
                is_loop: false,
            });
        }

        let (ldx, ldy, ldyaw) = relative_pose(truth[steps], truth[0]);
        edges.push(Edge {
            from: steps,
            to: 0,
            dx: ldx,
            dy: ldy,
            dyaw: ldyaw,
            sigma_xy: 0.01,
            sigma_yaw: 0.01,
            is_loop: true,
        });

        let solved = solve(&odom, &edges, 25);
        assert!(solved.ok);
        assert!(solved.used_loops[steps]);
        for pose in &solved.nodes {
            assert!(pose[2] >= -PI && pose[2] <= PI);
        }
        assert!(dist(solved.nodes[steps], truth[steps]) < 0.02);
        assert!(wrap_angle(solved.nodes[steps][2] - truth[steps][2]).abs() < 0.02);
    }

    #[test]
    fn figure_of_eight_1500_nodes_solves_and_is_finite() {
        const HALF: usize = 750;
        const TOTAL: usize = HALF * 2;
        let dt = TAU / HALF as f64;
        let radius = 0.3 / dt;

        let mut truth = Vec::with_capacity(TOTAL);
        for k in 0..HALF {
            let t = k as f64 * dt;
            truth.push([radius * t.sin(), radius * (1.0 - t.cos()), wrap_angle(t)]);
        }
        for k in HALF..TOTAL {
            let t = (k - HALF) as f64 * dt;
            truth.push([radius * t.sin(), -radius * (1.0 - t.cos()), wrap_angle(-t)]);
        }

        let yaw_drift = 0.00004;
        let mut odom = Vec::with_capacity(TOTAL);
        let mut edges = Vec::with_capacity(TOTAL + 4);
        odom.push(truth[0]);
        for k in 0..(TOTAL - 1) {
            let (dx, dy, dyaw) = relative_pose(truth[k], truth[k + 1]);
            let meas_yaw = wrap_angle(dyaw + yaw_drift);
            odom.push(chain_pose(odom[k], dx, dy, meas_yaw));
            edges.push(Edge {
                from: k,
                to: k + 1,
                dx,
                dy,
                dyaw: meas_yaw,
                sigma_xy: 0.03,
                sigma_yaw: 0.01,
                is_loop: false,
            });
        }

        let loop_pairs = [(HALF, 0), (HALF + 1, 1), (TOTAL - 1, 0), (TOTAL - 2, HALF - 2)];
        let loop_start = edges.len();
        for (from, to) in loop_pairs {
            let (dx, dy, dyaw) = relative_pose(truth[from], truth[to]);
            edges.push(Edge {
                from,
                to,
                dx,
                dy,
                dyaw,
                sigma_xy: 0.05,
                sigma_yaw: 0.02,
                is_loop: true,
            });
        }

        let solved = solve(&odom, &edges, 25);
        assert!(solved.ok);
        assert_eq!(solved.nodes.len(), TOTAL);
        assert!(all_nodes_finite(&solved.nodes));
        assert!(solved.error_after < 0.1 * solved.error_before);
        for offset in 0..loop_pairs.len() {
            assert!(solved.used_loops[loop_start + offset]);
        }
        assert!(dist(solved.nodes[HALF], truth[HALF]) < 0.05);
    }

    #[test]
    fn bad_inputs_return_not_ok_without_panicking() {
        let empty = solve(&[], &[], 10);
        assert!(!empty.ok);
        assert!(empty.nodes.is_empty());

        let base = vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]];
        let valid_edge = Edge {
            from: 0,
            to: 1,
            dx: 1.0,
            dy: 0.0,
            dyaw: 0.0,
            sigma_xy: 0.1,
            sigma_yaw: 0.1,
            is_loop: false,
        };

        let bad_cases = vec![
            (
                vec![[f64::NAN, 0.0, 0.0], [1.0, 0.0, 0.0]],
                vec![valid_edge],
            ),
            (
                vec![[0.0, f64::INFINITY, 0.0], [1.0, 0.0, 0.0]],
                vec![valid_edge],
            ),
            (
                base.clone(),
                vec![Edge { to: 5, ..valid_edge }],
            ),
            (
                base.clone(),
                vec![Edge { from: 2, ..valid_edge }],
            ),
            (
                base.clone(),
                vec![Edge { sigma_xy: 0.0, ..valid_edge }],
            ),
            (
                base.clone(),
                vec![Edge { sigma_yaw: -0.1, ..valid_edge }],
            ),
            (
                base.clone(),
                vec![Edge { sigma_xy: 1.0e-200, ..valid_edge }],
            ),
            (
                base.clone(),
                vec![Edge { dx: f64::NAN, ..valid_edge }],
            ),
            (
                base.clone(),
                vec![Edge { dx: 10.0, ..valid_edge }],
            ),
        ];

        for (nodes, edges) in bad_cases {
            let res = solve(&nodes, &edges, 10);
            assert!(!res.ok);
            assert_eq!(res.nodes.len(), nodes.len());
            assert_eq!(res.used_loops.len(), edges.len());
            assert!(res.used_loops.iter().all(|&u| !u));
            for (got, orig) in res.nodes.iter().zip(&nodes) {
                for c in 0..3 {
                    assert_eq!(got[c].to_bits(), orig[c].to_bits());
                }
            }
        }
    }

    #[test]
    fn correct_point_moves_rigidly_and_handles_bad_indices() {
        let old = vec![[1.0, 0.0, 0.0], [0.0, 0.0, PI - 0.1]];
        let new = vec![[2.0, 3.0, FRAC_PI_2], [0.0, 0.0, -PI + 0.1]];

        let (nx, ny) = correct_point(3.0, 0.0, &old, &new, 0);
        assert!((nx - 2.0).abs() < 1.0e-12);
        assert!((ny - 5.0).abs() < 1.0e-12);

        let (wx, wy) = correct_point(1.0, 0.0, &old, &new, 1);
        let (sin_d, cos_d) = 0.2_f64.sin_cos();
        assert!((wx - cos_d).abs() < 1.0e-12);
        assert!((wy - sin_d).abs() < 1.0e-12);

        assert_eq!(correct_point(4.0, 5.0, &old, &new, 9), (4.0, 5.0));
        assert_eq!(correct_point(4.0, 5.0, &old, &new[..1], 0), (4.0, 5.0));
    }
}
