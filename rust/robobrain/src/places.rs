//! What Kotlin calls to know a place again by its floor (`NativePlaces`), and to spread what was wrong over the way driven.

use crate::floor_match::{compare, Camera, Pose, View, OBSTACLE_BLOCKS};
use crate::jni::{answer, Env, Object};
use crate::pose_graph::{solve, Edge};

const PICTURE_NUMBERS: usize = 10;
const EDGE_NUMBERS: usize = 7;

/// w, h, fx, fy, height of the lens, pitch down (deg), lens ahead of the middle; then x, y, yaw (deg) of the rover.
fn view(luma: &[u8], n: &[f64], free_to: Vec<f32>) -> Option<View> {
    if !n.iter().all(|v| v.is_finite()) {
        return None;
    }
    let camera = Camera {
        width: n[0] as usize,
        height: n[1] as usize,
        fx: n[2] as f32,
        fy: n[3] as f32,
        height_m: n[4] as f32,
        pitch_deg: n[5] as f32,
        ahead_m: n[6] as f32,
    };
    let free_to: [f32; OBSTACLE_BLOCKS] = free_to.try_into().ok()?;
    View::from_luma(luma, &camera, Pose { x: n[7] as f32, y: n[8] as f32, yaw_deg: n[9] as f32 }, &free_to)
}

/// The floor of a picture seen from above, to be kept.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativePlaces_view0(
    env: Env, _this: Object, luma: Object, numbers: Object, free_to: Object,
) -> Object {
    answer(env, |java| {
        let n = java.doubles(numbers)?;
        if n.len() != PICTURE_NUMBERS {
            return None;
        }
        Some(java.new_bytes(&view(&java.bytes(luma)?, &n, java.floats(free_to)?)?.to_bytes()))
    })
}

/// How the pose of this picture has to be moved (x, y, yaw in deg) to lie on the known floor; score, second best, cells, contrast, 1 when sure.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativePlaces_match0(
    env: Env, _this: Object, known: Object, luma: Object, numbers: Object, free_to: Object,
) -> Object {
    answer(env, |java| {
        let n = java.doubles(numbers)?;
        if n.len() != PICTURE_NUMBERS + 2 {
            return None;
        }
        let known = View::from_bytes(&java.bytes(known)?)?;
        let now = view(&java.bytes(luma)?, &n[..PICTURE_NUMBERS], java.floats(free_to)?)?;
        let m = compare(&known, &now, n[PICTURE_NUMBERS] as f32, n[PICTURE_NUMBERS + 1] as f32);
        let sure = if m.sure { 1.0 } else { 0.0 };
        let floats = [m.dx, m.dy, m.dyaw, m.score, m.second];
        let mut out: Vec<f64> = floats.iter().map(|&v| v as f64).collect();
        out.extend([m.overlap_cells as f64, m.contrast as f64, sure]);
        Some(java.new_doubles(&out))
    })
}

/// `nodes`: x, y, yaw (rad); `edges`: from, to, x, y, yaw, how unsure in metres and rad (negative metres: a place known again).
/// Gives 1 when solved, then the nodes, then for every edge 1 when it is a loop that was believed.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativePlaces_spread0(env: Env, _this: Object, nodes: Object, edges: Object) -> Object {
    answer(env, |java| {
        let (nodes, edges) = (java.doubles(nodes)?, java.doubles(edges)?);
        if nodes.len() % 3 != 0 || edges.len() % EDGE_NUMBERS != 0 || !edges.iter().all(|v| v.is_finite()) {
            return None;
        }
        let nodes: Vec<[f64; 3]> = nodes.chunks_exact(3).map(|n| [n[0], n[1], n[2]]).collect();
        let edges: Vec<Edge> = edges
            .chunks_exact(EDGE_NUMBERS)
            .map(|e| Edge {
                from: e[0] as usize,
                to: e[1] as usize,
                dx: e[2],
                dy: e[3],
                dyaw: e[4],
                sigma_xy: e[5].abs(),
                sigma_yaw: e[6],
                is_loop: e[5] < 0.0,
            })
            .collect();
        let solved = solve(&nodes, &edges, MAX_ITERATIONS);
        let mut out = vec![if solved.ok { 1.0 } else { 0.0 }];
        out.extend(solved.nodes.iter().flatten());
        out.extend(solved.used_loops.iter().map(|&used| if used { 1.0 } else { 0.0 }));
        Some(java.new_doubles(&out))
    })
}

const MAX_ITERATIONS: usize = 30;
