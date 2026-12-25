//! Finds the way through the map, see `AStarGridPlanner`. It only proposes: `PathValidator`, the
//! arbiter and the safety gate check every way and every command in Kotlin.

use crate::math::{degrees, hypot, remainder, round, JavaQueue};

pub const FREE: u8 = 0;
pub const OCCUPIED: u8 = 1;
pub const UNCERTAIN: u8 = 2;

const DX: [i32; 8] = [0, 0, 1, -1, 1, 1, -1, -1];
const DY: [i32; 8] = [1, -1, 0, 0, 1, -1, 1, -1];
const MOVE_COSTS: [f32; 8] = [1.0, 1.0, 1.0, 1.0, 1.4142, 1.4142, 1.4142, 1.4142];
const HALF_TURN_COST_M: f64 = 1.0;
const SAME_END_M: f32 = 0.35;
const CHANGE_COST_M: f32 = 0.4;
const MIN_PROGRESS_M: f64 = 0.25;
const WAY_OUT_M: f32 = 0.30;
/// See `LocalSpatialMap.SPARE_M` and `NEAR_COST`.
const SPARE_M: f32 = 0.15;
const NEAR_COST: f32 = 2.0;

/// How the search ended; the same numbers stand in `NativeBrain`.
pub const FOUND: i32 = 0;
pub const GOAL_OUTSIDE: i32 = 1;
pub const GOAL_ON_OBSTACLE: i32 = 2;
pub const GOAL_NEAR_OBSTACLE: i32 = 3;
pub const GOAL_WALLED_OFF: i32 = 4;
pub const NO_WAY: i32 = 5;
pub const TOO_LONG: i32 = 6;
pub const WAITING: i32 = 7;

/// The cells of the map, x + y * w.
pub struct Grid<'a> {
    pub states: &'a [u8],
    pub w: i32,
    pub h: i32,
    pub res: f32,
}

impl Grid<'_> {
    #[inline]
    pub fn inside(&self, x: i32, y: i32) -> bool {
        x >= 0 && y >= 0 && x < self.w && y < self.h
    }

    #[inline]
    pub fn idx(&self, x: i32, y: i32) -> usize {
        (y * self.w + x) as usize
    }

    #[inline]
    fn x_m(&self, gx: i32) -> f32 {
        (gx - self.w / 2) as f32 * self.res
    }

    #[inline]
    fn y_m(&self, gy: i32) -> f32 {
        (gy - self.h / 2) as f32 * self.res
    }

    fn cell_of(&self, x: f32, y: f32) -> (i32, i32) {
        (round(x / self.res + self.w as f32 / 2.0), round(y / self.res + self.h as f32 / 2.0))
    }
}

pub struct Task<'a> {
    pub grid: Grid<'a>,
    /// x, y, x, y ...; the first `measured` of them were measured in this run.
    pub points: &'a [f32],
    /// `LocalSpatialMap.guessedPoints`: they refuse no way, ways only keep off them.
    pub guesses: &'a [f32],
    pub measured: usize,
    pub rover: (f32, f32),
    pub yaw_deg: f32,
    pub goal: (f32, f32),
    pub tolerance_m: f32,
    pub inflation_cells: i32,
    pub clearance_m: f32,
    pub max_iterations: i32,
    pub last_end: Option<(f32, f32)>,
}

pub struct Answer {
    pub code: i32,
    pub expanded: i32,
    pub way: Vec<(i32, i32)>,
}

impl Answer {
    fn failed(code: i32, expanded: i32) -> Self {
        Answer { code, expanded, way: Vec::new() }
    }
}

impl Task<'_> {
    /// `LocalSpatialMap.obstacleMask`, and unknown cells when they count as blocked.
    fn blocked(&self, uncertain_too: bool) -> Vec<bool> {
        let g = &self.grid;
        let mut mask = vec![false; g.states.len()];
        let mut measured = vec![false; g.states.len()];
        let clearance = self.clearance_m;
        let reach = (clearance / g.res).ceil() as i32 + 1;
        for (i, p) in self.points.chunks_exact(2).enumerate() {
            let (x, y) = (p[0], p[1]);
            let px = round(x / g.res).wrapping_add(g.w / 2);
            let py = round(y / g.res).wrapping_add(g.h / 2);
            let rover_m = hypot(x - self.rover.0, y - self.rover.1);
            for gx in (px - reach).max(0)..=(px + reach).min(g.w - 1) {
                for gy in (py - reach).max(0)..=(py + reach).min(g.h - 1) {
                    let at = g.idx(gx, gy);
                    if gx == px && gy == py && i < self.measured {
                        measured[at] = true;
                    }
                    let (cx, cy) = (g.x_m(gx), g.y_m(gy));
                    let away = hypot(cx - x, cy - y);
                    if away > clearance {
                        continue;
                    }
                    let way_out = rover_m < clearance && away >= rover_m && hypot(cx - self.rover.0, cy - self.rover.1) <= WAY_OUT_M;
                    if !way_out {
                        mask[at] = true;
                    }
                }
            }
        }
        let n = self.inflation_cells;
        for gy in 0..g.h {
            for gx in 0..g.w {
                let at = g.idx(gx, gy);
                if uncertain_too && g.states[at] == UNCERTAIN {
                    mask[at] = true;
                }
                if g.states[at] != OCCUPIED {
                    continue;
                }
                mask[at] = true;
                if measured[at] {
                    continue;
                }
                for ix in -n..=n {
                    for iy in -n..=n {
                        if ix * ix + iy * iy <= n * n && g.inside(gx + ix, gy + iy) {
                            mask[g.idx(gx + ix, gy + iy)] = true;
                        }
                    }
                }
            }
        }
        mask
    }

    /// `LocalSpatialMap.nearCosts`.
    fn near_costs(&self) -> Vec<f32> {
        let g = &self.grid;
        let mut costs = vec![0f32; g.states.len()];
        let mut measured = vec![false; g.states.len()];
        let near = |costs: &mut Vec<f32>, at: usize, spare: f32| {
            let cost = NEAR_COST * (1.0 - spare.max(0.0) / SPARE_M);
            if cost > costs[at] {
                costs[at] = cost;
            }
        };
        let reach = ((self.clearance_m + SPARE_M) / g.res).ceil() as i32 + 1;
        for (i, p) in self.points.chunks_exact(2).chain(self.guesses.chunks_exact(2)).enumerate() {
            let (x, y) = (p[0], p[1]);
            let px = round(x / g.res).wrapping_add(g.w / 2);
            let py = round(y / g.res).wrapping_add(g.h / 2);
            for gx in (px - reach).max(0)..=(px + reach).min(g.w - 1) {
                for gy in (py - reach).max(0)..=(py + reach).min(g.h - 1) {
                    let at = g.idx(gx, gy);
                    if gx == px && gy == py && i < self.measured {
                        measured[at] = true;
                    }
                    near(&mut costs, at, hypot(g.x_m(gx) - x, g.y_m(gy) - y) - self.clearance_m);
                }
            }
        }
        let n = self.inflation_cells + (SPARE_M / g.res).ceil() as i32;
        for gy in 0..g.h {
            for gx in 0..g.w {
                let at = g.idx(gx, gy);
                if g.states[at] != OCCUPIED || measured[at] {
                    continue;
                }
                for ix in -n..=n {
                    for iy in -n..=n {
                        if g.inside(gx + ix, gy + iy) {
                            let spare = (hypot(ix as f32, iy as f32) - self.inflation_cells as f32) * g.res;
                            near(&mut costs, g.idx(gx + ix, gy + iy), spare);
                        }
                    }
                }
            }
        }
        costs
    }

    fn start(&self) -> (i32, i32) {
        let (x, y) = self.grid.cell_of(self.rover.0, self.rover.1);
        (x.clamp(0, self.grid.w - 1), y.clamp(0, self.grid.h - 1))
    }

    /// The cell that is not blocked nearest to the goal, among those from which it counts as reached.
    fn cell_at_goal(&self, blocked: &[bool]) -> Option<(i32, i32)> {
        let g = &self.grid;
        let (gx, gy) = g.cell_of(self.goal.0, self.goal.1);
        if !blocked[g.idx(gx, gy)] {
            return Some((gx, gy));
        }
        let near = self.tolerance_m - g.res / 2.0;
        let reach = (near / g.res) as i32 + 1;
        let mut best = None;
        let mut best_m = near;
        for x in gx - reach..=gx + reach {
            for y in gy - reach..=gy + reach {
                if !g.inside(x, y) || blocked[g.idx(x, y)] {
                    continue;
                }
                let d = hypot(g.x_m(x) - self.goal.0, g.y_m(y) - self.goal.1);
                if d <= best_m {
                    best_m = d;
                    best = Some((x, y));
                }
            }
        }
        best
    }

    /// The whole way to the goal over cells seen free.
    pub fn to_goal(&self) -> Answer {
        let g = &self.grid;
        let (gx, gy) = g.cell_of(self.goal.0, self.goal.1);
        if !g.inside(gx, gy) {
            return Answer::failed(GOAL_OUTSIDE, 0);
        }
        let blocked = self.blocked(true);
        let Some(end) = self.cell_at_goal(&blocked) else {
            return Answer::failed(GOAL_NEAR_OBSTACLE, 0);
        };
        let near = self.near_costs();
        let (way, iterations) = self.a_star(&blocked, &near, self.start(), end);
        match way {
            Some(way) => Answer { code: FOUND, expanded: iterations, way: self.smooth(&way, &blocked, &near) },
            None => Answer::failed(if iterations >= self.max_iterations { TOO_LONG } else { NO_WAY }, iterations),
        }
    }

    fn a_star(&self, blocked: &[bool], near: &[f32], start: (i32, i32), goal: (i32, i32)) -> (Option<Vec<(i32, i32)>>, i32) {
        #[derive(Clone, Copy)]
        struct Node {
            x: i32,
            y: i32,
            g: f32,
            f: f32,
            parent: usize,
        }
        let g = &self.grid;
        let guess = |x: i32, y: i32| ((x - goal.0) as f64).hypot((y - goal.1) as f64) as f32 * 1.001;
        let mut open = JavaQueue::new(|a: &(f32, f32, usize), b: &(f32, f32, usize)| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        let mut nodes = vec![Node { x: start.0, y: start.1, g: 0.0, f: guess(start.0, start.1), parent: usize::MAX }];
        let mut closed = vec![false; g.states.len()];
        let mut costs = vec![f32::MAX; g.states.len()];
        open.add((nodes[0].f, 0.0, 0));
        costs[g.idx(start.0, start.1)] = 0.0;
        let mut iterations = 0;
        while iterations < self.max_iterations {
            let Some((_, _, number)) = open.poll() else { break };
            iterations += 1;
            let current = nodes[number];
            if (current.x, current.y) == goal {
                let mut way = Vec::new();
                let mut at = number;
                while at != usize::MAX {
                    way.push((nodes[at].x, nodes[at].y));
                    at = nodes[at].parent;
                }
                way.reverse();
                return (Some(way), iterations);
            }
            let here = g.idx(current.x, current.y);
            if closed[here] {
                continue;
            }
            closed[here] = true;
            for i in 0..8 {
                let (nx, ny) = (current.x + DX[i], current.y + DY[i]);
                if !g.inside(nx, ny) {
                    continue;
                }
                let next = g.idx(nx, ny);
                if closed[next] || (blocked[next] && (nx, ny) != start) {
                    continue;
                }
                // No corners cut.
                if i >= 4 && (blocked[g.idx(nx, current.y)] || blocked[g.idx(current.x, ny)]) {
                    continue;
                }
                let cost = current.g + MOVE_COSTS[i] * (1.0 + near[next]);
                if cost < costs[next] {
                    costs[next] = cost;
                    let f = cost + guess(nx, ny);
                    nodes.push(Node { x: nx, y: ny, g: cost, f, parent: number });
                    open.add((f, cost, nodes.len() - 1));
                }
            }
        }
        (None, iterations)
    }

    /// Way still to go from every cell around the known obstacles. Only to judge, never driven.
    fn distances_to(&self, goal: (i32, i32), blocked: &[bool], start: (i32, i32)) -> Vec<f64> {
        let g = &self.grid;
        let mut dist = vec![f64::MAX; g.states.len()];
        let is_blocked = |x: i32, y: i32| blocked[g.idx(x, y)] && (x, y) != start;
        let mut queue = JavaQueue::new(|a: &(f64, i32, i32), b: &(f64, i32, i32)| a.0.total_cmp(&b.0));
        dist[g.idx(goal.0, goal.1)] = 0.0;
        queue.add((0.0, goal.0, goal.1));
        while let Some((d, cx, cy)) = queue.poll() {
            if d > dist[g.idx(cx, cy)] {
                continue;
            }
            for i in 0..8 {
                let (nx, ny) = (cx + DX[i], cy + DY[i]);
                if !g.inside(nx, ny) || is_blocked(nx, ny) || (i >= 4 && (is_blocked(nx, cy) || is_blocked(cx, ny))) {
                    continue;
                }
                let next = d + if i >= 4 { 1.414 } else { 1.0 };
                if next < dist[g.idx(nx, ny)] {
                    dist[g.idx(nx, ny)] = next;
                    queue.add((next, nx, ny));
                }
            }
        }
        dist
    }

    /// As far towards the goal as cells were seen free, when only unknown ones lie in between.
    pub fn towards_goal(&self) -> Answer {
        let g = &self.grid;
        let start = self.start();
        let goal = g.cell_of(self.goal.0, self.goal.1);
        if !g.inside(goal.0, goal.1) {
            return Answer::failed(GOAL_OUTSIDE, 0);
        }
        if g.states[g.idx(goal.0, goal.1)] == OCCUPIED {
            return Answer::failed(GOAL_ON_OBSTACLE, 0);
        }
        let known = self.blocked(false);
        let end = self.cell_at_goal(&known);
        let to_go = self.distances_to(end.unwrap_or(goal), &known, start);
        let first = g.idx(start.0, start.1);
        if to_go[first] == f64::MAX {
            return Answer::failed(if end.is_none() { GOAL_NEAR_OBSTACLE } else { GOAL_WALLED_OFF }, 0);
        }

        let strict = self.blocked(true);
        let mut parent = vec![usize::MAX; g.states.len()];
        let mut visited = vec![false; g.states.len()];
        let mut queue = std::collections::VecDeque::from([first]);
        visited[first] = true;
        let mut best = first;
        let mut best_d = to_go[first];
        let res = g.res as f64;
        let turn_cost = |x: i32, y: i32| {
            let bearing = degrees(((y - start.1) as f64).atan2((x - start.0) as f64));
            remainder(bearing - self.yaw_deg as f64, 360.0).abs() / 180.0 * HALF_TURN_COST_M / res
        };
        let mut expanded = 0;
        while let Some(cur) = queue.pop_front() {
            expanded += 1;
            let (cx, cy) = (cur as i32 % g.w, cur as i32 / g.w);
            for i in 0..8 {
                let (nx, ny) = (cx + DX[i], cy + DY[i]);
                if !g.inside(nx, ny) {
                    continue;
                }
                let next = g.idx(nx, ny);
                if visited[next] || strict[next] || g.states[next] != FREE {
                    continue;
                }
                if i >= 4 && (strict[g.idx(nx, cy)] || strict[g.idx(cx, ny)]) {
                    continue;
                }
                visited[next] = true;
                parent[next] = cur;
                queue.push_back(next);
                if to_go[first] - to_go[next] < MIN_PROGRESS_M / res {
                    continue;
                }
                let elsewhere = self.last_end.is_some_and(|(x, y)| hypot(g.x_m(nx) - x, g.y_m(ny) - y) > SAME_END_M);
                let change = if elsewhere { CHANGE_COST_M / g.res } else { 0.0 };
                let d = to_go[next] + turn_cost(nx, ny) + change as f64;
                if best == first || d < best_d - 1e-6 {
                    best_d = d;
                    best = next;
                }
            }
        }
        if best == first {
            return Answer::failed(if end.is_none() { GOAL_NEAR_OBSTACLE } else { WAITING }, expanded);
        }
        // The end is chosen; the way there keeps off things where it can.
        let near = self.near_costs();
        let way = self.a_star(&strict, &near, start, (best as i32 % g.w, best as i32 / g.w)).0.unwrap_or_else(|| {
            let mut way = Vec::new();
            let mut at = best;
            while at != usize::MAX {
                way.push((at as i32 % g.w, at as i32 / g.w));
                at = parent[at];
            }
            way.reverse();
            way
        });
        Answer { code: FOUND, expanded, way: self.smooth(&way, &strict, &near) }
    }

    /// Leaves out the points between which the line is clear.
    fn smooth(&self, way: &[(i32, i32)], blocked: &[bool], near: &[f32]) -> Vec<(i32, i32)> {
        if way.len() <= 2 {
            return way.to_vec();
        }
        let mut out = vec![way[0]];
        let mut at = 0;
        while at < way.len() - 1 {
            let next = (at + 2..way.len())
                .rev()
                .find(|&c| {
                    let nearest = way[at..=c].iter().map(|&(x, y)| near[self.grid.idx(x, y)]).fold(0.0, f32::max);
                    self.sees(way[at], way[c], blocked, near, nearest)
                })
                .unwrap_or(at + 1);
            out.push(way[next]);
            at = next;
        }
        out
    }

    fn sees(&self, a: (i32, i32), b: (i32, i32), blocked: &[bool], near: &[f32], nearest: f32) -> bool {
        let g = &self.grid;
        let place = |c: (i32, i32)| ((c.0 as f32 - g.w as f32 / 2.0) * g.res, (c.1 as f32 - g.h as f32 / 2.0) * g.res);
        let ((x1, y1), (x2, y2)) = (place(a), place(b));
        let steps = ((hypot(x2 - x1, y2 - y1) / (g.res * 0.5)) as i32).max(2);
        (1..steps).all(|s| {
            let t = s as f32 / steps as f32;
            let (gx, gy) = g.cell_of(x1 + (x2 - x1) * t, y1 + (y2 - y1) * t);
            g.inside(gx, gy) && !blocked[g.idx(gx, gy)] && near[g.idx(gx, gy)] <= nearest
        })
    }
}
