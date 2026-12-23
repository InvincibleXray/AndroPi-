//! Tries out the directions of the next decimetres in the map, see `WayChooser`.

use crate::math::{hypot, radians, remainder, round, within};
use crate::plan::{Grid, FREE, UNCERTAIN};
use std::f64::consts::PI;

const DIRECTIONS: i32 = 72;
const AHEAD_M: f32 = 0.30;
const TRY_M: f32 = 0.40;
const MIN_TRY_M: f32 = 0.15;
const FRONT_TRY_M: f32 = 0.15;
const DS_M: f32 = 0.03;
const EDGE_M: f32 = 0.03;
const CURVE_RADIUS_M: f32 = 0.15;
const FACING_RAD: f32 = 0.30;
const TURN_COST: f32 = 0.3;
const CLOSE_COST: f32 = 0.6;
const SPOT_COST: f32 = 0.35;
const CHANGE_COST: f32 = 0.5;

pub struct Try<'a> {
    pub grid: Grid<'a>,
    /// x, y of everything the rover must not touch.
    pub solid: &'a [f32],
    /// x, y of the path.
    pub path: &'a [f32],
    pub closed: Vec<f32>,
    pub rover: (f32, f32),
    pub yaw: f32,
    pub clearance_m: f32,
    pub half_width_m: f32,
    pub may_drive: bool,
    pub last_heading: Option<f32>,
}

pub struct Found {
    /// The rover faces the way with room ahead: nothing to choose, nothing to remember.
    pub is_facing: bool,
    /// The direction faced now counts as closed from here on.
    pub closes_yaw: bool,
    pub choice: Option<(f32, bool)>,
}

fn turn(to: f32, from: f32) -> f32 {
    remainder((to - from) as f64, 2.0 * PI) as f32
}

fn cos(a: f32) -> f32 {
    (a as f64).cos() as f32
}

fn sin(a: f32) -> f32 {
    (a as f64).sin() as f32
}

impl Try<'_> {
    pub fn choose(mut self) -> Found {
        let step = radians(5.0) as f32;
        let max_curve = radians(50.0) as f32;
        let min_spot = radians(12.0) as f32;
        let closed_within = radians(20.0) as f32;
        let (px, py) = self.rover;
        let yaw = self.yaw;
        let (wx, wy) = self.point_along();
        let bearing = ((wy - py) as f64).atan2((wx - px) as f64) as f32;
        let end = &self.path[self.path.len() - 2..];
        let reach = within(hypot(end[0] - px, end[1] - py) + 0.05, MIN_TRY_M, TRY_M);
        let near: Vec<(f32, f32)> = self.solid.chunks_exact(2).map(|p| (p[0], p[1])).filter(|p| hypot(p.0 - px, p.1 - py) < reach + self.clearance_m).collect();

        let mut closes_yaw = false;
        if !self.may_drive {
            if turn(bearing, yaw).abs() < FACING_RAD && self.room(yaw, yaw, reach, &near).is_some() {
                return Found { is_facing: true, closes_yaw, choice: None };
            }
            closes_yaw = !self.closed.iter().any(|&c| turn(c, yaw).abs() < closed_within / 2.0);
            if closes_yaw {
                self.closed.push(yaw);
            }
        }

        let mut best = None;
        let mut best_cost = f32::MAX;
        for k in -DIRECTIONS / 2..DIRECTIONS / 2 {
            let heading = turn(bearing + k as f32 * step, 0.0);
            let to_turn = turn(heading, yaw);
            if self.closed.iter().any(|&c| turn(c, heading).abs() < closed_within) {
                continue;
            }
            let curve = if self.may_drive && to_turn.abs() <= max_curve { self.room(yaw, heading, reach, &near) } else { None };
            let drive = curve.is_some();
            let Some(clear) = curve.or_else(|| self.room(heading, heading, reach, &near)) else { continue };
            if !drive && to_turn.abs() < min_spot {
                continue;
            }
            let close = (self.clearance_m - clear) / self.clearance_m;
            let mut cost = (k as f32 * step).abs() + TURN_COST * to_turn.abs() + CLOSE_COST * if close < 0.0 { 0.0 } else { close };
            let is_chosen = self.last_heading.map(|l| turn(l, heading).abs() <= step * 1.5);
            if is_chosen == Some(false) {
                cost += CHANGE_COST;
            }
            if !drive && is_chosen != Some(true) {
                cost += SPOT_COST;
            }
            if cost < best_cost {
                best_cost = cost;
                best = Some((heading, drive));
            }
        }
        Found { is_facing: false, closes_yaw, choice: best }
    }

    /// Nearest distance to a thing on the curve from `yaw` into `heading` and on, or nothing when it is not free.
    fn room(&self, yaw: f32, heading: f32, reach: f32, near: &[(f32, f32)]) -> Option<f32> {
        let (mut x, mut y) = self.rover;
        let mut h = yaw;
        let mut room = f32::MAX;
        let mut s = 0.0f32;
        while s < reach {
            h += within(turn(heading, h), -DS_M / CURVE_RADIUS_M, DS_M / CURVE_RADIUS_M);
            x += DS_M * cos(h);
            y += DS_M * sin(h);
            s += DS_M;
            room = room.min(self.room_at(x, y, near)?);
            if s <= FRONT_TRY_M && !self.is_free(x + self.half_width_m * cos(h), y + self.half_width_m * sin(h)) {
                return None;
            }
        }
        Some(room)
    }

    fn room_at(&self, x: f32, y: f32, near: &[(f32, f32)]) -> Option<f32> {
        if !self.is_free(x, y) {
            return None;
        }
        let mut room = f32::MAX;
        for &(ox, oy) in near {
            let then = hypot(ox - x, oy - y);
            if then < self.half_width_m && then < hypot(ox - self.rover.0, oy - self.rover.1) - 0.002 {
                return None;
            }
            room = room.min(then);
        }
        Some(room)
    }

    fn state(&self, x: f32, y: f32) -> Option<u8> {
        let g = &self.grid;
        let gx = round(x / g.res).wrapping_add(g.w / 2);
        let gy = round(y / g.res).wrapping_add(g.h / 2);
        g.inside(gx, gy).then(|| g.states[g.idx(gx, gy)])
    }

    /// On a free cell, or so near to the edge of one that the rover cannot tell.
    fn is_free(&self, x: f32, y: f32) -> bool {
        match self.state(x, y) {
            Some(FREE) => true,
            Some(UNCERTAIN) => [(x + EDGE_M, y), (x - EDGE_M, y), (x, y + EDGE_M), (x, y - EDGE_M)].iter().any(|p| self.state(p.0, p.1) == Some(FREE)),
            _ => false,
        }
    }

    /// The point of the path a little further on than the place of it nearest to the rover.
    fn point_along(&self) -> (f32, f32) {
        let p: Vec<(f32, f32)> = self.path.chunks_exact(2).map(|c| (c[0], c[1])).collect();
        if p.len() == 1 {
            return p[0];
        }
        let (px, py) = self.rover;
        let (mut segment, mut at, mut nearest) = (0, 0.0f32, f32::MAX);
        for i in 0..p.len() - 1 {
            let (dx, dy) = (p[i + 1].0 - p[i].0, p[i + 1].1 - p[i].1);
            let l2 = dx * dx + dy * dy;
            let t = if l2 == 0.0 { 0.0 } else { within(((px - p[i].0) * dx + (py - p[i].1) * dy) / l2, 0.0, 1.0) };
            let d = hypot(p[i].0 + t * dx - px, p[i].1 + t * dy - py);
            if d < nearest {
                (nearest, segment, at) = (d, i, t);
            }
        }
        let mut left = AHEAD_M;
        loop {
            let (a, b) = (p[segment], p[segment + 1]);
            let length = hypot(b.0 - a.0, b.1 - a.1);
            let rest = length * (1.0 - at);
            if rest >= left || segment == p.len() - 2 {
                let t = if length == 0.0 { 1.0 } else { (at + left / length).min(1.0) };
                return (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
            }
            left -= rest;
            segment += 1;
            at = 0.0;
        }
    }
}
