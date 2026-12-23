//! Puts one picture into the map, see `LocalSpatialMapper.updateFromVision` and `ObstacleMemory.floorSeen`.

use crate::math::{hypot, radians, round, within};
use crate::plan::{FREE, OCCUPIED, UNCERTAIN};

const HALF_STRIP_M: f32 = 0.125;
const SEEN_HEIGHT_M: f32 = 0.08;
const MIN_FLOOR_LINES: i32 = 3;
const FLOOR_LINES_MS: i64 = 3_000;
const FLOOR_CONFIDENCE: f32 = 0.8;
const MIN_CONFIDENCE_TO_BLOCK: f32 = 0.40;

/// What the vision says about one stretch of one direction.
pub struct Stretch {
    pub azimuth_deg: f32,
    pub from_m: f32,
    pub to_m: f32,
    /// 0 free, 1 something in this direction, 2 not known.
    pub state: u8,
    pub confidence: f32,
}

pub struct Picture<'a> {
    pub now_ms: i64,
    pub rover: (f32, f32),
    pub yaw_deg: f32,
    pub footprint_m: f32,
    pub stretches: &'a [Stretch],
    /// Ahead of the lens and to the left of it, of each place where the floor was seen.
    pub floor: &'a [f32],
    pub camera_ahead_m: f32,
    pub camera_height_m: f32,
    /// Cells with a measured obstacle in the picture before, and now.
    pub solid_before: &'a [i32],
    pub solid: &'a [i32],
    /// What is left of the confidence after the time since the last picture, if any passed.
    pub fade: Option<f32>,
}

pub struct Map {
    pub states: Vec<u8>,
    pub confidence: Vec<f32>,
    pub touched: Vec<u8>,
    pub floor_lines: Vec<i32>,
    pub floor_lines_ms: Vec<i64>,
    pub w: i32,
    pub h: i32,
    pub res: f32,
    pub min_confidence: f32,
}

/// Occupied, free and unknown cells, and the sum of the confidence of the first two.
pub struct Summary {
    pub occupied: i32,
    pub free: i32,
    pub uncertain: i32,
    pub confidence: f32,
}

impl Map {
    fn cell(&self, x: f32, y: f32) -> Option<usize> {
        let gx = (self.w / 2).wrapping_add(round(x / self.res));
        let gy = (self.h / 2).wrapping_add(round(y / self.res));
        (gx >= 0 && gy >= 0 && gx < self.w && gy < self.h).then(|| (gy * self.w + gx) as usize)
    }

    /// `LocalSpatialMap.updateCell`
    fn update(&mut self, at: usize, state: u8, confidence: f32) {
        let old = self.confidence[at];
        if self.states[at] == UNCERTAIN {
            self.states[at] = state;
            self.confidence[at] = within(confidence, 0.0, 1.0);
        } else if self.states[at] == state {
            self.confidence[at] = within(old + confidence * 0.25, 0.0, 1.0);
        } else if state == OCCUPIED {
            if confidence >= MIN_CONFIDENCE_TO_BLOCK {
                self.states[at] = OCCUPIED;
                self.confidence[at] = confidence;
            } else {
                self.confidence[at] = (old - confidence * 0.3).max(0.0);
                if self.confidence[at] < self.min_confidence {
                    self.states[at] = UNCERTAIN;
                }
            }
        } else if state == FREE {
            self.confidence[at] = (old - confidence * 0.25).max(0.0);
            if self.confidence[at] < self.min_confidence {
                self.states[at] = FREE;
                self.confidence[at] = confidence * 0.5;
            }
        } else {
            self.confidence[at] = within(old * 0.5 + confidence * 0.5, 0.0, 1.0);
        }
        self.touched[at] = 1;
    }

    /// Nothing when a stretch has no length; Kotlin then does it.
    pub fn add(&mut self, p: &Picture) -> Option<Summary> {
        let yaw = radians(p.yaw_deg as f64);
        let (cos, sin) = (yaw.cos() as f32, yaw.sin() as f32);
        let to_map = |x: f32, y: f32| (p.rover.0 + x * cos - y * sin, p.rover.1 + x * sin + y * cos);

        // Where the rover is, and all around it as far as its corners reach.
        if let Some(at) = self.cell(p.rover.0, p.rover.1) {
            self.update(at, FREE, 0.95);
        }
        let around = (p.footprint_m / self.res).ceil() as i32;
        for dx in -around..=around {
            for dy in -around..=around {
                let Some(at) = self.cell(p.rover.0 + dx as f32 * self.res, p.rover.1 + dy as f32 * self.res) else { continue };
                let x = (at as i32 % self.w - self.w / 2) as f32 * self.res;
                let y = (at as i32 / self.w - self.h / 2) as f32 * self.res;
                if hypot(x - p.rover.0, y - p.rover.1) <= p.footprint_m && self.states[at] != OCCUPIED {
                    self.update(at, FREE, 0.95);
                }
            }
        }

        let mut seen_in = vec![0u32; self.states.len()];
        let mut number = 0;
        for s in p.stretches {
            // Something in this direction, but not where: that makes the place unknown, never occupied.
            let state = if s.state == OCCUPIED { UNCERTAIN } else { s.state };
            number += 1;
            for at in self.strip(s, &to_map, &mut seen_in, number)? {
                if s.state == UNCERTAIN && self.states[at] == FREE {
                    continue;
                }
                self.update(at, state, s.confidence);
            }
        }
        self.mark_floor(p, &to_map, &mut seen_in, number);

        let mut is_solid = vec![false; self.states.len()];
        for &at in p.solid {
            *is_solid.get_mut(at as usize)? = true;
        }
        for &at in p.solid_before {
            let at = at as usize;
            if !*is_solid.get(at)? && self.states[at] == OCCUPIED {
                self.states[at] = UNCERTAIN;
                self.confidence[at] = 0.0;
            }
        }
        for &at in p.solid {
            self.update(at as usize, OCCUPIED, 0.9);
        }

        if let Some(fade) = p.fade {
            for (state, confidence) in self.states.iter_mut().zip(&mut self.confidence) {
                if *state != UNCERTAIN {
                    *confidence *= fade;
                    if *confidence < self.min_confidence {
                        *state = UNCERTAIN;
                        *confidence = 0.0;
                    }
                }
            }
        }
        Some(self.summary())
    }

    /// The cells along the middle of a direction, every one once.
    fn strip(&self, s: &Stretch, to_map: &impl Fn(f32, f32) -> (f32, f32), seen_in: &mut [u32], number: u32) -> Option<Vec<usize>> {
        let azimuth = radians(s.azimuth_deg as f64);
        let (cos, sin) = (azimuth.cos(), azimuth.sin());
        let side_steps = (HALF_STRIP_M / self.res) as i32;
        let steps = ((s.to_m - s.from_m) / (self.res / 2.0)).ceil() as i32;
        if steps < 1 {
            return None;
        }
        let mut cells = Vec::new();
        for i in 0..=steps {
            let r = (s.from_m + (s.to_m - s.from_m) * i as f32 / steps as f32) as f64;
            for side in -side_steps..=side_steps {
                let across = (side as f32 * self.res) as f64;
                let (x, y) = to_map((r * cos - across * sin) as f32, (r * sin + across * cos) as f32);
                if let Some(at) = self.cell(x, y) {
                    if seen_in[at] != number {
                        seen_in[at] = number;
                        cells.push(at);
                    }
                }
            }
        }
        Some(cells)
    }

    /// The floor was seen: nothing stands under the last, low part of the lines of sight.
    fn mark_floor(&mut self, p: &Picture, to_map: &impl Fn(f32, f32) -> (f32, f32), seen_in: &mut [u32], mut number: u32) {
        if p.floor.is_empty() || p.camera_height_m <= 0.0 {
            return;
        }
        let low = (SEEN_HEIGHT_M / p.camera_height_m).min(1.0);
        let mut touched = vec![false; self.states.len()];
        for f in p.floor.chunks_exact(2) {
            let (ahead, left) = (f[0], f[1]);
            let steps = ((ahead * low / (self.res / 2.0)).ceil() as i32).max(1);
            number += 1;
            for i in 0..=steps {
                let part = 1.0 - low * i as f32 / steps as f32;
                let (x, y) = to_map(p.camera_ahead_m + ahead * part, left * part);
                let Some(at) = self.cell(x, y) else { continue };
                if seen_in[at] == number {
                    continue;
                }
                seen_in[at] = number;
                touched[at] = true;
                if p.now_ms - self.floor_lines_ms[at] > FLOOR_LINES_MS {
                    self.floor_lines[at] = 0;
                }
                self.floor_lines[at] += 1;
                self.floor_lines_ms[at] = p.now_ms;
            }
        }
        for at in 0..touched.len() {
            if touched[at] && self.floor_lines[at] >= MIN_FLOOR_LINES {
                self.update(at, FREE, FLOOR_CONFIDENCE);
            }
        }
    }

    /// `LocalSpatialMap.getSummary`: added up column by column, because the order changes the last digits.
    fn summary(&self) -> Summary {
        let mut s = Summary { occupied: 0, free: 0, uncertain: 0, confidence: 0.0 };
        for x in 0..self.w {
            for y in 0..self.h {
                let at = (y * self.w + x) as usize;
                match self.states[at] {
                    OCCUPIED => s.occupied += 1,
                    FREE => s.free += 1,
                    _ => {
                        s.uncertain += 1;
                        continue;
                    }
                }
                s.confidence += self.confidence[at];
            }
        }
        s
    }
}

/// How many lines of sight to the floor went through each remembered place, then to the left and to the right of it:
/// through is nearer than `near_m`, beside is `side_m.0` to `side_m.1` away. Three numbers for every place.
pub fn seen_through(places: &[f32], floor: &[f32], rover: (f32, f32), yaw_deg: f32, camera_ahead_m: f32, cell_m: f32, near_m: f32, side_m: (f32, f32)) -> Vec<i32> {
    let a = radians(yaw_deg as f64);
    let (cos, sin) = (a.cos(), a.sin());
    places
        .chunks_exact(2)
        .flat_map(|c| {
            let (dx, dy) = ((c[0] - rover.0) as f64, (c[1] - rover.1) as f64);
            let from_camera = (dx * cos + dy * sin) as f32 - camera_ahead_m;
            let left = (-dx * sin + dy * cos) as f32;
            let mut counts = [0; 3];
            if from_camera <= 0.0 {
                return counts;
            }
            for p in floor.chunks_exact(2).filter(|p| from_camera < p[0] - cell_m) {
                let beside = p[1] * from_camera / p[0] - left;
                if beside.abs() <= near_m {
                    counts[0] += 1;
                } else if beside.abs() >= side_m.0 && beside.abs() <= side_m.1 {
                    counts[if beside > 0.0 { 1 } else { 2 }] += 1;
                }
            }
            counts
        })
        .collect()
}
