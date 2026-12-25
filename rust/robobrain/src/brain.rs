//! The functions Kotlin calls for the way, the map and the place of the rover (`NativeBrain`). The numbers
//! come in the order in which `NativeBrain` puts them; a value that is not a number, a wrong size or a
//! panic gives `null`, and Kotlin does the work itself.

use crate::jni::{answer, Env, Java, Object};
use crate::locate::{best_keyframe, floor_step, landmarks, next_pose, tilt_error, Frame, Imu, Landmark, Seen};
use crate::map::{seen_through, Map, Picture, Stretch};
use crate::plan::{Grid, Task};
use crate::ways::Try;

fn finite(v: Vec<f32>) -> Option<Vec<f32>> {
    v.iter().all(|x| x.is_finite()).then_some(v)
}

/// The numbers of one call, taken one after the other.
struct Numbers(std::vec::IntoIter<f64>);

impl Numbers {
    fn of(java: &Java, array: Object, count: usize) -> Option<Self> {
        let v = java.doubles(array)?;
        (v.len() == count && v.iter().all(|x| x.is_finite())).then(|| Numbers(v.into_iter()))
    }

    fn f64(&mut self) -> f64 {
        self.0.next().unwrap()
    }

    fn f32(&mut self) -> f32 {
        self.f64() as f32
    }

    fn i32(&mut self) -> i32 {
        self.f64() as i32
    }

    fn flag(&mut self) -> bool {
        self.f64() != 0.0
    }

    /// Two places: x, y.
    fn pair(&mut self) -> (f32, f32) {
        (self.f32(), self.f32())
    }

    fn if_set<T>(&mut self, take: impl FnOnce(&mut Self) -> T) -> Option<T> {
        let is_set = self.flag();
        let value = take(self);
        is_set.then_some(value)
    }
}

fn grid<'a>(states: &'a [u8], n: &mut Numbers) -> Option<Grid<'a>> {
    let g = Grid { states, w: n.i32(), h: n.i32(), res: n.f32() };
    (g.w > 0 && g.h > 0 && g.w <= 4096 && g.h <= 4096 && states.len() == (g.w * g.h) as usize && states.iter().all(|&s| s <= 2) && g.res > 0.0).then_some(g)
}

/// code, cells looked at, then x, y of each cell of the way.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeBrain_plan0(
    env: Env, _this: Object, partly: u8, states: Object, points: Object, guesses: Object, numbers: Object,
) -> Object {
    answer(env, |java| {
        let states = java.bytes(states)?;
        let points = finite(java.floats(points)?)?;
        let guesses = finite(java.floats(guesses)?)?;
        let mut n = Numbers::of(java, numbers, 16)?;
        let task = Task {
            grid: grid(&states, &mut n)?,
            points: &points,
            guesses: &guesses,
            measured: n.i32() as usize,
            rover: n.pair(),
            yaw_deg: n.f32(),
            goal: n.pair(),
            tolerance_m: n.f32(),
            inflation_cells: n.i32(),
            clearance_m: n.f32(),
            max_iterations: n.i32(),
            last_end: n.if_set(Numbers::pair),
        };
        let a = if partly != 0 { task.towards_goal() } else { task.to_goal() };
        let mut out = vec![a.code as f64, a.expanded as f64];
        out.extend(a.way.iter().flat_map(|&(x, y)| [x as f64, y as f64]));
        Some(java.new_doubles(&out))
    })
}

/// 1 when the rover already faces the way, 1 when this direction is closed now, 1 when one was found, that direction, 1 to drive.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeBrain_choose0(
    env: Env, _this: Object, states: Object, solid: Object, path: Object, closed: Object, numbers: Object,
) -> Object {
    answer(env, |java| {
        let states = java.bytes(states)?;
        let (solid, path) = (finite(java.floats(solid)?)?, finite(java.floats(path)?)?);
        let mut n = Numbers::of(java, numbers, 11)?;
        if path.len() < 2 {
            return None;
        }
        let found = Try {
            grid: grid(&states, &mut n)?,
            solid: &solid,
            path: &path,
            closed: finite(java.floats(closed)?)?,
            rover: n.pair(),
            yaw: n.f32(),
            clearance_m: n.f32(),
            half_width_m: n.f32(),
            may_drive: n.flag(),
            last_heading: n.if_set(Numbers::f32),
        }
        .choose();
        let (heading, drive) = found.choice.unwrap_or((0.0, false));
        let flag = |b: bool| if b { 1.0 } else { 0.0 };
        Some(java.new_doubles(&[flag(found.is_facing), flag(found.closes_yaw), flag(found.choice.is_some()), heading as f64, flag(drive)]))
    })
}

/// Puts a picture into the map: writes over the arrays of the cells and returns their summary.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeBrain_map0(
    env: Env, _this: Object, now_ms: i64, states: Object, confidence: Object, touched: Object, floor_lines: Object, floor_lines_ms: Object,
    stretches: Object, floor: Object, solid_before: Object, solid: Object, numbers: Object,
) -> Object {
    answer(env, |java| {
        let state_bytes = java.bytes(states)?;
        let mut n = Numbers::of(java, numbers, 12)?;
        let (w, h, res) = {
            let g = grid(&state_bytes, &mut n)?;
            (g.w, g.h, g.res)
        };
        let cells = state_bytes.len();
        let mut map = Map {
            states: state_bytes,
            confidence: finite(java.floats(confidence)?)?,
            touched: java.bytes(touched)?,
            floor_lines: java.ints(floor_lines)?,
            floor_lines_ms: java.longs(floor_lines_ms)?,
            w,
            h,
            res,
            min_confidence: n.f32(),
        };
        if [map.confidence.len(), map.touched.len(), map.floor_lines.len(), map.floor_lines_ms.len()] != [cells; 4] {
            return None;
        }
        let stretches: Vec<Stretch> = finite(java.floats(stretches)?)?
            .chunks_exact(5)
            .map(|s| Stretch { azimuth_deg: s[0], from_m: s[1], to_m: s[2], state: s[3] as u8, confidence: s[4] })
            .collect();
        let (floor, solid_before, solid) = (finite(java.floats(floor)?)?, java.ints(solid_before)?, java.ints(solid)?);
        let summary = map.add(&Picture {
            now_ms,
            rover: n.pair(),
            yaw_deg: n.f32(),
            footprint_m: n.f32(),
            stretches: &stretches,
            floor: &floor,
            camera_ahead_m: n.f32(),
            camera_height_m: n.f32(),
            solid_before: &solid_before,
            solid: &solid,
            fade: n.if_set(Numbers::f32),
        })?;
        // Only now, when nothing can go wrong any more.
        java.put_bytes(states, &map.states);
        java.put_floats(confidence, &map.confidence);
        java.put_bytes(touched, &map.touched);
        java.put_ints(floor_lines, &map.floor_lines);
        java.put_longs(floor_lines_ms, &map.floor_lines_ms);
        Some(java.new_doubles(&[summary.occupied as f64, summary.free as f64, summary.uncertain as f64, summary.confidence as f64]))
    })
}

/// How many lines of sight to the floor went through each place, left and right of it.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeBrain_seenThrough0(
    env: Env, _this: Object, places: Object, floor: Object, numbers: Object,
) -> Object {
    answer(env, |java| {
        let (places, floor) = (finite(java.floats(places)?)?, finite(java.floats(floor)?)?);
        let mut n = Numbers::of(java, numbers, 8)?;
        let counts = seen_through(&places, &floor, n.pair(), n.f32(), n.f32(), n.f32(), n.f32(), n.pair());
        Some(java.new_doubles(&counts.iter().map(|&c| c as f64).collect::<Vec<_>>()))
    })
}

/// Empty when no step could be measured, else step, inliers, points, spread, confidence, and angle and step of single points.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeBrain_floorStep0(env: Env, _this: Object, rows: Object, numbers: Object) -> Object {
    answer(env, |java| {
        let rows = finite(java.floats(rows)?)?;
        let mut n = Numbers::of(java, numbers, 6)?;
        let out = match floor_step(&rows, n.f32(), n.f32(), n.f32(), n.f32(), n.f32(), n.flag()) {
            None => Vec::new(),
            Some(s) => {
                let mut out = vec![s.step_m as f64, s.inliers as f64, s.points as f64, s.spread_m as f64, s.confidence as f64];
                out.extend(s.single.iter().flat_map(|p| [p.0, p.1]));
                out
            }
        };
        Some(java.new_doubles(&out))
    })
}

/// x, y, yaw (deg), confidence, that of the pictures, that of the gyro, state.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeBrain_pose0(env: Env, _this: Object, numbers: Object) -> Object {
    answer(env, |java| {
        let mut n = Numbers::of(java, numbers, 25)?;
        let settings = std::array::from_fn(|_| n.f32());
        let at = (n.f32(), n.f32(), n.f32());
        let seen = Seen {
            dx: n.f32(),
            dy: n.f32(),
            yaw: n.f32(),
            translation_confidence: n.f32(),
            rotation_confidence: n.f32(),
            confidence: n.f32(),
            is_valid: n.flag(),
        };
        let imu = n.if_set(|n| Imu { yaw_rate_dps: n.f32(), g: std::array::from_fn(|_| n.f32()) });
        let gyro_turn = n.if_set(Numbers::f32);
        let p = next_pose(&settings, at, &seen, imu.as_ref(), gyro_turn, n.f32(), n.flag());
        Some(java.new_doubles(&[p.x, p.y, p.yaw_deg, p.confidence, p.visual_confidence, p.imu_confidence, p.state as f32].map(f64::from)))
    })
}

/// Of each landmark, the known ones first: place in the picture, quality, 1 when seen again; for new ones also the place in the map and 16 bytes.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeBrain_landmarks0(
    env: Env, _this: Object, known: Object, points: Object, luma: Object, w: i32, h: i32, numbers: Object,
) -> Object {
    answer(env, |java| {
        let mut n = Numbers::of(java, numbers, 5)?;
        let mut all: Vec<Landmark> = finite(java.floats(known)?)?.chunks_exact(3).map(|l| Landmark { x: l[0], y: l[1], quality: l[2], ..Default::default() }).collect();
        let points = finite(java.floats(points)?)?;
        // Without a picture nothing new is added.
        let luma = if luma.is_null() { None } else { Some(java.bytes(luma)?) };
        if luma.as_ref().is_some_and(|l| w <= 0 || h <= 0 || l.len() != w as usize * h as usize) {
            return None;
        }
        let frame = luma.as_ref().map(|luma| Frame { luma, w, h });
        landmarks(&mut all, &points, frame.as_ref(), n.pair(), n.f32(), n.i32() as usize, n.f32());
        let mut out = Vec::with_capacity(all.len() * 22);
        for l in &all {
            out.extend([l.x as f64, l.y as f64, l.quality as f64, if l.seen { 1.0 } else { 0.0 }, l.map.0 as f64, l.map.1 as f64]);
            out.extend(l.descriptor.map(f64::from));
        }
        Some(java.new_doubles(&out))
    })
}

/// Number of the keyframe that shows the same place and how much of it was found again; empty when none does.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeBrain_keyframe0(
    env: Env, _this: Object, visible: Object, stored: Object, sizes: Object, max_distance: i32, min_matches: i32,
) -> Object {
    answer(env, |java| {
        let (visible, stored, sizes) = (java.bytes(visible)?, java.bytes(stored)?, java.ints(sizes)?);
        if sizes.iter().any(|&s| s < 0) || sizes.iter().map(|&s| s as usize).sum::<usize>() * 16 != stored.len() || visible.len() % 16 != 0 || max_distance < 0 {
            return None;
        }
        let best = best_keyframe(&visible, &stored, &sizes, max_distance as u32, min_matches);
        Some(java.new_doubles(&best.map_or(Vec::new(), |(k, m)| vec![k as f64, m as f64])))
    })
}

/// Error of the camera's tilt in radians; empty when these points do not tell it.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeBrain_tilt0(env: Env, _this: Object, points: Object) -> Object {
    answer(env, |java| {
        let points = java.doubles(points)?;
        if points.len() < 6 || points.iter().any(|p| !p.is_finite()) {
            return None;
        }
        Some(java.new_doubles(&tilt_error(&points).map_or(Vec::new(), |e| vec![e])))
    })
}
