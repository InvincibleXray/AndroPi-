//! Where the rover is: the step it made over the floor (`GroundPlaneOdometry`), the new pose
//! (`PoseComplementaryFilter`), known points (`LandmarkManager`, `LocalRelocalizer`) and the tilt (`TiltLearner`).

use crate::math::{degrees, median, radians, within};
use std::f64::consts::PI;

const MIN_DECLINATION_DEG: f64 = 5.0;
const MAX_DECLINATION_DEG: f64 = 85.0;
const MAX_GROUND_RANGE_M: f64 = 6.0;
const MIN_GROUND_POINTS: usize = 6;
const MAX_PLAUSIBLE_SPEED_MPS: f32 = 1.5;
const UNCOMPENSATED: f32 = 0.6;
const MIN_FLOOR_GROUP: usize = 4;
const COMMON_WITHIN: f32 = 0.15;
const COMMON_TIMES: usize = 5;
const MOST_BAD: usize = 6;
const COMMON_SPAN: f64 = 1.6;
const MAD_TO_SIGMA: f32 = 1.4826;
const MIN_SIGMA_M: f32 = 0.003;
const OUTLIER_SIGMAS: f32 = 3.0;
const MIN_INLIER_FRACTION: f32 = 0.5;
const MAX_RELATIVE_SPREAD: f32 = 0.5;
const ABSOLUTE_SPREAD_FLOOR_M: f32 = 0.01;
const FULL_CONFIDENCE_POINTS: f32 = 15.0;

pub struct FloorStep {
    pub step_m: f32,
    pub inliers: usize,
    pub points: usize,
    pub spread_m: f32,
    pub confidence: f32,
    /// Angle below the horizon and step of every point that agrees roughly.
    pub single: Vec<(f64, f64)>,
}

/// `rows`: height in the picture before and now, of each followed point.
pub fn floor_step(rows: &[f32], pitch_deg: f32, fy: f32, cy: f32, height_m: f32, dt: f32, is_compensated: bool) -> Option<FloorStep> {
    let pitch = radians(pitch_deg as f64);
    let (lowest, highest) = (radians(MIN_DECLINATION_DEG), radians(MAX_DECLINATION_DEG));
    let height = height_m as f64;
    let mut steps = Vec::with_capacity(rows.len() / 2);
    let mut angles = Vec::with_capacity(rows.len() / 2);
    for r in rows.chunks_exact(2) {
        let before = pitch + (((r[0] - cy) / fy) as f64).atan();
        let now = pitch + (((r[1] - cy) / fy) as f64).atan();
        if before < lowest || now < lowest || before > highest || now > highest {
            continue;
        }
        let (z_before, z_now) = (height / before.tan(), height / now.tan());
        if z_before > MAX_GROUND_RANGE_M || z_now > MAX_GROUND_RANGE_M {
            continue;
        }
        let d = (z_before - z_now) as f32;
        if d.is_finite() {
            steps.push(d);
            angles.push((before + now) / 2.0);
        }
    }
    if steps.len() < MIN_GROUND_POINTS {
        return None;
    }
    let n = steps.len();
    let compensation = if is_compensated { 1.0 } else { UNCOMPENSATED };

    if let Some(floor) = lowest_agreement(&steps, &angles.iter().map(|a| height / a.tan()).collect::<Vec<f64>>()) {
        let step = median(&floor);
        let explained = steps.iter().filter(|&&s| s.abs() >= step.abs() * 0.8 && s * step > 0.0).count();
        let share = explained as f32 / n as f32;
        if floor.len() < MIN_GROUND_POINTS || share < MIN_INLIER_FRACTION || step.abs() / dt > MAX_PLAUSIBLE_SPEED_MPS {
            return None;
        }
        let off: Vec<f32> = floor.iter().map(|s| (s - step).abs()).collect();
        return Some(FloorStep {
            step_m: step,
            inliers: floor.len(),
            points: n,
            spread_m: MAD_TO_SIGMA * median(&off),
            confidence: share * within(floor.len() as f32 / FULL_CONFIDENCE_POINTS, 0.4, 1.0) * compensation,
            single: Vec::new(),
        });
    }

    let first = median(&steps);
    let off: Vec<f32> = steps.iter().map(|s| (s - first).abs()).collect();
    let mad = median(&off);
    let sigma = (MAD_TO_SIGMA * mad).max(MIN_SIGMA_M);
    let inliers: Vec<f32> = steps.iter().copied().filter(|s| (s - first).abs() <= OUTLIER_SIGMAS * sigma).collect();
    let share = inliers.len() as f32 / n as f32;
    if inliers.len() < MIN_GROUND_POINTS || share < MIN_INLIER_FRACTION {
        return None;
    }
    let step = median(&inliers);
    let off: Vec<f32> = inliers.iter().map(|s| (s - step).abs()).collect();
    let spread = MAD_TO_SIGMA * median(&off);
    if spread > (MAX_RELATIVE_SPREAD * step.abs()).max(ABSOLUTE_SPREAD_FLOOR_M) {
        return None;
    }
    let speed = step.abs() / dt;
    if !speed.is_finite() || speed > MAX_PLAUSIBLE_SPEED_MPS {
        return None;
    }
    let count = within(inliers.len() as f32 / FULL_CONFIDENCE_POINTS, 0.4, 1.0);
    let agreement = 1.0 - 0.5 * within(spread / step.abs().max(ABSOLUTE_SPREAD_FLOOR_M), 0.0, 1.0);
    let single = (0..n).filter(|&i| (0.5..=2.0).contains(&(steps[i] / step))).map(|i| (angles[i], steps[i] as f64)).collect();
    Some(FloorStep {
        step_m: step,
        inliers: inliers.len(),
        points: n,
        spread_m: spread,
        confidence: within(share * count * agreement * compensation, 0.0, 1.0),
        single,
    })
}

/// Points that agree on a step clearly below the common one are the floor, the rest stands on it.
fn lowest_agreement(steps: &[f32], ranges: &[f64]) -> Option<Vec<f32>> {
    let common = median(steps);
    let mut sorted: Vec<usize> = (0..steps.len()).filter(|&i| steps[i] * common > 0.0 && steps[i].abs() >= MIN_SIGMA_M).collect();
    sorted.sort_by(|&a, &b| steps[a].abs().total_cmp(&steps[b].abs()));
    for i in 0..sorted.len() {
        let lowest = steps[sorted[i]].abs();
        if lowest > 0.7 * common.abs() {
            return None;
        }
        let limit = lowest * 1.2 + 0.0015;
        let group: Vec<usize> = sorted[i..].iter().copied().take_while(|&k| steps[k].abs() <= limit).collect();
        let said: Vec<f32> = group.iter().map(|&k| steps[k]).collect();
        if group.len() >= MIN_FLOOR_GROUP && median(&said).abs() <= 0.7 * common.abs() {
            // Without those few there may still be true floor before a low thing.
            if is_common_floor(steps, ranges, common, &group) {
                continue;
            }
            return Some(said);
        }
    }
    None
}

/// Whether the common step is the floor all the same, and `low` only a few badly followed points far away.
/// An upright front agrees this closely only over 1.35 times the distance, the floor from near to far. What
/// lies flat on the floor has true floor before it, nearer than itself.
fn is_common_floor(steps: &[f32], ranges: &[f64], common: f32, low: &[usize]) -> bool {
    let mut agreeing: Vec<f64> = (0..steps.len()).filter(|&i| (steps[i] - common).abs() <= COMMON_WITHIN * common.abs()).map(|i| ranges[i]).collect();
    if low.len() > MOST_BAD || agreeing.len() < COMMON_TIMES * low.len() {
        return false;
    }
    agreeing.sort_by(f64::total_cmp);
    let near = agreeing[agreeing.len() / 10];
    agreeing[agreeing.len() - 1 - agreeing.len() / 10] >= COMMON_SPAN * near && low.iter().filter(|&&i| ranges[i] < near).count() < 2
}

const ALPHA_VISUAL_YAW: usize = 0;
const MAX_STEP_M: usize = 1;
const MAX_STEP_DEG: usize = 2;
const QUIET_MPS2: usize = 3;
const QUIET_DPS: usize = 4;
const STILL_M: usize = 5;
const MAX_TURN_RATE_DPS: f32 = 500.0;

/// What the gyro and the accelerometer said.
pub struct Imu {
    pub yaw_rate_dps: f32,
    pub g: [f32; 3],
}

/// What the pictures said.
pub struct Seen {
    pub dx: f32,
    pub dy: f32,
    pub yaw: f32,
    pub translation_confidence: f32,
    pub rotation_confidence: f32,
    pub confidence: f32,
    pub is_valid: bool,
}

pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub yaw_deg: f32,
    pub confidence: f32,
    pub visual_confidence: f32,
    pub imu_confidence: f32,
    /// 0 tracking, 1 degraded, 2 lost
    pub state: i32,
}

/// `settings`: the first six of `PoseComplementaryFilter`, without the settling time.
pub fn next_pose(settings: &[f32; 6], at: (f32, f32, f32), seen: &Seen, imu: Option<&Imu>, gyro_turn: Option<f32>, dt_sec: f32, is_stop_settled: bool) -> Pose {
    let dt = within(dt_sec, 0.01, 0.5);
    let rate = imu.map_or(0.0, |i| i.yaw_rate_dps);
    let gyro_yaw = radians((rate * dt) as f64) as f32;
    let is_quiet = imu.is_some_and(|i| {
        rate.abs() < settings[QUIET_DPS] && (i.g[0] * i.g[0] + i.g[1] * i.g[1] + i.g[2] * i.g[2]).sqrt() < settings[QUIET_MPS2] / 9.81
    });
    let step = (seen.dx as f64).hypot(seen.dy as f64) as f32;
    let looks_still = seen.is_valid && seen.translation_confidence > 0.0 && step <= settings[STILL_M];
    let stands = is_stop_settled && (looks_still || is_quiet);

    let alpha = settings[ALPHA_VISUAL_YAW];
    let has_imu = imu.is_some();
    let (turn, turn_confidence) = match (has_imu, gyro_turn, seen.is_valid) {
        (true, Some(turn), valid) => (turn, if valid { 0.95 } else { 0.65 }),
        (true, None, true) => ((1.0 - alpha) * gyro_yaw + alpha * seen.yaw, within(0.7f32 * 0.95 + 0.3 * seen.rotation_confidence, 0.1, 1.0)),
        (true, None, false) => (gyro_yaw, 0.65),
        (false, _, true) => (seen.yaw, within(seen.rotation_confidence * 0.70, 0.1, 0.85)),
        (false, _, false) => (0.0, 0.0),
    };
    let max_deg = if has_imu && gyro_turn.is_some() { settings[MAX_STEP_DEG].max(MAX_TURN_RATE_DPS * dt_sec) } else { settings[MAX_STEP_DEG] };
    let max_turn = radians(max_deg as f64) as f32;
    let turn = within(turn, -max_turn, max_turn);
    let yaw = radians(at.2 as f64) as f32;
    let new_yaw = normal(yaw + turn);

    let (mut dx, mut dy) = if stands || !seen.is_valid { (0.0, 0.0) } else { (seen.dx, seen.dy) };
    let length = (dx as f64).hypot(dy as f64) as f32;
    let too_far = length > settings[MAX_STEP_M];
    if too_far {
        let scale = settings[MAX_STEP_M] / length;
        dx *= scale;
        dy *= scale;
    }
    let middle = (yaw + turn / 2.0) as f64;
    let (cos, sin) = (middle.cos() as f32, middle.sin() as f32);

    let visual = if seen.is_valid { seen.confidence } else { 0.0 };
    let imu_confidence = if has_imu { 0.95 } else { 0.20 };
    let mut confidence = within(visual * 0.5 + imu_confidence * 0.3 + turn_confidence * 0.2, 0.0, 1.0);
    if too_far {
        confidence *= 0.70;
    }
    Pose {
        x: at.0 + (dx * cos - dy * sin),
        y: at.1 + (dx * sin + dy * cos),
        yaw_deg: degrees(new_yaw as f64) as f32,
        confidence,
        visual_confidence: visual,
        imu_confidence,
        state: match (seen.is_valid, has_imu) {
            (false, false) => 2,
            (false, true) => 1,
            _ if visual < 0.35 || too_far => 1,
            _ => 0,
        },
    }
}

fn normal(mut a: f32) -> f32 {
    while a > PI as f32 {
        a -= (2.0 * PI) as f32;
    }
    while a < -(PI as f32) {
        a += (2.0 * PI) as f32;
    }
    a
}

#[derive(Clone, Default)]
pub struct Landmark {
    pub x: f32,
    pub y: f32,
    pub quality: f32,
    /// Seen again in this picture.
    pub seen: bool,
    pub map: (f32, f32),
    pub descriptor: [u8; 16],
}

pub struct Frame<'a> {
    pub luma: &'a [u8],
    pub w: i32,
    pub h: i32,
}

/// `points`: place before (2), place now (2) and confidence of each followed point. New landmarks come
/// after the known ones; without a `frame` none are added.
pub fn landmarks(known: &mut Vec<Landmark>, points: &[f32], frame: Option<&Frame>, rover: (f32, f32), yaw_deg: f32, max: usize, ground_m: f32) {
    let yaw = radians(yaw_deg as f64);
    let (cos, sin) = (yaw.cos() as f32, yaw.sin() as f32);
    for p in points.chunks_exact(5) {
        let hit = known.iter_mut().find(|l| {
            let (dx, dy) = (l.x - p[0], l.y - p[1]);
            dx * dx + dy * dy < 25.0 && !l.seen
        });
        if let Some(l) = hit {
            (l.x, l.y) = (p[2], p[3]);
            l.quality = within(l.quality * 0.9 + p[4] * 0.1, 0.0, 1.0);
            l.seen = true;
        } else if known.len() < max {
            let Some(f) = frame else { continue };
            let left = -((p[2] - f.w as f32 * 0.5) / (f.w as f32 * 0.85)) * ground_m;
            known.push(Landmark {
                x: p[2],
                y: p[3],
                quality: p[4],
                seen: false,
                map: (rover.0 + ground_m * cos - left * sin, rover.1 + ground_m * sin + left * cos),
                descriptor: descriptor(f, p[2] as i32, p[3] as i32),
            });
        }
    }
}

fn descriptor(f: &Frame, cx: i32, cy: i32) -> [u8; 16] {
    const X: [i32; 16] = [-6, -4, -2, 0, 2, 4, 6, -5, -3, 0, 3, 5, -4, 0, 4, -2];
    const Y: [i32; 16] = [-6, -2, 2, 6, -4, 0, 4, -5, 1, -3, 3, 5, 0, -4, 4, 2];
    let at = |i: usize| f.luma[((cy + Y[i]).clamp(0, f.h - 1) * f.w + (cx + X[i]).clamp(0, f.w - 1)) as usize];
    let mut out = [0; 16];
    for i in 0..128 {
        if at(i % 16) > at((i * 7 + 3) % 16) {
            out[i / 8] |= 1 << (i % 8);
        }
    }
    out
}

/// The keyframe (number, landmarks found again) that shows most of what is visible now.
pub fn best_keyframe(visible: &[u8], stored: &[u8], sizes: &[i32], max_distance: u32, min_matches: i32) -> Option<(i32, i32)> {
    let mut best = None;
    let mut most = 0;
    let mut from = 0;
    for (k, &size) in sizes.iter().enumerate() {
        let here = &stored[from * 16..(from + size as usize) * 16];
        from += size as usize;
        let far = |a: &[u8], b: &[u8]| a.iter().zip(b).map(|(x, y)| (x ^ y).count_ones()).sum::<u32>();
        let matches = visible.chunks_exact(16).filter(|v| here.chunks_exact(16).any(|l| far(v, l) <= max_distance)).count() as i32;
        if matches >= min_matches && matches > most {
            most = matches;
            best = Some((k as i32, matches));
        }
    }
    best
}

/// `TiltLearner.errorDeg`: angle and step of each floor point give the error of the tilt, in radians.
pub fn tilt_error(points: &[f64]) -> Option<f64> {
    const MIN_SPAN: f64 = 0.8;
    const MIN_STEP_M: f64 = 0.006;
    let mut p: Vec<(f64, f64)> = points.chunks_exact(2).map(|c| (1.0 / c[0].tan(), c[1])).collect();
    p.sort_by(|a, b| a.0.total_cmp(&b.0));
    let third = p.len() / 3;
    let middle = |mut v: Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v[v.len() / 2]
    };
    let (near, far) = (&p[..third], &p[p.len() - third..]);
    let near_x = middle(near.iter().map(|a| a.0).collect());
    let far_x = middle(far.iter().map(|a| a.0).collect());
    if far_x - near_x < MIN_SPAN {
        return None;
    }
    let near_step = middle(near.iter().map(|a| a.1).collect());
    let far_step = middle(far.iter().map(|a| a.1).collect());
    if near_step.abs() < MIN_STEP_M || far_step * near_step <= 0.0 {
        return None;
    }
    let near_root = near_step.abs().sqrt();
    let slope = (far_step.abs().sqrt() - near_root) / (far_x - near_x);
    let at_zero = near_root - slope * near_x;
    (at_zero > 0.0).then(|| (slope / at_zero).atan())
}
