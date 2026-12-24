//! Tells the floor from what stands on it, for all followed points of a picture at once: see `Expansion` and
//! `GeometricVisionPipeline.splitFloor`. The function Kotlin calls (`NativeSplit`) is at the end; a value that is
//! not a number, a wrong size or a panic gives `null` there, and Kotlin does the work itself.

use crate::jni::{answer, Env, Object};
use crate::math::hypot;

/// Brightness, one byte per pixel, rows without gaps.
#[derive(Clone, Copy)]
struct Light<'a> {
    px: &'a [u8],
    w: i32,
    h: i32,
}

impl<'a> Light<'a> {
    fn new(px: &'a [u8], w: i32, h: i32) -> Option<Self> {
        (w > 0 && h > 0 && px.len() as u64 == w as u64 * h as u64).then_some(Light { px, w, h })
    }

    fn row(&self, row: i32) -> &'a [u8] {
        let w = self.w as usize;
        &self.px[row as usize * w..][..w]
    }
}

/// `FlowVector`: a followed point in the picture before, and how far it moved.
#[derive(Clone, Copy)]
struct Flow {
    x: f32,
    y: f32,
    dx: f32,
    dy: f32,
}

const MOST_UNSURE: f64 = 4.0;
const TRACE: f64 = 1e-6;

/// `Expansion.of` for the point `v`, or none when it cannot be told. `away`: from the point the rover drives to.
fn expansion(light: &Light, v: &Flow, away: (f32, f32), radius: i32) -> Option<f64> {
    // Far outside the picture the sums run over, as in Java; no pixel is read then.
    let (x, y) = (v.x as i32, v.y as i32);
    let (left, right) = (x.wrapping_sub(radius).max(1), x.wrapping_add(radius).min(light.w - 2));
    let (top, bottom) = (y.wrapping_sub(radius).max(1), y.wrapping_add(radius).min(light.h - 2));
    // Added up in the order of Kotlin: with the trace in it, every sum is rounded.
    let (mut xx, mut xy, mut yy) = (TRACE, 0.0f64, TRACE);
    for row in top..=bottom {
        let (above, here, below) = (light.row(row - 1), light.row(row), light.row(row + 1));
        for col in left..=right {
            let col = col as usize;
            let gx = (here[col + 1] as i32 - here[col - 1] as i32) as f64 / 2.0;
            let gy = (below[col] as i32 - above[col] as i32) as f64 / 2.0;
            xx += gx * gx;
            xy += gx * gy;
            yy += gy * gy;
        }
    }
    if xx + yy <= 2.0 * TRACE {
        return None;
    }
    // Products of two floats are floats in Kotlin too, only then they become doubles.
    let (ax, ay) = away;
    let known = (ax * ax) as f64 * xx + (2.0 * ax * ay) as f64 * xy + (ay * ay) as f64 * yy;
    let best = (xx + yy) / 2.0 + ((xx - yy) * (xx - yy) / 4.0 + xy * xy).sqrt();
    if known * MOST_UNSURE < best * (ax * ax + ay * ay) as f64 {
        return None;
    }
    let (ax, ay) = (ax as f64, ay as f64);
    Some(((ax * xx + ay * xy) * v.dx as f64 + (ax * xy + ay * yy) * v.dy as f64) / known)
}

const FLOOR_TOLERANCE: f64 = 0.8;
const MIN_OBSTACLE_HEIGHT_M: f64 = 0.03;
const MAX_OBSTACLE_HEIGHT_M: f64 = 0.60;
const MIN_FLOOR_SPAN: f32 = 1.6;
/// To remember where something stands.
const PLACE_MOVE_PX: f64 = 1.0;
/// `ObstacleMemory.MAX_RANGE_M`.
const MAX_RANGE_M: f32 = 0.80;

/// What `splitFloor` is told besides the picture and the points.
struct Drive {
    /// Tilt of the camera (rad).
    pitch: f64,
    /// Only what lies at least this far below the horizon (rad) can be floor.
    lowest: f64,
    fx: f32,
    fy: f32,
    height_m: f32,
    speed_mps: f32,
    dt_sec: f32,
    /// The point the rover drives to.
    foe: (f32, f32),
    min_move_px: f32,
    is_grainy: bool,
    /// Of the patch the points were followed by.
    radius: i32,
}

/// `FloorSplit`; places are ahead, left.
#[derive(Debug, Default, PartialEq)]
struct Split {
    /// Numbers of the points above the floor.
    above: Vec<usize>,
    /// How far the floor was seen to be empty: left, ahead, right.
    empty_to: [Option<f32>; 3],
    obstacles: Vec<(f32, f32)>,
    floor: Vec<(f32, f32)>,
}

fn split_floor(light: &Light, points: &[Flow], d: &Drive) -> Split {
    let mut out = Split::default();
    let (width, height) = (light.w as f32, light.h as f32);
    let height_m = d.height_m as f64;
    let step_m = d.speed_mps * d.dt_sec;
    let mut ranges: [Vec<f32>; 3] = Default::default();
    for (i, v) in points.iter().enumerate() {
        let decl = d.pitch + (((v.y - height / 2.0) / d.fy) as f64).atan();
        let (rx, ry) = (v.x - d.foe.0, v.y - d.foe.1);
        let r = hypot(rx, ry);
        if r < 8.0 {
            out.above.push(i);
            continue;
        }
        let r_dot = (v.dx * rx + v.dy * ry) / r;
        if r_dot < 0.25 {
            out.above.push(i);
            continue;
        }
        let range_m = (step_m * r / r_dot) as f64;
        let looks_down = decl >= d.lowest;
        let slope = decl.tan();
        let floor_m = if looks_down { height_m / slope } else { f64::MAX };
        let is_above = range_m < FLOOR_TOLERANCE * floor_m;
        let expansion = expansion(light, v, (rx, ry), d.radius);
        let place_m = match expansion {
            None => f64::MAX,
            Some(e) if e <= 0.0 => f64::MAX,
            Some(e) => step_m as f64 / e,
        };
        let move_px = expansion.unwrap_or(0.0) * r as f64;
        let top_m = height_m - place_m * slope;
        let over_floor_px = move_px - (step_m * r) as f64 / floor_m;
        let least_px = d.min_move_px as f64;
        let stands = place_m < FLOOR_TOLERANCE * floor_m
            && move_px >= least_px
            && (!d.is_grainy || over_floor_px >= least_px)
            && place_m <= MAX_RANGE_M as f64
            && (MIN_OBSTACLE_HEIGHT_M..=MAX_OBSTACLE_HEIGHT_M).contains(&top_m);
        let aside = -(v.x - width / 2.0) / d.fx;
        // Too little to remember a place by, but no floor either.
        if stands && move_px >= PLACE_MOVE_PX {
            out.obstacles.push(((place_m - step_m as f64) as f32, (aside as f64 * place_m) as f32));
        }
        if !looks_down || is_above {
            out.above.push(i);
        } else if !stands && range_m <= floor_m / FLOOR_TOLERANCE && r_dot >= d.min_move_px {
            let sector = if v.x < width * 0.33 {
                0
            } else if v.x > width * 0.67 {
                2
            } else {
                1
            };
            let surely_m = (FLOOR_TOLERANCE * floor_m) as f32;
            ranges[sector].push(surely_m);
            out.floor.push((surely_m, aside * surely_m));
        }
    }
    let mut all = ranges.concat();
    all.sort_by(f32::total_cmp);
    if all.len() < 5 || all[all.len() - 2] < MIN_FLOOR_SPAN * all[1] {
        out.floor.clear();
        return out;
    }
    out.empty_to = ranges.map(|mut r| {
        r.sort_by(|a, b| b.total_cmp(a));
        r.get(2).copied()
    });
    out
}

/// Left, ahead, right (each 1 and the distance, or 0 and 0), how many points above the floor, how many obstacles;
/// then the numbers of those points, the places of the obstacles and those of the floor.
fn numbers(s: &Split) -> Vec<f64> {
    let mut out: Vec<f64> = s.empty_to.iter().flat_map(|to| to.map_or([0.0, 0.0], |m| [1.0, m as f64])).collect();
    out.extend([s.above.len() as f64, s.obstacles.len() as f64]);
    out.extend(s.above.iter().map(|&i| i as f64));
    out.extend(s.obstacles.iter().chain(&s.floor).flat_map(|&(ahead, left)| [ahead as f64, left as f64]));
    out
}

const POINT_NUMBERS: usize = 4;
const DRIVE_NUMBERS: usize = 10;

/// `points`: x, y, x now, y now of each. `drive`: the numbers of `Drive` in its order, without the last two.
fn split(luma: &[u8], w: i32, h: i32, points: &[f32], drive: &[f64], radius: i32, is_grainy: bool) -> Option<Vec<f64>> {
    let light = Light::new(luma, w, h)?;
    let all_numbers = points.iter().all(|v| v.is_finite()) && drive.iter().all(|v| v.is_finite());
    if !all_numbers || points.len() % POINT_NUMBERS != 0 || drive.len() != DRIVE_NUMBERS || radius < 0 {
        return None;
    }
    let points: Vec<Flow> = points.chunks_exact(POINT_NUMBERS).map(|p| Flow { x: p[0], y: p[1], dx: p[2] - p[0], dy: p[3] - p[1] }).collect();
    let drive = Drive {
        pitch: drive[0],
        lowest: drive[1],
        fx: drive[2] as f32,
        fy: drive[3] as f32,
        height_m: drive[4] as f32,
        speed_mps: drive[5] as f32,
        dt_sec: drive[6] as f32,
        foe: (drive[7] as f32, drive[8] as f32),
        min_move_px: drive[9] as f32,
        is_grainy,
        radius,
    };
    Some(numbers(&split_floor(&light, &points, &drive)))
}

/// See `split` and, for the answer, `numbers`.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeSplit_split0(
    env: Env, _this: Object, luma: Object, w: i32, h: i32, points: Object, drive: Object, radius: i32, is_grainy: u8,
) -> Object {
    answer(env, |java| {
        let out = split(&java.bytes(luma)?, w, h, &java.floats(points)?, &java.doubles(drive)?, radius, is_grainy != 0)?;
        Some(java.new_doubles(&out))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    type Pair = (f32, f32);

    fn picture(w: i32, h: i32, light: impl Fn(i32, i32) -> u8) -> Vec<u8> {
        (0..h).flat_map(|y| (0..w).map(move |x| (x, y))).map(|(x, y)| light(x, y)).collect()
    }

    /// Distance after a step of 2 cm in a picture of 64 x 64.
    fn distance(px: &[u8], at: Pair, away: Pair, moved: Pair, radius: i32) -> Option<f64> {
        let v = Flow { x: at.0, y: at.1, dx: moved.0, dy: moved.1 };
        expansion(&Light::new(px, 64, 64).unwrap(), &v, away, radius).map(|e| 0.02 / e)
    }

    const MIDDLE: Pair = (32.0, 32.0);

    fn corner() -> Vec<u8> {
        picture(64, 64, |x, y| if x >= 32 && y >= 32 { 60 } else { 180 })
    }

    fn post() -> Vec<u8> {
        picture(64, 64, |x, _| if x < 32 { 170 } else { 40 })
    }

    // The cases of `ExpansionTest`.

    #[test]
    fn a_door_post_and_a_corner_stand_where_they_are() {
        for down in [0.0, 1.67] {
            assert!((distance(&post(), MIDDLE, (130.0, 50.0), (4.33, down), 4).unwrap() - 0.6).abs() < 0.01);
        }
        assert!((distance(&corner(), MIDDLE, (100.0, 50.0), (4.0, 2.0), 4).unwrap() - 0.5).abs() < 0.01);
        assert!((distance(&corner(), MIDDLE, (-30.0, 80.0), (-1.2, 3.2), 4).unwrap() - 0.5).abs() < 0.01);
    }

    #[test]
    fn an_edge_along_the_move_and_a_plain_patch_tell_nothing() {
        assert_eq!(distance(&post(), MIDDLE, (0.0, 80.0), (0.0, 4.0), 4), None);
        assert_eq!(distance(&post(), MIDDLE, (20.0, 80.0), (1.0, 4.0), 4), None);
        assert_eq!(distance(&picture(64, 64, |_, _| 120), MIDDLE, (100.0, 0.0), (4.0, 0.0), 4), None);
    }

    #[test]
    fn at_the_border_and_with_a_wider_patch() {
        let border = picture(64, 64, |x, y| if x < 4 && (30..=32).contains(&y) { 0 } else { 100 });
        assert!(distance(&border, (0.0, 31.0), (-100.0, 0.0), (-4.0, 0.0), 4).is_some());
        assert_eq!(distance(&corner(), (32.0, 39.0), (0.0, 80.0), (0.0, 4.0), 4), None);
        assert!(distance(&corner(), (32.0, 38.0), (0.0, 80.0), (0.0, 4.0), 7).is_some());
    }

    #[test]
    fn outside_the_picture_and_in_a_tiny_one_nothing_is_read() {
        for at in [(-500.0, 5.0), (1e30, -1e30), (-1e30, 1e30), (3.0, f32::MAX), (63.0, 900.0)] {
            for radius in [4, i32::MAX] {
                let _ = distance(&corner(), at, (10.0, 5.0), (1.0, 1.0), radius);
            }
            assert_eq!(distance(&corner(), at, (10.0, 5.0), (1.0, 1.0), 4), None);
        }
        for (w, h) in [(1, 1), (2, 2), (2, 9), (9, 2)] {
            let px: Vec<u8> = (0..w * h).map(|i| (i * 90) as u8).collect();
            let v = Flow { x: 0.0, y: 0.0, dx: 1.0, dy: 1.0 };
            assert_eq!(expansion(&Light::new(&px, w, h).unwrap(), &v, (9.0, 9.0), 4), None);
        }
    }

    // A camera 20 cm above the floor, looking straight ahead, in a picture of 160 x 120.

    const W: i32 = 160;
    const H: i32 = 120;
    const FOCAL: f32 = 118.0;
    const STEP_M: f64 = 0.02;

    /// Pitch, lowest, fx, fy, height, speed, dt, foe x, foe y, least move.
    fn drive() -> [f64; DRIVE_NUMBERS] {
        [0.0, 3f64.to_radians(), FOCAL as f64, FOCAL as f64, 0.2, 0.2, 0.1, 80.0, 60.0, 0.5]
    }

    /// Every pixel a corner, so that all of the motion can be seen.
    fn pattern() -> Vec<u8> {
        picture(W, H, |x, y| ((x * x * 7 + y * y * 13 + x * y * 5) % 251) as u8)
    }

    /// The point (x, y) at `far` metres after the step.
    fn at(x: f32, y: f32, far: f64) -> [f32; 4] {
        let k = (STEP_M / far) as f32;
        [x, y, x + (x - 80.0) * k, y + (y - 60.0) * k]
    }

    fn floor_at(y: f32) -> f64 {
        0.2 * FOCAL as f64 / (y as f64 - 60.0)
    }

    fn run(points: &[[f32; 4]], grainy: bool) -> Vec<f64> {
        split(&pattern(), W, H, points.as_flattened(), &drive(), 4, grainy).unwrap()
    }

    #[test]
    fn floor_a_box_and_the_wall_behind_are_told_apart() {
        // The first one is so far away that its move is too small to say anything.
        let rows = [80.0, 85.0, 88.0, 90.0, 95.0, 100.0, 110.0, 118.0, 119.0];
        let mut points: Vec<[f32; 4]> = rows.iter().map(|&y| at(80.0, y, floor_at(y))).collect();
        // 10 cm above the floor in 0.4 m; the wall above the horizon; and the point it drives to.
        points.extend([at(100.0, 89.5, 0.4), at(30.0, 40.0, 2.0), at(82.0, 61.0, 0.5)]);
        for grainy in [false, true] {
            let r = run(&points, grainy);
            assert_eq!(r[6..8], [3.0, 1.0], "{r:?}");
            assert_eq!(r[8..11], [9.0, 10.0, 11.0]);
            assert!((r[11] - 0.38).abs() < 0.005 && (r[12] + 20.0 / FOCAL as f64 * 0.4).abs() < 0.005, "{r:?}");
        }
        let r = run(&points, false);
        // Only ahead there was enough floor; the third farthest counts, less the tolerance.
        assert_eq!((r[0], r[2], r[4]), (0.0, 1.0, 0.0));
        assert!((r[3] - 0.8 * floor_at(90.0)).abs() < 1e-3, "{r:?}");
        assert_eq!(r.len(), 13 + 2 * (rows.len() - 1));
    }

    #[test]
    fn floor_in_a_narrow_band_may_be_a_wall() {
        let points: Vec<[f32; 4]> = (0..8).map(|i| at(80.0, 100.0 + i as f32, floor_at(100.0 + i as f32))).collect();
        assert_eq!(run(&points, false), [0.0; 8]);
        assert_eq!(run(&[], false), [0.0; 8]);
    }

    #[test]
    fn a_point_that_stands_still_or_comes_nearer_to_the_middle_is_not_floor() {
        let r = run(&[[40.0, 100.0, 40.0, 100.0], [40.0, 100.0, 45.0, 95.0]], false);
        assert_eq!(r[6..], [2.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn what_is_wrong_is_refused() {
        let (px, d) = (pattern(), drive());
        let p = at(40.0, 100.0, 0.5);
        assert!(split(&px, W, H, &p, &d, 4, false).is_some());
        assert!(split(&px, W, H + 1, &p, &d, 4, false).is_none());
        assert!(split(&px, -W, -H, &p, &d, 4, false).is_none());
        assert!(split(&[], 0, 0, &p, &d, 4, false).is_none());
        assert!(split(&px, W, H, &p[..3], &d, 4, false).is_none());
        assert!(split(&px, W, H, &p, &d[..9], 4, false).is_none());
        assert!(split(&px, W, H, &p, &d, -1, false).is_none());
        assert!(split(&px, W, H, &[1.0, f32::NAN, 1.0, 1.0], &d, 4, false).is_none());
        for i in 0..DRIVE_NUMBERS {
            for wrong in [f64::NAN, f64::INFINITY] {
                let mut d = d;
                d[i] = wrong;
                assert!(split(&px, W, H, &p, &d, 4, false).is_none());
            }
        }
    }
}
