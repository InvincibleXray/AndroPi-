//! The last word before the motors: which command counts (`CommandArbiter`), whether the rover may do it
//! (`NavigationSafetyGate`) and whether its outline has room for it (`BodyRoom`). Kotlin works out the same by
//! itself every time and sends the stricter of the two, so nothing here can let a motion through alone.
//! What it needs to know from the tick before comes in and goes out again as numbers.

use crate::jni::{answer, Env, Java, Object};
use crate::math::{hypot, radians, round, within};
use crate::plan::FREE;

/// The numbers of one call, taken one after the other. Too few of them give nothing, never a panic.
pub struct Numbers(std::vec::IntoIter<f64>);

impl Numbers {
    pub fn of(values: Vec<f64>) -> Option<Self> {
        values.iter().all(|v| v.is_finite()).then(|| Numbers(values.into_iter()))
    }

    pub fn f64(&mut self) -> Option<f64> {
        self.0.next()
    }

    pub fn f32(&mut self) -> Option<f32> {
        self.f64().map(|v| v as f32)
    }

    pub fn i64(&mut self) -> Option<i64> {
        self.f64().map(|v| v as i64)
    }

    pub fn i32(&mut self) -> Option<i32> {
        self.f64().map(|v| v as i32)
    }

    pub fn flag(&mut self) -> Option<bool> {
        self.f64().map(|v| v != 0.0)
    }

    /// A flag and a value that counts only when the flag is set. The outer `None`: too few numbers.
    pub fn maybe<T>(&mut self, take: impl FnOnce(&mut Self) -> Option<T>) -> Option<Option<T>> {
        let is_set = self.flag()?;
        let value = take(self)?;
        Some(is_set.then_some(value))
    }

    pub fn left(&self) -> usize {
        self.0.len()
    }
}

pub fn number(b: bool) -> f64 {
    if b {
        1.0
    } else {
        0.0
    }
}

pub fn finite(v: Vec<f32>) -> Option<Vec<f32>> {
    v.iter().all(|x| x.is_finite()).then_some(v)
}

/// x, y of points: finite, and none without its y.
pub fn places(v: Vec<f32>) -> Option<Vec<f32>> {
    if v.len() % 2 == 0 {
        finite(v)
    } else {
        None
    }
}

pub fn cos(a: f32) -> f32 {
    (a as f64).cos() as f32
}

pub fn sin(a: f32) -> f32 {
    (a as f64).sin() as f32
}

/// `RoverSize.PLACE_ERROR_M`.
pub const PLACE_ERROR_M: f32 = 0.03;
const TURN_STEP_DEG: i32 = 5;
const TURN_STEPS: i32 = 6;
const BACK_STEP_M: f32 = 0.02;
const BACK_AHEAD_M: f32 = 0.06;
const NEARER_M: f32 = 0.002;
/// `BodyRoom.BESIDE_M`.
const BESIDE_M: f32 = 0.015;

/// The rover among what it remembers.
pub struct World<'a> {
    pub x: f32,
    pub y: f32,
    yaw: f64,
    width: f32,
    length: f32,
    /// x, y of what was measured, then of what is only supposed behind it.
    pub solid: &'a [f32],
    /// How many numbers of `solid` belong to what was measured.
    measured: usize,
    /// x, y of the feet of walls and of where those go on.
    pub walls: &'a [f32],
    res: f32,
    /// Number of the cell at the start of the drive.
    middle: (i32, i32),
    /// The cells right around the rover: number of the first one, how many to each side, their states.
    first: (i32, i32),
    side: i32,
    cells: &'a [u8],
    /// Where the rover itself stood a moment ago: x, y and heading.
    stood: Vec<(f32, f32, f32)>,
}

impl<'a> World<'a> {
    pub fn of(n: &mut Numbers, solid: &'a [f32], walls: &'a [f32], cells: &'a [u8]) -> Option<Self> {
        let mut w = World {
            x: n.f32()?,
            y: n.f32()?,
            yaw: n.f64()?,
            width: n.f32()?,
            length: n.f32()?,
            solid,
            measured: 0,
            walls,
            res: n.f32()?,
            middle: (n.i32()?, n.i32()?),
            first: (n.i32()?, n.i32()?),
            side: n.i32()?,
            cells,
            stood: Vec::new(),
        };
        let measured = n.i32()?;
        if measured < 0 || measured as usize > solid.len() / 2 {
            return None;
        }
        w.measured = 2 * measured as usize;
        for _ in 0..n.i32()? {
            w.stood.push((n.f32()?, n.f32()?, n.f64()? as f32));
        }
        let is_whole = w.res > 0.0 && (0..=4096).contains(&w.side) && cells.len() == (w.side * w.side) as usize;
        is_whole.then_some(w)
    }

    pub fn turn_touches(&self, w: f32, margin: f32) -> bool {
        if w == 0.0 {
            return false;
        }
        let near = self.near(margin);
        let yaw = self.yaw as f32;
        let side: f32 = if w > 0.0 { 1.0 } else { -1.0 };
        (1..=TURN_STEPS).any(|k| {
            let turned = side * (radians((k * TURN_STEP_DEG) as f64) as f32);
            self.comes_nearer(&near, self.x, self.y, yaw + turned, margin)
        })
    }

    pub fn curve_touches(&self, v: f32, w: f32, sec: f32, steps: i32, margin: f32) -> bool {
        let near = self.near(margin + v * sec);
        let yaw = self.yaw as f32;
        (1..=steps).any(|step| {
            let t = sec * step as f32 / steps as f32;
            let middle = yaw + w * t / 2.0;
            self.comes_nearer(&near, self.x + v * t * cos(middle), self.y + v * t * sin(middle), yaw + w * t, margin)
        })
    }

    /// Straight back (`way` -1) or ahead (1) over floor seen free and nearer to nothing. Nothing: the cells were not sent.
    pub fn is_straight_free(&self, way: f32, margin: f32) -> Option<bool> {
        if self.side == 0 {
            return None;
        }
        let yaw = self.yaw as f32;
        // Only straight ahead, what is merely supposed may be passed nearer.
        let (guessed, near): (Vec<_>, Vec<_>) = self.near(margin + BACK_AHEAD_M).into_iter().partition(|&p| way > 0.0 && self.is_only_supposed(p));
        let (half_l, half_w) = (self.length / 2.0, self.width / 2.0);
        let probes = ((self.width / (self.res / 2.0)).ceil() as i32).max(2);
        let mut gone = BACK_STEP_M;
        while gone <= BACK_AHEAD_M + 0.001 {
            let x = self.x + way * gone * cos(yaw);
            let y = self.y + way * gone * sin(yaw);
            for i in 0..=probes {
                let side = -half_w + 2.0 * half_w * i as f32 / probes as f32;
                if !self.is_free(x + way * half_l * cos(yaw) - side * sin(yaw), y + way * half_l * sin(yaw) + side * cos(yaw)) {
                    return Some(false);
                }
            }
            if self.comes_nearer(&near, x, y, yaw, margin) || self.comes_nearer(&guessed, x, y, yaw, BESIDE_M) {
                return Some(false);
            }
            gone += BACK_STEP_M;
        }
        Some(true)
    }

    /// Compared by their numbers, as in Kotlin: the same place may stand in more than one list.
    fn is_only_supposed(&self, p: (f32, f32)) -> bool {
        let has = |all: &[f32]| all.chunks_exact(2).any(|q| q[0].to_bits() == p.0.to_bits() && q[1].to_bits() == p.1.to_bits());
        let (measured, supposed) = self.solid.split_at(self.measured);
        has(supposed) && !has(measured)
    }

    /// `BodyRoom.isBeside`: next to one of the long sides, with a little air.
    fn is_beside(&self, px: f32, py: f32) -> bool {
        let (ahead, aside) = self.seen_from_here(px, py);
        ahead.abs() <= self.length / 2.0 && aside.abs() >= self.width / 2.0 + BESIDE_M
    }

    /// `BodyRoom.isPassedTooClose`.
    fn is_passed_too_close(&self, px: f32, py: f32, gone: f32, keep: f32) -> bool {
        let (ahead, aside) = self.seen_from_here(px, py);
        let ahead = ahead - self.length / 2.0;
        ahead > 0.0 && ahead < gone && aside.abs() < keep
    }

    fn seen_from_here(&self, px: f32, py: f32) -> (f32, f32) {
        let yaw = self.yaw as f32;
        let (dx, dy) = (px - self.x, py - self.y);
        (dx * cos(yaw) + dy * sin(yaw), -dx * sin(yaw) + dy * cos(yaw))
    }

    fn near(&self, extra: f32) -> Vec<(f32, f32)> {
        let reach = hypot(self.width, self.length) / 2.0 + extra;
        let all = self.solid.chunks_exact(2).chain(self.walls.chunks_exact(2));
        all.map(|p| (p[0], p[1])).filter(|p| hypot(p.0 - self.x, p.1 - self.y) < reach).collect()
    }

    fn comes_nearer(&self, near: &[(f32, f32)], x: f32, y: f32, yaw: f32, margin: f32) -> bool {
        near.iter().any(|&(px, py)| {
            let now = self.gap(px, py, self.x, self.y, self.yaw as f32);
            let then = self.gap(px, py, x, y, yaw);
            let is_under_it = now < -PLACE_ERROR_M && hypot(px - self.x, py - self.y) < self.width.min(self.length) / 2.0;
            !is_under_it && then < margin && then < now - NEARER_M
        })
    }

    /// From the outline of the rover at (x, y) to a point; negative inside.
    fn gap(&self, px: f32, py: f32, x: f32, y: f32, yaw: f32) -> f32 {
        let (dx, dy) = (px - x, py - y);
        let ahead = (dx * cos(yaw) + dy * sin(yaw)).abs() - self.length / 2.0;
        let aside = (-dx * sin(yaw) + dy * cos(yaw)).abs() - self.width / 2.0;
        if ahead > 0.0 || aside > 0.0 {
            hypot(ahead.max(0.0), aside.max(0.0))
        } else {
            ahead.max(aside)
        }
    }

    /// A cell that was not sent, or lies outside the map, is not free.
    fn is_free(&self, x: f32, y: f32) -> bool {
        if self.stood.iter().any(|&(sx, sy, yaw)| self.gap(x, y, sx, sy, yaw) <= 0.0) {
            return true;
        }
        let gx = round(x / self.res).wrapping_add(self.middle.0).wrapping_sub(self.first.0);
        let gy = round(y / self.res).wrapping_add(self.middle.1).wrapping_sub(self.first.1);
        let inside = 0..self.side;
        inside.contains(&gx) && inside.contains(&gy) && self.cells[(gx + gy * self.side) as usize] == FREE
    }

    /// `NavigationSafetyGate.wouldTouch`. The straight part is worked out in doubles, as in Kotlin.
    fn would_touch(&self, v: f32, w: f32) -> bool {
        if w.abs() > STRAIGHT_RAD_S && self.curve_touches(v, w, LOOK_AHEAD_S, LOOK_AHEAD_STEPS, PLACE_ERROR_M) {
            return true;
        }
        let keep = self.width / 2.0 + PLACE_ERROR_M;
        // What is only supposed behind a thing may be nearer to a rover going exactly straight on.
        let is_straight = w == 0.0;
        let keep_supposed = if is_straight { keep.min(self.width / 2.0 + BESIDE_M) } else { keep };
        let (measured, supposed) = self.solid.split_at(self.measured);
        let all = || {
            let with = |points: &'a [f32], keep: f32| points.chunks_exact(2).map(move |p| (p[0], p[1], keep));
            with(measured, keep).chain(with(supposed, keep_supposed))
        };
        if is_straight && all().any(|(px, py, keep)| self.is_passed_too_close(px, py, v * LOOK_AHEAD_S, keep)) {
            return true;
        }
        let near: Vec<(f32, f32, f32)> =
            all().filter(|&(px, py, keep)| hypot(px - self.x, py - self.y) < keep + v * LOOK_AHEAD_S && !(is_straight && self.is_beside(px, py))).collect();
        (1..=LOOK_AHEAD_STEPS).any(|step| {
            let t = LOOK_AHEAD_S * step as f32 / LOOK_AHEAD_STEPS as f32;
            let heading = self.yaw + (w * t / 2.0) as f64;
            let x = self.x as f64 + (v * t) as f64 * heading.cos();
            let y = self.y as f64 + (v * t) as f64 * heading.sin();
            near.iter().any(|&(ox, oy, keep)| {
                let then = (ox as f64 - x).hypot(oy as f64 - y);
                then < keep as f64 && then < hypot(ox - self.x, oy - self.y) as f64 - 0.002
            })
        })
    }
}

const MAX_BLIND_TURN_MS: i64 = 5_000;
const BLIND_TICK_MS: i64 = 100;
const SEES_AGAIN_MS: i64 = 500;
const STALE_MS: i64 = 1_000;
const SPOT_MPS: f32 = 0.05;
const LOOK_AHEAD_S: f32 = 0.6;
const LOOK_AHEAD_STEPS: i32 = 4;
const STRAIGHT_RAD_S: f32 = 0.1;

// What the verdict is; the same order as `NavigationSafetyGate.Held` in Kotlin.
const HELD_ESTOP: i32 = 0;
const HELD_LINK: i32 = 1;
const HELD_STILL: i32 = 2;
const HELD_LOST: i32 = 3;
const HELD_UNTRUSTED: i32 = 4;
const HELD_STALE: i32 = 5;
const VETTED: i32 = 6;

// The order of `SafetyGateAction`.
const ALLOW: i32 = 0;
const SLOW: i32 = 1;
const STOP: i32 = 2;
const ESTOP: i32 = 3;

// Why, one bit each.
const BY_SAFETY_STATE: i32 = 1;
const BY_OBJECTS: i32 = 2;
const BY_BESIDE: i32 = 4;
const BY_BEHIND: i32 = 8;
const BY_NO_ROOM: i32 = 16;

/// The forward limits of `SafetyState`.
struct Limits {
    is_caution: bool,
    speed: f32,
    is_forward_blocked: bool,
    forward: f32,
}

impl Limits {
    fn of(n: &mut Numbers) -> Option<Self> {
        Some(Limits { is_caution: n.flag()?, speed: n.f32()?, is_forward_blocked: n.flag()?, forward: n.f32()? })
    }

    fn forward(&self, v: f32) -> f32 {
        if v <= 0.0 {
            v
        } else if self.is_forward_blocked {
            0.0
        } else if self.forward < v {
            self.forward
        } else {
            v
        }
    }

    fn caution(&self, v: f32) -> f32 {
        if self.is_caution {
            within(v, -self.speed, self.speed)
        } else {
            v
        }
    }
}

/// `SemanticSafetyPolicy`.
struct Policy {
    base_m: f32,
    reaction_s: f32,
    brake: f32,
    person_extra_m: f32,
    object_margin_m: f32,
    person_margin_m: f32,
    max_half_width_m: f32,
    max_age_ms: i64,
    min_slow: f32,
    unknown_bearing_deg: f32,
    unknown_speed: f32,
}

impl Policy {
    fn of(n: &mut Numbers) -> Option<Self> {
        Some(Policy {
            base_m: n.f32()?,
            reaction_s: n.f32()?,
            brake: n.f32()?,
            person_extra_m: n.f32()?,
            object_margin_m: n.f32()?,
            person_margin_m: n.f32()?,
            max_half_width_m: n.f32()?,
            max_age_ms: n.i64()?,
            min_slow: n.f32()?,
            unknown_bearing_deg: n.f32()?,
            unknown_speed: n.f32()?,
        })
    }

    fn base(&self, is_person: bool) -> f32 {
        self.base_m + if is_person { self.person_extra_m } else { 0.0 }
    }

    fn stop_distance(&self, speed: f32, is_person: bool) -> f32 {
        let v = if speed < 0.0 { 0.0 } else { speed };
        self.base(is_person) + v * self.reaction_s + v * v / (2.0 * self.brake)
    }

    fn slow_band_speed(&self, distance: f32, is_person: bool) -> f32 {
        let c = distance / 2.0 - self.base(is_person);
        if c <= 0.0 {
            return 0.0;
        }
        let k = 1.0 / (2.0 * self.brake);
        let t = self.reaction_s;
        let v = (-t + (t * t + 4.0 * k * c).sqrt()) / (2.0 * k);
        if v.is_finite() && v > 0.0 {
            v
        } else {
            0.0
        }
    }
}

/// Something the camera recognized.
struct Thing {
    age_ms: i64,
    is_person: bool,
    bearing_deg: f32,
    /// Ahead and to the left of the camera, when known.
    at: Option<(f32, f32)>,
    width_m: f32,
}

impl Thing {
    fn all(n: &mut Numbers) -> Option<Vec<Self>> {
        let mut out = Vec::new();
        while n.left() > 0 {
            out.push(Thing {
                age_ms: n.i64()?,
                is_person: n.flag()?,
                bearing_deg: n.f32()?,
                at: n.maybe(|n| Some((n.f32()?, n.f32()?)))?,
                width_m: n.f32()?,
            });
        }
        Some(out)
    }
}

/// What a thing means for driving on: 0 nothing, 1 slow since its distance is unknown, 2 stop, 3 slow;
/// then its distance ahead, the stop distance and the speed that is allowed.
type Meaning = [f32; 4];

fn things_ahead(v: f32, width: f32, things: &[Thing], p: &Policy) -> (bool, Option<f32>, Vec<Meaning>) {
    let mut stop = false;
    let mut limit: Option<f32> = None;
    let mut slow = |to: f32| {
        limit = Some(limit.map_or(to, |l| if to < l { to } else { l }));
    };
    let meanings = things
        .iter()
        .map(|o| {
            let nothing = [0.0; 4];
            let age = o.age_ms.max(0);
            if age > p.max_age_ms {
                return nothing;
            }
            let Some((x, y)) = o.at else {
                if o.bearing_deg.abs() <= p.unknown_bearing_deg {
                    slow(p.unknown_speed);
                    return [1.0, 0.0, 0.0, 0.0];
                }
                return nothing;
            };
            let corridor = width / 2.0 + if o.is_person { p.person_margin_m } else { p.object_margin_m };
            if y.abs() - within(o.width_m / 2.0, 0.0, p.max_half_width_m) > corridor {
                return nothing;
            }
            let ahead = x - v * (age as f32 / 1000.0);
            let d_stop = p.stop_distance(v, o.is_person);
            if ahead <= d_stop {
                stop = true;
                [2.0, ahead, d_stop, 0.0]
            } else if ahead <= 2.0 * d_stop {
                let speed = p.slow_band_speed(ahead, o.is_person);
                let allowed = if speed > p.min_slow { speed } else { p.min_slow };
                slow(allowed);
                [3.0, ahead, d_stop, allowed]
            } else {
                nothing
            }
        })
        .collect();
    (stop, limit, meanings)
}

/// How long it has turned without seeing anything; the gate knows it from tick to tick.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Blind {
    turn_ms: i64,
    last_at_ms: i64,
    sees_since_ms: Option<i64>,
}

/// One command and all the gate looks at.
struct Asked<'a> {
    is_estop: bool,
    is_connected: bool,
    holds_still: bool,
    is_lost: bool,
    is_untrusted: bool,
    v: f32,
    w: f32,
    is_manual: bool,
    is_blind_source: bool,
    is_nothing_to_follow: bool,
    has_vision_problem: bool,
    now_ms: i64,
    world_age_ms: i64,
    blind: Blind,
    limits: Limits,
    policy: Policy,
    world: World<'a>,
    things: Vec<Thing>,
}

struct Verdict {
    kind: i32,
    action: i32,
    v: f32,
    w: f32,
    why: i32,
    blind: Blind,
    meanings: Vec<Meaning>,
}

impl<'a> Asked<'a> {
    fn of(n: &mut Numbers, things: &mut Numbers, solid: &'a [f32], walls: &'a [f32], cells: &'a [u8]) -> Option<Self> {
        let asked = Asked {
            is_estop: n.flag()?,
            is_connected: n.flag()?,
            holds_still: n.flag()?,
            is_lost: n.flag()?,
            is_untrusted: n.flag()?,
            v: n.f32()?,
            w: n.f32()?,
            is_manual: n.flag()?,
            is_blind_source: n.flag()?,
            is_nothing_to_follow: n.flag()?,
            has_vision_problem: n.flag()?,
            now_ms: n.i64()?,
            world_age_ms: n.i64()?,
            blind: Blind { turn_ms: n.i64()?, last_at_ms: n.i64()?, sees_since_ms: n.maybe(Numbers::i64)? },
            limits: Limits::of(n)?,
            policy: Policy::of(n)?,
            world: World::of(n, solid, walls, cells)?,
            things: Thing::all(things)?,
        };
        (n.left() == 0).then_some(asked)
    }

    fn may_turn_blind(&self) -> bool {
        self.is_nothing_to_follow
            && !self.has_vision_problem
            && self.v == 0.0
            && self.w != 0.0
            && self.is_blind_source
            && self.blind.turn_ms < MAX_BLIND_TURN_MS
            && !self.world.turn_touches(self.w, PLACE_ERROR_M)
    }

    /// Nothing: something was needed that was not sent.
    fn vet(&self) -> Option<Verdict> {
        // Every end before the geometry was looked at ends the time of sight.
        let mut blind = Blind { sees_since_ms: None, ..self.blind };
        let held = |kind: i32, blind: Blind| {
            let action = if kind == HELD_ESTOP { ESTOP } else { STOP };
            Some(Verdict { kind, action, v: 0.0, w: 0.0, why: 0, blind, meanings: Vec::new() })
        };
        if self.is_estop {
            return held(HELD_ESTOP, blind);
        }
        if !self.is_connected {
            return held(HELD_LINK, blind);
        }
        if self.holds_still {
            return held(HELD_STILL, blind);
        }
        if self.is_lost {
            return held(HELD_LOST, blind);
        }
        if !self.is_untrusted {
            let since = self.blind.sees_since_ms.unwrap_or(self.now_ms);
            blind.sees_since_ms = Some(since);
            if self.now_ms - since >= SEES_AGAIN_MS {
                blind.turn_ms = 0;
            }
        } else if self.may_turn_blind() {
            blind.turn_ms += (self.now_ms - blind.last_at_ms).clamp(0, BLIND_TICK_MS);
            blind.last_at_ms = self.now_ms;
        } else {
            return held(HELD_UNTRUSTED, blind);
        }
        if self.world_age_ms > STALE_MS {
            return held(HELD_STALE, blind);
        }

        let mut v = self.limits.caution(self.v);
        let mut w = self.w;
        let mut action = if self.limits.is_caution { SLOW } else { ALLOW };
        let mut why = if self.limits.is_caution { BY_SAFETY_STATE } else { 0 };
        let mut meanings = vec![[0.0; 4]; self.things.len()];

        let forward = self.limits.forward(v);
        if forward != v {
            v = forward;
            action = if forward == 0.0 { STOP } else { SLOW };
            why |= BY_SAFETY_STATE;
        } else if self.limits.is_forward_blocked && v == 0.0 {
            action = STOP;
        }

        if v > 0.0 {
            let (stop, limit, found) = things_ahead(v, self.world.width, &self.things, &self.policy);
            meanings = found;
            if stop {
                v = 0.0;
                action = STOP;
                why |= BY_OBJECTS;
            } else if let Some(l) = limit.filter(|&l| l < v) {
                v = if l < 0.0 { 0.0 } else { l };
                if action == ALLOW {
                    action = SLOW;
                }
                why |= BY_OBJECTS;
            }
        }

        if !self.is_manual {
            if v > 0.0 && self.world.would_touch(v, w) {
                v = 0.0;
                action = STOP;
                why |= BY_BESIDE;
            }
            if v < 0.0 && !self.world.is_straight_free(-1.0, PLACE_ERROR_M)? {
                v = 0.0;
                action = STOP;
                why |= BY_BEHIND;
            }
            if w != 0.0 && v.abs() < SPOT_MPS && self.world.turn_touches(w, PLACE_ERROR_M) {
                v = 0.0;
                w = 0.0;
                action = STOP;
                why |= BY_NO_ROOM;
            }
        }
        Some(Verdict { kind: VETTED, action, v, w, why, blind, meanings })
    }
}

/// kind, action, v, w, why, then what the gate has to know next time, then four numbers for each thing.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeGate_vet0(
    env: Env, _this: Object, numbers: Object, things: Object, solid: Object, walls: Object, cells: Object,
) -> Object {
    answer(env, |java: &Java| {
        let (solid, walls) = (places(java.floats(solid)?)?, places(java.floats(walls)?)?);
        let cells = java.bytes(cells)?;
        let (mut n, mut things) = (Numbers::of(java.doubles(numbers)?)?, Numbers::of(java.doubles(things)?)?);
        let asked = Asked::of(&mut n, &mut things, &solid, &walls, &cells)?;
        let r = asked.vet()?;
        let since = r.blind.sees_since_ms;
        let mut out = vec![r.kind as f64, r.action as f64, r.v as f64, r.w as f64, r.why as f64];
        out.extend([r.blind.turn_ms as f64, r.blind.last_at_ms as f64, number(since.is_some()), since.unwrap_or(0) as f64]);
        // One that was held was never looked at so far; the answer has the same size all the same.
        for i in 0..asked.things.len() {
            out.extend(r.meanings.get(i).copied().unwrap_or([0.0; 4]).map(|m| m as f64));
        }
        Some(java.new_doubles(&out))
    })
}

// Which command counts; the same order as `CommandArbiter.Choice` in Kotlin.
const HARDWARE_ESTOP: i32 = 0;
const SAFETY_FAULT: i32 = 1;
const COMM_FAILURE: i32 = 2;
const MANUAL_ESTOP: i32 = 3;
const LOCALIZATION_LOST: i32 = 4;
const MANUAL: i32 = 5;
const AUTONOMOUS_STOP: i32 = 6;
const AUTONOMOUS: i32 = 7;
const IDLE: i32 = 8;

/// The choice and the forward speed of the command, when one was chosen.
fn arbitrate(n: &mut Numbers) -> Option<(i32, f32)> {
    let hardware_estop = n.flag()?;
    let is_fault = n.flag()?;
    let is_connected = n.flag()?;
    let is_lost = n.flag()?;
    let manual_estop = n.flag()?;
    let manual = n.maybe(Numbers::f32)?;
    let autonomous = n.maybe(|n| Some((n.f32()?, n.f32()?, n.flag()?)))?;
    let limits = Limits::of(n)?;
    if n.left() > 0 {
        return None;
    }
    let limited = |v: f32| limits.forward(limits.caution(v));
    Some(if hardware_estop {
        (HARDWARE_ESTOP, 0.0)
    } else if is_fault {
        (SAFETY_FAULT, 0.0)
    } else if !is_connected {
        (COMM_FAILURE, 0.0)
    } else if manual_estop {
        (MANUAL_ESTOP, 0.0)
    } else if is_lost {
        (LOCALIZATION_LOST, 0.0)
    } else if let Some(v) = manual {
        (MANUAL, limited(v))
    } else {
        match autonomous {
            Some((v, w, is_idle)) if v == 0.0 && w == 0.0 && !is_idle => (AUTONOMOUS_STOP, 0.0),
            Some((v, _, _)) => (AUTONOMOUS, limited(v)),
            None => (IDLE, 0.0),
        }
    })
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeGate_arbitrate0(env: Env, _this: Object, numbers: Object) -> Object {
    answer(env, |java: &Java| {
        let (choice, v) = arbitrate(&mut Numbers::of(java.doubles(numbers)?)?)?;
        Some(java.new_doubles(&[choice as f64, v as f64]))
    })
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// A small rover (16 by 22 cm) at the start of the drive, everything within 1 m of it seen free or nothing at all.
    pub fn world<'a>(solid: &'a [f32], cells: &'a [u8]) -> World<'a> {
        let side = (cells.len() as f64).sqrt() as i32;
        let half = side / 2;
        World {
            x: 0.0, y: 0.0, yaw: 0.0, width: 0.16, length: 0.22, solid, measured: solid.len(), walls: &[], res: 0.1,
            middle: (30, 30), first: (30 - half, 30 - half), side, cells, stood: Vec::new(),
        }
    }

    fn asked<'a>(v: f32, w: f32, world: World<'a>) -> Asked<'a> {
        Asked {
            is_estop: false,
            is_connected: true,
            holds_still: false,
            is_lost: false,
            is_untrusted: false,
            v,
            w,
            is_manual: false,
            is_blind_source: true,
            is_nothing_to_follow: false,
            has_vision_problem: false,
            now_ms: 10_000,
            world_age_ms: 0,
            blind: Blind { turn_ms: 0, last_at_ms: 0, sees_since_ms: None },
            limits: Limits { is_caution: false, speed: 1.0, is_forward_blocked: false, forward: f32::MAX },
            policy: Policy {
                base_m: 0.30,
                reaction_s: 0.5,
                brake: 0.5,
                person_extra_m: 0.30,
                object_margin_m: 0.15,
                person_margin_m: 0.30,
                max_half_width_m: 0.5,
                max_age_ms: 1_000,
                min_slow: 0.05,
                unknown_bearing_deg: 20.0,
                unknown_speed: 0.10,
            },
            world,
            things: Vec::new(),
        }
    }

    const FREE_FLOOR: [u8; 441] = [0; 441];
    const UNKNOWN_FLOOR: [u8; 441] = [2; 441];

    #[test]
    fn a_corner_does_not_turn_into_a_thing() {
        let beside = [0.074, 0.126];
        let r = asked(0.0, 0.6, world(&beside, &FREE_FLOOR)).vet().unwrap();
        assert_eq!((r.action, r.v, r.w, r.why), (STOP, 0.0, 0.0, BY_NO_ROOM));
        let r = asked(0.0, 0.6, world(&[0.3, 0.2], &FREE_FLOOR)).vet().unwrap();
        assert_eq!((r.action, r.w, r.why), (ALLOW, 0.6, 0));
        let r = asked(0.0, -0.6, world(&[0.10, 0.115], &FREE_FLOOR)).vet().unwrap();
        assert_eq!(r.w, -0.6);
    }

    #[test]
    fn a_curve_that_brings_a_corner_near_is_stopped() {
        let end = [0.05, 0.135];
        let r = asked(0.10, 1.0, world(&end, &FREE_FLOOR)).vet().unwrap();
        assert_eq!(r.v, 0.0);
        assert!(r.why & BY_BESIDE != 0);
        assert_eq!(asked(0.10, 0.0, world(&end, &FREE_FLOOR)).vet().unwrap().v, 0.10);
    }

    #[test]
    fn what_is_only_supposed_beside_it_does_not_hold_it() {
        // 2 cm beside its path, a hand ahead of its front.
        let ahead = [0.15, 0.10];
        assert_eq!(asked(0.12, 0.0, world(&ahead, &FREE_FLOOR)).vet().unwrap().v, 0.0);
        let mut supposed = world(&ahead, &FREE_FLOOR);
        supposed.measured = 0;
        assert_eq!(supposed.is_straight_free(1.0, PLACE_ERROR_M), Some(true));
        assert_eq!(asked(0.12, 0.0, supposed).vet().unwrap().v, 0.12);
        // Under 1.5 cm not even that.
        let mut supposed = world(&[0.15, 0.09], &FREE_FLOOR);
        supposed.measured = 0;
        assert_eq!(asked(0.12, 0.0, supposed).vet().unwrap().v, 0.0);
    }

    #[test]
    fn where_it_stood_itself_is_free() {
        let mut w = world(&[], &UNKNOWN_FLOOR);
        assert_eq!(w.is_straight_free(-1.0, PLACE_ERROR_M), Some(false));
        w.stood = vec![(-0.08, 0.0, 0.0)];
        assert_eq!(w.is_straight_free(-1.0, PLACE_ERROR_M), Some(true));
    }

    #[test]
    fn backwards_only_over_floor_seen_free() {
        assert_eq!(asked(-0.12, 0.0, world(&[], &FREE_FLOOR)).vet().unwrap().v, -0.12);
        let r = asked(-0.12, 0.0, world(&[], &UNKNOWN_FLOOR)).vet().unwrap();
        assert_eq!((r.action, r.v, r.why), (STOP, 0.0, BY_BEHIND));
        // Without the cells there is no answer, and no answer is no permission.
        assert!(asked(-0.12, 0.0, world(&[], &[])).vet().is_none());
    }

    #[test]
    fn every_trouble_stops_in_its_order() {
        let mut a = asked(0.2, 0.0, world(&[], &[]));
        a.world_age_ms = 1_001;
        assert_eq!(a.vet().unwrap().kind, HELD_STALE);
        a.is_untrusted = true;
        assert_eq!(a.vet().unwrap().kind, HELD_UNTRUSTED);
        a.is_lost = true;
        assert_eq!(a.vet().unwrap().kind, HELD_LOST);
        a.holds_still = true;
        assert_eq!(a.vet().unwrap().kind, HELD_STILL);
        a.is_connected = false;
        assert_eq!(a.vet().unwrap().kind, HELD_LINK);
        a.is_estop = true;
        let r = a.vet().unwrap();
        assert_eq!((r.kind, r.action, r.v, r.w), (HELD_ESTOP, ESTOP, 0.0, 0.0));
    }

    #[test]
    fn turning_blind_ends() {
        let mut a = asked(0.0, 0.6, world(&[], &[]));
        a.is_untrusted = true;
        a.is_nothing_to_follow = true;
        a.blind.turn_ms = 4_950;
        a.blind.last_at_ms = 9_000;
        let r = a.vet().unwrap();
        assert_eq!((r.kind, r.blind.turn_ms, r.blind.last_at_ms), (VETTED, 5_050, 10_000));
        a.blind = r.blind;
        assert_eq!(a.vet().unwrap().kind, HELD_UNTRUSTED);
        // Half a second of sight, and it may again.
        a.is_untrusted = false;
        a.blind.sees_since_ms = Some(9_500);
        assert_eq!(a.vet().unwrap().blind.turn_ms, 0);
    }

    #[test]
    fn a_thing_ahead_stops_or_slows() {
        let thing = |x: f32| Thing { age_ms: 0, is_person: false, bearing_deg: 0.0, at: Some((x, 0.0)), width_m: 0.1 };
        let mut a = asked(0.3, 0.0, world(&[], &[]));
        a.things = vec![thing(0.4)];
        let r = a.vet().unwrap();
        assert_eq!((r.action, r.v, r.why, r.meanings[0][0]), (STOP, 0.0, BY_OBJECTS, 2.0));
        a.things = vec![thing(0.8)];
        let r = a.vet().unwrap();
        assert!(r.action == SLOW && r.v > 0.0 && r.v < 0.3);
        a.things[0].at = None;
        assert_eq!(a.vet().unwrap().v, 0.10);
        a.things[0].age_ms = 1_001;
        assert_eq!(a.vet().unwrap().v, 0.3);
    }

    #[test]
    fn the_first_reason_to_stop_wins_among_commands() {
        let all = |flags: [f64; 5], manual: [f64; 2], autonomous: [f64; 4]| {
            let mut v = flags.to_vec();
            v.extend(manual);
            v.extend(autonomous);
            v.extend([0.0, 1.0, 0.0, f32::MAX as f64]);
            arbitrate(&mut Numbers::of(v).unwrap()).unwrap()
        };
        let drives = [1.0, 0.25, 0.5, 0.0];
        assert_eq!(all([1.0, 1.0, 0.0, 1.0, 1.0], [1.0, 0.25], drives).0, HARDWARE_ESTOP);
        assert_eq!(all([0.0, 1.0, 0.0, 1.0, 1.0], [1.0, 0.25], drives).0, SAFETY_FAULT);
        assert_eq!(all([0.0, 0.0, 0.0, 1.0, 1.0], [1.0, 0.25], drives).0, COMM_FAILURE);
        assert_eq!(all([0.0, 0.0, 1.0, 1.0, 1.0], [1.0, 0.25], drives).0, MANUAL_ESTOP);
        assert_eq!(all([0.0, 0.0, 1.0, 1.0, 0.0], [1.0, 0.25], drives).0, LOCALIZATION_LOST);
        assert_eq!(all([0.0, 0.0, 1.0, 0.0, 0.0], [1.0, 0.25], drives), (MANUAL, 0.25));
        assert_eq!(all([0.0, 0.0, 1.0, 0.0, 0.0], [0.0, 0.0], drives), (AUTONOMOUS, 0.25));
        assert_eq!(all([0.0, 0.0, 1.0, 0.0, 0.0], [0.0, 0.0], [1.0, 0.0, 0.0, 0.0]).0, AUTONOMOUS_STOP);
        assert_eq!(all([0.0, 0.0, 1.0, 0.0, 0.0], [0.0, 0.0], [0.0; 4]).0, IDLE);
    }

    #[test]
    fn too_few_numbers_or_none_at_all_give_no_answer() {
        assert!(Numbers::of(vec![1.0, f64::NAN]).is_none());
        assert!(arbitrate(&mut Numbers::of(vec![0.0; 8]).unwrap()).is_none());
        assert!(World::of(&mut Numbers::of(vec![0.0; 13]).unwrap(), &[], &[], &[]).is_none());
    }
}
