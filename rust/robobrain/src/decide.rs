//! When the rover turns, stops or goes back: `BackingOff`, `BlindStarts`, `RefusedWays`, `SteerInSteps`,
//! `DifferentialDriveController`, `HoldStill` and `LosingSight`. Each keeps in Kotlin what it remembers; it comes in with every
//! call and goes out again as it is afterwards. All of it only proposes: the arbiter and the gate come later. The gate goes
//! by `HoldStill` though, so there Kotlin looks again before it lets the rover go on.
//! `TurnSteps` and `LookAround` are in `turns`, asked for the same way.

use crate::gate::{cos, number, places, sin, Numbers, World, PLACE_ERROR_M};
use crate::jni::{answer, Env, Java, Object};
use crate::math::{hypot, radians, remainder, within};
use crate::turns;
use std::f64::consts::PI;

/// The numbers of an answer; a value that may be missing goes as a flag and the value.
#[derive(Default)]
pub struct Out(pub Vec<f64>);

impl Out {
    pub fn put(&mut self, v: f64) {
        self.0.push(v);
    }

    pub fn f32(&mut self, v: f32) {
        self.put(v as f64);
    }

    pub fn i64(&mut self, v: i64) {
        self.put(v as f64);
    }

    pub fn flag(&mut self, v: bool) {
        self.put(number(v));
    }

    pub fn maybe(&mut self, v: Option<i64>) {
        self.flag(v.is_some());
        self.i64(v.unwrap_or(0));
    }
}

fn degrees_apart(a: f32, b: f32) -> f64 {
    remainder((a - b) as f64, 360.0).abs()
}

// ---- BackingOff ----

// The order of `BackingOff.Doing`.
const NOTHING: i32 = 0;
const SETTLING: i32 = 1;
const GOING_BACK: i32 = 2;
const GOING_ON: i32 = 3;
const NO_ROOM: i32 = 4;

// What to command.
const AS_WANTED: i32 = 0;
const STAND: i32 = 1;
const BACK: i32 = 2;
const AHEAD: i32 = 3;

const BACK_MPS: f32 = 0.12;
const MAX_BACK_M: f32 = 0.12;
const MAX_ON_M: f32 = 0.30;
const BLIND_MS: f32 = 700.0;
/// Ahead it sees where it goes, and the duty of weak motors has to be found in this time.
const ON_BLIND_MS: f32 = 2_200.0;
/// At least so far once it goes back.
const LEAST_BACK_M: f32 = 0.04;
const SETTLE_MS: i64 = 400;
const PATIENCE_MS: i64 = 1_000;
const MAX_TICK_MS: i64 = 500;
const TURNED_DEG: f64 = 15.0;
const DRIVEN_ON_M: f32 = 0.05;
/// More than it rolls on by itself after a stop.
const DRIVEN_AWAY_M: f32 = 0.10;
const SPARE_M: f32 = 0.01;
const SAME_START_M: f32 = 0.25;
const MAX_BACK_STARTS: usize = 4;
const REMEMBER_STARTS_MS: i64 = 30_000;

/// Going on ahead, since back was no room.
struct GoingOn {
    from_back_m: f32,
    commanded_ms: i64,
    furthest_m: f32,
}

/// One time of going back, from its start until the rover has turned or driven on.
struct Way {
    x: f32,
    y: f32,
    yaw_deg: f32,
    commanded_ms: i64,
    furthest_m: f32,
    is_used_up: bool,
    ahead: Option<GoingOn>,
}

impl Way {
    fn back_m(&self, x: f32, y: f32) -> f32 {
        let yaw = radians(self.yaw_deg as f64) as f32;
        -((x - self.x) * cos(yaw) + (y - self.y) * sin(yaw))
    }
}

struct BackingOff {
    doing: i32,
    last_tick_ms: Option<i64>,
    last_motion_ms: Option<i64>,
    no_room_since_ms: Option<i64>,
    way: Option<Way>,
    /// x, y and when.
    starts: Vec<(f32, f32, i64)>,
}

/// Told to go for so long without the camera having seen it move that far.
fn is_too_long(commanded_ms: i64, moved_m: f32, blind_ms: f32) -> bool {
    commanded_ms as f32 > blind_ms + moved_m / BACK_MPS * 1_500.0
}

impl BackingOff {
    fn check(&mut self, v: f32, w: f32, yaw_deg: f32, now: i64, world: &World) -> Option<i32> {
        let since_tick = self.last_tick_ms.map(|t| now - t).filter(|d| (0..=MAX_TICK_MS).contains(d)).unwrap_or(0);
        self.last_tick_ms = Some(now);
        let was_passing = self.doing == NOTHING;
        let was_going_back = self.doing == GOING_BACK;
        let was_going_on = self.doing == GOING_ON;
        self.doing = NOTHING;
        let mut is_over = false;
        if let Some(way) = self.way.as_mut() {
            if was_going_back {
                way.commanded_ms += since_tick;
            }
            let back = way.back_m(world.x, world.y);
            way.furthest_m = way.furthest_m.max(back);
            let mut is_driven_on = false;
            if let Some(a) = way.ahead.as_mut() {
                if was_going_on {
                    a.commanded_ms += since_tick;
                }
                // What it drives by the usual commands is not part of this.
                if !was_passing {
                    a.furthest_m = a.furthest_m.max(a.from_back_m - back);
                }
                is_driven_on = a.from_back_m - back - a.furthest_m >= DRIVEN_AWAY_M;
            }
            is_over = degrees_apart(yaw_deg, way.yaw_deg) >= TURNED_DEG || is_driven_on || (way.ahead.is_none() && way.furthest_m - back >= DRIVEN_ON_M);
        }
        if is_over {
            self.way = None;
        }
        // The way ahead may look right again after the first centimetre: not to and fro on every tick.
        if let Some(way) = self.way.as_ref() {
            if was_going_back && v > 0.0 && way.ahead.is_none() && way.furthest_m < LEAST_BACK_M && way.commanded_ms <= BLIND_MS as i64 && world.is_straight_free(-1.0, PLACE_ERROR_M)? {
                self.doing = GOING_BACK;
                self.no_room_since_ms = None;
                return Some(BACK);
            }
        }

        let is_spot_turn = v == 0.0 && w != 0.0;
        // Once on the way a little more room, or it would stop and start at the limit.
        let margin = PLACE_ERROR_M + if was_going_back || was_going_on { SPARE_M } else { 0.0 };
        if !is_spot_turn || !world.turn_touches(w, margin) {
            return Some(self.pass(v, w, now));
        }

        let mut way = match self.way.take() {
            Some(way) => way,
            None => {
                if self.last_motion_ms.is_some_and(|t| (0..SETTLE_MS).contains(&(now - t))) {
                    self.doing = SETTLING;
                    return Some(STAND);
                }
                if !self.may_start(world, now) || !(world.is_straight_free(-1.0, PLACE_ERROR_M)? || world.is_straight_free(1.0, PLACE_ERROR_M)?) {
                    return Some(self.no_room(now));
                }
                self.starts.push((world.x, world.y, now));
                Way { x: world.x, y: world.y, yaw_deg, commanded_ms: 0, furthest_m: 0.0, is_used_up: false, ahead: None }
            }
        };
        if way.furthest_m >= MAX_BACK_M || is_too_long(way.commanded_ms, way.furthest_m, BLIND_MS) {
            way.is_used_up = true;
        }
        let command = if way.ahead.is_none() && !way.is_used_up && world.is_straight_free(-1.0, PLACE_ERROR_M)? {
            self.doing = GOING_BACK;
            self.no_room_since_ms = None;
            BACK
        } else if !world.turn_touches(w, PLACE_ERROR_M) {
            self.pass(v, w, now)
        } else {
            self.go_on(&mut way, world, now)?
        };
        self.way = Some(way);
        Some(command)
    }

    fn go_on(&mut self, way: &mut Way, world: &World, now: i64) -> Option<i32> {
        let back = way.back_m(world.x, world.y);
        let a = way.ahead.get_or_insert(GoingOn { from_back_m: back, commanded_ms: 0, furthest_m: 0.0 });
        let is_used_up = a.furthest_m >= MAX_ON_M || is_too_long(a.commanded_ms, a.furthest_m, ON_BLIND_MS);
        if is_used_up || !world.is_straight_free(1.0, PLACE_ERROR_M)? {
            return Some(self.no_room(now));
        }
        self.doing = GOING_ON;
        self.no_room_since_ms = None;
        Some(AHEAD)
    }

    fn pass(&mut self, v: f32, w: f32, now: i64) -> i32 {
        self.no_room_since_ms = None;
        if v != 0.0 || w != 0.0 {
            self.last_motion_ms = Some(now);
        }
        AS_WANTED
    }

    fn may_start(&mut self, world: &World, now: i64) -> bool {
        self.starts.retain(|s| (0..=REMEMBER_STARTS_MS).contains(&(now - s.2)));
        self.starts.iter().filter(|s| hypot(world.x - s.0, world.y - s.1) < SAME_START_M).count() < MAX_BACK_STARTS
    }

    fn no_room(&mut self, now: i64) -> i32 {
        self.doing = NO_ROOM;
        self.no_room_since_ms = self.no_room_since_ms.or(Some(now));
        STAND
    }
}

fn back_off(n: &mut Numbers, solid: &[f32], walls: &[f32], cells: &[u8]) -> Option<Out> {
    let (v, w, yaw_deg, now) = (n.f32()?, n.f32()?, n.f32()?, n.i64()?);
    let mut b = BackingOff {
        doing: n.i32()?,
        last_tick_ms: n.maybe(Numbers::i64)?,
        last_motion_ms: n.maybe(Numbers::i64)?,
        no_room_since_ms: n.maybe(Numbers::i64)?,
        way: n.maybe(|n| {
            Some(Way {
                x: n.f32()?,
                y: n.f32()?,
                yaw_deg: n.f32()?,
                commanded_ms: n.i64()?,
                furthest_m: n.f32()?,
                is_used_up: n.flag()?,
                ahead: n.maybe(|n| Some(GoingOn { from_back_m: n.f32()?, commanded_ms: n.i64()?, furthest_m: n.f32()? }))?,
            })
        })?,
        starts: Vec::new(),
    };
    let world = World::of(n, solid, walls, cells)?;
    while n.left() > 0 {
        b.starts.push((n.f32()?, n.f32()?, n.i64()?));
    }
    let command = b.check(v, w, yaw_deg, now, &world)?;

    let mut out = Out::default();
    out.put(command as f64);
    out.put(b.doing as f64);
    out.maybe(b.last_tick_ms);
    out.maybe(b.last_motion_ms);
    out.maybe(b.no_room_since_ms);
    out.flag(b.way.is_some());
    let way = b.way.unwrap_or(Way { x: 0.0, y: 0.0, yaw_deg: 0.0, commanded_ms: 0, furthest_m: 0.0, is_used_up: false, ahead: None });
    out.f32(way.x);
    out.f32(way.y);
    out.f32(way.yaw_deg);
    out.i64(way.commanded_ms);
    out.f32(way.furthest_m);
    out.flag(way.is_used_up);
    out.flag(way.ahead.is_some());
    let ahead = way.ahead.unwrap_or(GoingOn { from_back_m: 0.0, commanded_ms: 0, furthest_m: 0.0 });
    out.f32(ahead.from_back_m);
    out.i64(ahead.commanded_ms);
    out.f32(ahead.furthest_m);
    for s in &b.starts {
        out.f32(s.0);
        out.f32(s.1);
        out.i64(s.2);
    }
    Some(out)
}

/// `BackingOff.needsOtherWay`: a second without room is over.
fn needs_other_way(n: &mut Numbers) -> Option<Out> {
    let waited = -n.i64()? + n.i64()?;
    let mut out = Out::default();
    out.flag(!(0..PATIENCE_MS).contains(&waited));
    Some(out)
}

// ---- BlindStarts ----

const MAX_BLIND_STARTS: i64 = 2;
const MORE_BLIND_STARTS: i64 = 3;
const BLIND_PAUSE_MS: i64 = 3_000;
const DRIVING_GAP_MS: i64 = 300;
const SAME_PLACE_M: f32 = 0.08;
const SAME_HEADING_DEG: f64 = 15.0;

/// A heading in which it started without knowing the way.
struct Tried {
    yaw_deg: f32,
    starts: i64,
    last_ms: i64,
    /// When it last drove in this direction; nothing once it stopped or left it.
    driving_at_ms: Option<i64>,
}

impl Tried {
    fn is_same(&self, yaw_deg: f32) -> bool {
        degrees_apart(self.yaw_deg, yaw_deg) <= SAME_HEADING_DEG
    }

    /// It may start here again although the allowance is used up: only over floor that was seen free (`is_floor_seen`).
    fn is_let_go(&self, is_floor_seen: bool, now: i64) -> bool {
        let most = MAX_BLIND_STARTS + MORE_BLIND_STARTS;
        is_floor_seen
            && if is_recent(self.driving_at_ms, now) {
                self.starts <= most
            } else {
                self.starts < most && !(0..BLIND_PAUSE_MS).contains(&(now - self.last_ms))
            }
    }
}

fn is_recent(driving_at_ms: Option<i64>, now: i64) -> bool {
    driving_at_ms.is_some_and(|t| (0..=DRIVING_GAP_MS).contains(&(now - t)))
}

/// Asked whether the allowance is used up here, or told (`is_note`) what the rover does now. The first of the three flags
/// says whether the floor ahead was seen free, or whether it drives forward.
fn blind_starts(n: &mut Numbers, is_note: bool) -> Option<Out> {
    let (x, y, yaw, now) = (n.f32()?, n.f32()?, n.f32()?, n.i64()?);
    let (first, is_allowance, is_measured_free) = (n.flag()?, n.flag()?, n.flag()?);
    let mut place = (n.f32()?, n.f32()?);
    let mut driving_at_ms = n.maybe(Numbers::i64)?;
    let mut tried = Vec::new();
    while n.left() > 0 {
        tried.push(Tried { yaw_deg: n.f32()?, starts: n.i64()?, last_ms: n.i64()?, driving_at_ms: n.maybe(Numbers::i64)? });
    }
    let mut is_used_up = false;
    if is_note {
        let drives = first;
        if is_measured_free {
            tried.retain(|t| !t.is_same(yaw));
        }
        if drives && is_allowance && !is_recent(driving_at_ms, now) && !tried.iter().any(|t| t.is_same(yaw)) {
            tried.push(Tried { yaw_deg: yaw, starts: 0, last_ms: 0, driving_at_ms: None });
        }
        for t in &mut tried {
            if !drives || !t.is_same(yaw) {
                t.driving_at_ms = None;
                continue;
            }
            // Coming in a curve from another direction is a start in this one.
            if is_allowance && !is_recent(t.driving_at_ms, now) {
                t.starts += 1;
            }
            t.last_ms = now;
            t.driving_at_ms = Some(now);
        }
        driving_at_ms = drives.then_some(now);
    } else {
        if hypot(x - place.0, y - place.1) > SAME_PLACE_M {
            tried.clear();
            place = (x, y);
        }
        is_used_up = tried.iter().any(|t| t.is_same(yaw) && t.starts >= MAX_BLIND_STARTS && !t.is_let_go(first, now));
    }
    let mut out = Out::default();
    out.flag(is_used_up);
    out.f32(place.0);
    out.f32(place.1);
    out.maybe(driving_at_ms);
    for t in &tried {
        out.f32(t.yaw_deg);
        out.i64(t.starts);
        out.i64(t.last_ms);
        out.maybe(t.driving_at_ms);
    }
    Some(out)
}

// ---- RefusedWays ----

const REFUSED_PATIENCE_MS: i64 = 1_000;
const CLOSED_MS: i64 = 8_000;
const TURNING_DEG: f64 = 5.0;

/// Asked whether the way the rover faces is closed, or told (`is_note`) what became of its command.
fn refused_ways(n: &mut Numbers, is_note: bool) -> Option<Out> {
    let (x, y, yaw, now, is_refused) = (n.f32()?, n.f32()?, n.f32()?, n.i64()?, n.flag()?);
    let mut place = (n.f32()?, n.f32()?);
    let mut since = n.maybe(Numbers::i64)?;
    let mut since_yaw = n.f32()?;
    // Heading and until when.
    let mut closed: Vec<(f32, i64)> = Vec::new();
    while n.left() > 0 {
        closed.push((n.f32()?, n.i64()?));
    }
    let mut is_closed = false;
    if is_note {
        match since {
            _ if !is_refused => since = None,
            Some(s) if now >= s && degrees_apart(since_yaw, yaw) <= TURNING_DEG => {
                if now - s >= REFUSED_PATIENCE_MS {
                    closed.push((yaw, now + CLOSED_MS));
                    since = None;
                }
            }
            _ => {
                since = Some(now);
                since_yaw = yaw;
            }
        }
    } else {
        if hypot(x - place.0, y - place.1) > SAME_PLACE_M {
            closed.clear();
            since = None;
            place = (x, y);
        }
        closed.retain(|c| (c.1 - CLOSED_MS..=c.1).contains(&now));
        is_closed = closed.iter().any(|c| degrees_apart(c.0, yaw) <= SAME_HEADING_DEG);
    }
    let mut out = Out::default();
    out.flag(is_closed);
    out.f32(place.0);
    out.f32(place.1);
    out.maybe(since);
    out.f32(since_yaw);
    for c in &closed {
        out.f32(c.0);
        out.i64(c.1);
    }
    Some(out)
}

// ---- SteerInSteps ----

const MIN_WHEEL_MPS: f32 = 45.0 / 255.0;
/// `SteerInSteps.MAX_TURN_RAD_S`.
const MAX_TURN_RAD_S: f32 = 2.0;
const TICK_S: f32 = 0.1;
const SEEN_AFTER_MS: i64 = 250;
const DEAD_BAND_RAD: f32 = 0.12;

fn steer(n: &mut Numbers) -> Option<Out> {
    let (v, heading, yaw, yaw_at, track) = (n.f32()?, n.f32()?, n.f32()?, n.i64()?, n.f32()?);
    // When and how far it was told to turn, the oldest first.
    let mut sent: Vec<(i64, f32)> = Vec::new();
    while n.left() > 0 {
        sent.push((n.i64()?, n.f32()?));
    }
    let seen = sent.iter().take_while(|s| !(0..=SEEN_AFTER_MS).contains(&(yaw_at - s.0))).count();
    sent.drain(..seen);
    let mut pending = 0.0f32;
    for s in &sent {
        pending += s.1;
    }
    let error = remainder((heading - yaw - pending) as f64, 2.0 * PI) as f32;
    let fastest = (2.0 * v / track).min(MAX_TURN_RAD_S);
    let per_tick = (MIN_WHEEL_MPS / track).max(fastest) * TICK_S;
    let mut rate = 0.0f32;
    if error.abs() >= DEAD_BAND_RAD.max(per_tick * 0.6) {
        let side: f32 = if error > 0.0 { 1.0 } else { -1.0 };
        sent.push((yaw_at, side * per_tick));
        rate = side * fastest;
    }
    let mut out = Out::default();
    out.f32(rate);
    for s in &sent {
        out.i64(s.0);
        out.f32(s.1);
    }
    Some(out)
}

// ---- DifferentialDriveController ----

const MIN_TURN_RAD: f32 = 0.30;
const MIN_TURN_ASIDE_RAD: f32 = 0.09;
const MIN_DRIVE_MPS: f32 = 0.06;
const SPOT_RAD_S: f32 = 0.60;

// What a motion is: the path is empty, the goal is reached, or drive.
const EMPTY_PATH: i32 = 0;
const GOAL_REACHED: i32 = 1;
const DRIVE: i32 = 2;

// The order of `MotionDirection`.
const STOP: i32 = 0;
const FORWARD: i32 = 1;
const TURN_LEFT: i32 = 3;
const TURN_RIGHT: i32 = 4;
const ARC_LEFT: i32 = 5;
const ARC_RIGHT: i32 = 6;

fn angle(y: f32, x: f32) -> f32 {
    (y as f64).atan2(x as f64) as f32
}

/// `normalizeAngleRad`. So far round no heading ever is; and there the steps would get lost in the rounding.
fn normalize(angle: f32) -> Option<f32> {
    if angle.abs() > 1_000.0 {
        return None;
    }
    let round = (2.0 * PI) as f32;
    let mut a = angle;
    while a as f64 > PI {
        a -= round;
    }
    while (a as f64) < -PI {
        a += round;
    }
    Some(a)
}

fn to_segment(p: (f32, f32), a: (f32, f32), b: (f32, f32)) -> f32 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let length2 = dx * dx + dy * dy;
    if length2 == 0.0 {
        return hypot(p.0 - a.0, p.1 - a.1);
    }
    let t = within(((p.0 - a.0) * dx + (p.1 - a.1) * dy) / length2, 0.0, 1.0);
    hypot(p.0 - (a.0 + t * dx), p.1 - (a.1 + t * dy))
}

/// The first place of the path far enough ahead, never one the rover has passed.
fn look_ahead(path: &[f32], rover: (f32, f32), distance: f32) -> Option<(f32, f32)> {
    let p: Vec<(f32, f32)> = path.chunks_exact(2).map(|c| (c[0], c[1])).collect();
    let last = *p.last()?;
    let mut nearest = 0;
    let mut nearest_m = f32::MAX;
    for i in 0..p.len() - 1 {
        let d = to_segment(rover, p[i], p[i + 1]);
        if d < nearest_m {
            nearest_m = d;
            nearest = i;
        }
    }
    let ahead = p.iter().skip(nearest + 1).find(|w| hypot(w.0 - rover.0, w.1 - rover.1) >= distance);
    Some(ahead.copied().unwrap_or(last))
}

fn forward_speed(max: f32, speed_limit: f32, heading_error: f32, to_goal: f32) -> f32 {
    let limit = within(speed_limit, 0.0, max);
    let v = limit * within(cos(heading_error), 0.2, 1.0) * within(to_goal / 0.80, 0.35, 1.0);
    let least = if limit < MIN_DRIVE_MPS { limit } else { MIN_DRIVE_MPS };
    if v < least {
        least
    } else {
        v
    }
}

fn motion(n: &mut Numbers, path: &[f32]) -> Option<Out> {
    let (track, max_v, max_w, distance, gain) = (n.f32()?, n.f32()?, n.f32()?, n.f32()?, n.f32()?);
    let (x, y, yaw) = (n.f32()?, n.f32()?, n.f64()? as f32);
    let (goal_x, goal_y, tolerance, speed_limit) = (n.f32()?, n.f32()?, n.f32()?, n.f32()?);
    let to_goal = hypot(goal_x - x, goal_y - y);
    let (kind, direction, v, w) = if path.is_empty() {
        (EMPTY_PATH, STOP, 0.0, 0.0)
    } else if to_goal <= tolerance {
        (GOAL_REACHED, STOP, 0.0, 0.0)
    } else {
        let target = look_ahead(path, (x, y), distance)?;
        let error = normalize(angle(target.1 - y, target.0 - x) - yaw)?;
        if error.abs() as f64 > radians(35.0) {
            if error > 0.0 {
                (DRIVE, TURN_LEFT, 0.0, SPOT_RAD_S)
            } else {
                (DRIVE, TURN_RIGHT, 0.0, -SPOT_RAD_S)
            }
        } else {
            let w = within(error * gain, -max_w, max_w);
            let direction = if w > 0.15 {
                ARC_LEFT
            } else if w < -0.15 {
                ARC_RIGHT
            } else {
                FORWARD
            };
            (DRIVE, direction, forward_speed(max_v, speed_limit, error.abs(), to_goal), w)
        }
    };
    let half = track / 2.0;
    let mut out = Out::default();
    out.put(kind as f64);
    out.put(direction as f64);
    out.f32(v);
    out.f32(w);
    out.f32(v - w * half);
    out.f32(v + w * half);
    Some(out)
}

fn speed(n: &mut Numbers) -> Option<Out> {
    let mut out = Out::default();
    out.f32(forward_speed(n.f32()?, n.f32()?, n.f32()?, n.f32()?));
    Some(out)
}

/// Nothing stands in the rover's width in this direction of the map.
fn is_open(rover: (f32, f32), direction: f32, things: &[f32], ahead_m: f32, half_width: f32) -> bool {
    !things.chunks_exact(2).any(|p| {
        let (dx, dy) = (p[0] - rover.0, p[1] - rover.1);
        let ahead = dx * cos(direction) + dy * sin(direction);
        let left = -dx * sin(direction) + dy * cos(direction);
        ahead > 0.0 && ahead < ahead_m && left.abs() <= half_width
    })
}

fn open(n: &mut Numbers, things: &[f32]) -> Option<Out> {
    let mut out = Out::default();
    out.flag(is_open((n.f32()?, n.f32()?), n.f32()?, things, n.f32()?, n.f32()?));
    Some(out)
}

/// 1 and the turn rate, or 0: nothing to turn to.
fn turn_towards(n: &mut Numbers, path: &[f32], things: &[f32]) -> Option<Out> {
    let (distance, x, y) = (n.f32()?, n.f32()?, n.f32()?);
    let (yaw, ahead_m, half_width) = (n.f64()? as f32, n.f32()?, n.f32()?);
    let target = look_ahead(path, (x, y), distance)?;
    let bearing = angle(target.1 - y, target.0 - x);
    let is_open = |direction: f32| is_open((x, y), direction, things, ahead_m, half_width);
    let offset = std::iter::once(0.0f32)
        .chain((1..=6).flat_map(|k| {
            let turned = radians(k as f64 * 10.0) as f32;
            [turned, -turned]
        }))
        .find(|&o| is_open(bearing + o));
    let mut rate = None;
    if let Some(offset) = offset {
        let error = normalize(bearing + offset - yaw)?;
        let least = if is_open(yaw) { MIN_TURN_RAD } else { MIN_TURN_ASIDE_RAD };
        if error.abs() >= least {
            rate = Some(if error > 0.0 { SPOT_RAD_S } else { -SPOT_RAD_S });
        }
    }
    let mut out = Out::default();
    out.flag(rate.is_some());
    out.f32(rate.unwrap_or(0.0));
    Some(out)
}

// ---- HoldStill ----

const HOLD_SETTLE_MS: i64 = 300;
const MIN_NEW: i64 = 2;
const REPEATED_WITHIN_MS: i64 = 10_000;

// What to go by: the safety state as it is, the same but it is the start or middle of trouble, or stand still for now.
const FREE_TO_GO: i32 = 0;
const TROUBLE: i32 = 1;
const NOT_YET: i32 = 2;

struct HoldStill {
    since: Option<i64>,
    clear_since: Option<i64>,
    last_telemetry: Option<i64>,
    last_picture: i64,
    new_telemetry: i64,
    new_pictures: i64,
    starts: Vec<i64>,
}

impl HoldStill {
    fn next(&mut self, holds: bool, is_verified: bool, telemetry: Option<i64>, picture: i64, now: i64) -> i32 {
        if holds {
            if self.since.is_none() {
                self.since = Some(now);
                self.starts.push(now);
            }
            let old = self.starts.iter().take_while(|&&s| !(0..=REPEATED_WITHIN_MS).contains(&(now - s))).count();
            self.starts.drain(..old);
            self.clear_since = None;
            return TROUBLE;
        }
        if self.since.is_none() {
            return FREE_TO_GO;
        }
        if !is_verified {
            self.clear_since = None;
            return NOT_YET;
        }
        match self.clear_since {
            Some(since) if now >= since => {
                if telemetry != self.last_telemetry {
                    self.new_telemetry += 1;
                }
                if picture != self.last_picture {
                    self.new_pictures += 1;
                }
                let settle = HOLD_SETTLE_MS << (self.starts.len() as i64 - 1).clamp(0, 3);
                if now - since >= settle && self.new_telemetry >= MIN_NEW && self.new_pictures >= MIN_NEW {
                    self.since = None;
                    return FREE_TO_GO;
                }
            }
            _ => {
                self.clear_since = Some(now);
                self.new_telemetry = 0;
                self.new_pictures = 0;
            }
        }
        self.last_telemetry = telemetry;
        self.last_picture = picture;
        NOT_YET
    }
}

fn hold_still(n: &mut Numbers) -> Option<Out> {
    let (holds, is_verified, telemetry) = (n.flag()?, n.flag()?, n.maybe(Numbers::i64)?);
    let (picture, now) = (n.i64()?, n.i64()?);
    let mut h = HoldStill {
        since: n.maybe(Numbers::i64)?,
        clear_since: n.maybe(Numbers::i64)?,
        last_telemetry: n.maybe(Numbers::i64)?,
        last_picture: n.i64()?,
        new_telemetry: n.i64()?,
        new_pictures: n.i64()?,
        starts: Vec::new(),
    };
    while n.left() > 0 {
        h.starts.push(n.i64()?);
    }
    let what = h.next(holds, is_verified, telemetry, picture, now);
    let mut out = Out::default();
    out.put(what as f64);
    out.maybe(h.since);
    out.maybe(h.clear_since);
    out.maybe(h.last_telemetry);
    out.i64(h.last_picture);
    out.i64(h.new_telemetry);
    out.i64(h.new_pictures);
    for &s in &h.starts {
        out.i64(s);
    }
    Some(out)
}

// ---- LosingSight ----

const HIGHEST_LIMIT: f32 = 0.35;
const LOWEST_LIMIT: f32 = 0.15;
const PART_OF_USUAL: f32 = 0.65;
const CLEAR_AGAIN: f32 = 1.15;
const IN_A_ROW: i64 = 2;
const LEARN_MS: f32 = 20_000.0;
const SLOW_MS: f32 = 120_000.0;
const REMEMBER_SPOTS_MS: i64 = 120_000;
const SPOT_AHEAD_M: f64 = 0.35;

/// One new picture's visibility: level, how many low and how many clear in a row, new, losing.
fn look(n: &mut Numbers) -> Option<Out> {
    let (score, since_last) = (n.f32()?, n.i64()?);
    let usual = n.maybe(Numbers::f32)?;
    let (low, clear, was_new, was_losing) = (n.i64()?, n.i64()?, n.flag()?, n.flag()?);
    let dt = since_last.clamp(0, 1_000);
    let level = match usual {
        None => score,
        Some(u) => {
            let part = -dt as f32 / if was_losing { SLOW_MS } else { LEARN_MS };
            u + (score - u) * (1.0 - (part as f64).exp() as f32)
        }
    };
    let limit = within(level * PART_OF_USUAL, LOWEST_LIMIT, HIGHEST_LIMIT);
    let low = if score < limit { low + 1 } else { 0 };
    let clear = if score > limit * CLEAR_AGAIN { clear + 1 } else { 0 };
    let starts = !was_losing && low >= IN_A_ROW;
    let ends = was_losing && clear >= IN_A_ROW;
    let mut out = Out::default();
    out.f32(level);
    out.i64(low);
    out.i64(clear);
    out.flag(was_new || starts);
    out.flag(starts || was_losing && !ends);
    Some(out)
}

/// x, y and until when of every place to remember; three more ahead of the rover when it `adds` some.
fn spots(n: &mut Numbers) -> Option<Out> {
    let (adds, x, y, yaw, now) = (n.flag()?, n.f32()? as f64, n.f32()? as f64, n.f64()?, n.i64()?);
    let mut spots: Vec<(f32, f32, i64)> = Vec::new();
    while n.left() > 0 {
        spots.push((n.f32()?, n.f32()?, n.i64()?));
    }
    if adds {
        for left in [-0.1, 0.0, 0.1] {
            let ahead_x = x + SPOT_AHEAD_M * yaw.cos() - left * yaw.sin();
            let ahead_y = y + SPOT_AHEAD_M * yaw.sin() + left * yaw.cos();
            spots.push((ahead_x as f32, ahead_y as f32, now + REMEMBER_SPOTS_MS));
        }
    }
    let mut out = Out::default();
    for s in spots.iter().filter(|s| now <= s.2) {
        out.f32(s.0);
        out.f32(s.1);
        out.i64(s.2);
    }
    Some(out)
}

/// `what`: the same numbers as in `NativeDecide.kt`.
fn decide(what: i32, n: &mut Numbers, points: &[f32], others: &[f32], cells: &[u8]) -> Option<Vec<f64>> {
    let out = match what {
        0 => back_off(n, points, others, cells),
        1 => needs_other_way(n),
        2 => blind_starts(n, false),
        3 => blind_starts(n, true),
        4 => steer(n),
        5 => refused_ways(n, false),
        6 => refused_ways(n, true),
        7 => motion(n, points),
        8 => speed(n),
        9 => turn_towards(n, points, others),
        10 => open(n, points),
        11 => hold_still(n),
        12 => look(n),
        13 => spots(n),
        14 => turns::turn_step(n),
        15 => turns::look_next(n),
        16 => turns::look_facing_blind(n),
        17 => turns::look_turns_left(n),
        18 => turns::look_at_feet(n),
        _ => None,
    }?;
    // More numbers than expected: the two sides do not mean the same.
    (n.left() == 0 && out.0.iter().all(|v| v.is_finite())).then_some(out.0)
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeDecide_decide0(
    env: Env, _this: Object, what: i32, numbers: Object, points: Object, others: Object, cells: Object,
) -> Object {
    answer(env, |java: &Java| {
        let mut n = Numbers::of(java.doubles(numbers)?)?;
        let (points, others) = (places(java.floats(points)?)?, places(java.floats(others)?)?);
        let cells = java.bytes(cells)?;
        Some(java.new_doubles(&decide(what, &mut n, &points, &others, &cells)?))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gate::tests::world;

    const FREE_FLOOR: [u8; 441] = [0; 441];
    const UNKNOWN_FLOOR: [u8; 441] = [2; 441];

    fn ask(what: i32, numbers: &[f64], points: &[f32], others: &[f32]) -> Option<Vec<f64>> {
        decide(what, &mut Numbers::of(numbers.to_vec())?, points, others, &[])
    }

    fn fresh() -> BackingOff {
        BackingOff { doing: NOTHING, last_tick_ms: None, last_motion_ms: None, no_room_since_ms: None, way: None, starts: Vec::new() }
    }

    #[test]
    fn goes_back_where_a_corner_has_no_room_and_only_over_free_floor() {
        let beside = [0.074, 0.126];
        let mut b = fresh();
        assert_eq!(b.check(0.0, 0.6, 0.0, 1_000, &world(&beside, &FREE_FLOOR)), Some(BACK));
        assert_eq!((b.doing, b.starts.len()), (GOING_BACK, 1));
        let mut b = fresh();
        assert_eq!(b.check(0.0, 0.6, 0.0, 1_000, &world(&beside, &UNKNOWN_FLOOR)), Some(STAND));
        assert_eq!((b.doing, b.no_room_since_ms), (NO_ROOM, Some(1_000)));
        // Nothing near: as wanted.
        let mut b = fresh();
        assert_eq!(b.check(0.0, 0.6, 0.0, 1_000, &world(&[], &[])), Some(AS_WANTED));
        assert_eq!(b.last_motion_ms, Some(1_000));
        // Just moved: it settles first.
        assert_eq!(b.check(0.0, 0.6, 0.0, 1_100, &world(&beside, &FREE_FLOOR)), Some(STAND));
        assert_eq!(b.doing, SETTLING);
    }

    #[test]
    fn does_not_go_back_for_long_without_measured_motion() {
        let beside = [0.074, 0.126];
        let mut b = fresh();
        let commands: Vec<i32> = (0..12).map(|i| b.check(0.0, 0.6, 0.0, 1_000 + 100 * i, &world(&beside, &FREE_FLOOR)).unwrap()).collect();
        assert_eq!(commands[7], BACK);
        assert_ne!(commands[8], BACK);
        assert!(!commands[8..].contains(&BACK));
    }

    /// Pose, now, three flags, place, driving since; then for each heading: yaw, starts, last, driving since.
    fn blind(what: i32, x: f64, yaw: f64, now: f64, flags: [f64; 3], driving: [f64; 2], tried: &[f64]) -> Vec<f64> {
        let mut v = vec![x, 0.0, yaw, now];
        v.extend(flags);
        v.extend([0.0, 0.0]);
        v.extend(driving);
        v.extend(tried);
        ask(what, &v, &[], &[]).unwrap()
    }

    const NOT_DRIVING: [f64; 2] = [0.0, 0.0];

    #[test]
    fn the_allowance_is_used_up_after_two_starts() {
        let once = blind(3, 0.0, 10.0, 1_000.0, [1.0, 1.0, 0.0], NOT_DRIVING, &[]);
        assert_eq!(once, [0.0, 0.0, 0.0, 1.0, 1_000.0, 10.0, 1.0, 1_000.0, 1.0, 1_000.0]);
        // Still driving: the same start.
        let on = blind(3, 0.0, 10.0, 1_100.0, [1.0, 1.0, 0.0], [1.0, 1_000.0], &once[5..]);
        assert_eq!(on[6], 1.0);
        let twice = blind(3, 0.0, 12.0, 2_000.0, [1.0, 1.0, 0.0], NOT_DRIVING, &[10.0, 1.0, 1_000.0, 0.0, 0.0]);
        assert_eq!(twice[6], 2.0);
        assert_eq!(blind(2, 0.0, 12.0, 2_100.0, [0.0; 3], NOT_DRIVING, &twice[5..])[0], 1.0);
        // Moved on: forgotten.
        assert_eq!(blind(2, 0.5, 12.0, 2_100.0, [0.0; 3], NOT_DRIVING, &twice[5..]), [0.0, 0.5, 0.0, 0.0, 0.0]);
    }

    #[test]
    fn over_floor_seen_free_it_gets_more_starts_after_a_pause() {
        let used_up = |starts: f64, now: f64, is_floor_seen: f64| blind(2, 0.0, 10.0, now, [is_floor_seen, 0.0, 0.0], NOT_DRIVING, &[10.0, starts, 1_000.0, 0.0, 0.0])[0];
        assert_eq!(used_up(2.0, 3_999.0, 1.0), 1.0);
        assert_eq!(used_up(2.0, 4_000.0, 1.0), 0.0);
        assert_eq!(used_up(2.0, 4_000.0, 0.0), 1.0);
        assert_eq!(used_up(5.0, 60_000.0, 1.0), 1.0);
    }

    #[test]
    fn a_way_refused_for_a_second_is_closed_for_a_while() {
        // Pose, now, refused, place, since, heading then, closed.
        let r = ask(6, &[0.0, 0.0, 20.0, 5_000.0, 1.0, 0.0, 0.0, 1.0, 4_000.0, 20.0], &[], &[]).unwrap();
        assert_eq!(r, [0.0, 0.0, 0.0, 0.0, 0.0, 20.0, 20.0, 13_000.0]);
        let ask_at = |now: f64| ask(5, &[0.0, 0.0, 20.0, now, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 20.0, 13_000.0], &[], &[]).unwrap();
        assert_eq!(ask_at(13_000.0)[0], 1.0);
        assert_eq!(ask_at(13_001.0).len(), 6);
    }

    #[test]
    fn steering_counts_what_the_heading_does_not_show_yet() {
        let first = ask(4, &[0.1f32 as f64, 0.2f32 as f64, 0.0, 1_000.0, 0.2f32 as f64], &[], &[]).unwrap();
        assert!(first[0] > 0.0 && first.len() == 3);
        // One step of the inner wheel is on its way, and what is left is too little for another.
        let mut again = vec![0.1f32 as f64, 0.12f32 as f64, 0.0, 1_100.0, 0.2f32 as f64];
        again.extend(&first[1..]);
        assert_eq!(ask(4, &again, &[], &[]).unwrap()[0], 0.0);
    }

    #[test]
    fn steering_never_asks_for_a_faster_turn_than_the_rover_takes() {
        let r = ask(4, &[0.35f32 as f64, 1.0, 0.0, 1_000.0, 0.12f32 as f64], &[], &[]).unwrap();
        assert_eq!(r[0], MAX_TURN_RAD_S as f64);
    }

    #[test]
    fn drives_along_the_path_or_turns_to_it() {
        let numbers = |yaw: f64| [0.2, 0.35, 1.2, 0.3, 1.8, 0.0, 0.0, yaw, 2.0, 0.0, 0.2, 0.35];
        let straight = ask(7, &numbers(0.0), &[0.0, 0.0, 2.0, 0.0], &[]).unwrap();
        assert_eq!((straight[0], straight[1], straight[3]), (2.0, 1.0, 0.0));
        assert_eq!(straight[2], 0.35f32 as f64);
        let turned = ask(7, &numbers(-1.0), &[0.0, 0.0, 2.0, 0.0], &[]).unwrap();
        assert_eq!((turned[1], turned[2]), (3.0, 0.0));
        assert_eq!(ask(7, &numbers(0.0), &[], &[]).unwrap()[0], 0.0);
    }

    #[test]
    fn turns_beside_what_stands_in_the_way() {
        let numbers = [0.3, 0.0, 0.0, 0.0, 0.61, 0.1];
        let path = [0.0, 0.0, 2.0, 0.0];
        assert_eq!(ask(9, &numbers, &path, &[]).unwrap()[0], 0.0);
        assert_eq!(ask(9, &numbers, &path, &[0.4, 0.05]).unwrap()[0], 1.0);
        assert_eq!(ask(10, &[0.0, 0.0, 0.0, 0.5, 0.1], &[0.4, 0.05], &[]).unwrap(), [0.0]);
        assert_eq!(ask(10, &[0.0, 0.0, 0.0, 0.3, 0.1], &[0.4, 0.05], &[]).unwrap(), [1.0]);
    }

    #[test]
    fn goes_on_only_after_new_data_for_a_while() {
        let mut h = HoldStill { since: None, clear_since: None, last_telemetry: None, last_picture: 0, new_telemetry: 0, new_pictures: 0, starts: Vec::new() };
        assert_eq!(h.next(false, true, Some(1), 1, 0), FREE_TO_GO);
        assert_eq!(h.next(true, false, Some(1), 1, 100), TROUBLE);
        assert_eq!(h.next(false, false, Some(2), 2, 200), NOT_YET);
        assert_eq!(h.next(false, true, Some(3), 3, 300), NOT_YET);
        assert_eq!(h.next(false, true, Some(4), 4, 400), NOT_YET);
        // The time is over, but no new picture came since.
        assert_eq!(h.next(false, true, Some(5), 4, 700), NOT_YET);
        assert_eq!(h.next(false, true, Some(6), 5, 800), FREE_TO_GO);
        assert_eq!(h.since, None);
    }

    #[test]
    fn two_dim_pictures_are_losing_sight() {
        // Score, time since the last, usual, low, clear, new, losing.
        let one = ask(12, &[0.2f32 as f64, 200.0, 1.0, 0.5, 0.0, 3.0, 0.0, 0.0], &[], &[]).unwrap();
        assert_eq!(one[1..], [1.0, 0.0, 0.0, 0.0]);
        let two = ask(12, &[0.2f32 as f64, 200.0, 1.0, one[0], 1.0, 0.0, 0.0, 0.0], &[], &[]).unwrap();
        assert_eq!(two[1..], [2.0, 0.0, 1.0, 1.0]);
        let places = ask(13, &[1.0, 0.0, 0.0, 0.0, 1_000.0, 9.0, 9.0, 999.0], &[], &[]).unwrap();
        assert_eq!(places.len(), 9);
        assert_eq!((places[0], places[2]), (0.35f32 as f64, 121_000.0));
    }

    #[test]
    fn a_wrong_count_of_numbers_gives_no_answer() {
        for what in 0..19 {
            assert!(ask(what, &[], &[], &[]).is_none());
        }
        assert!(ask(8, &[0.35, 0.35, 0.0, 2.0, 1.0], &[], &[]).is_none());
        assert!(ask(99, &[], &[], &[]).is_none());
    }
}
