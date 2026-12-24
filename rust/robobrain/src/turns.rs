//! Turning on the spot in short steps (`TurnSteps`) and looking round for a way (`LookAround`). As in `decide`, what they
//! remember comes in with every call and goes out again. `LookAround` has to ask Kotlin what only the map can say; then
//! the answer is that question, nothing has changed, and the call comes again with what was asked for.

use crate::decide::Out;
use crate::gate::{cos, sin, Numbers};
use crate::math::{hypot, radians, remainder, round};

// ---- TurnSteps ----

const MIN_PAUSE_MS: i64 = 150;
const TURN_STEP_MS: i64 = 90;
const TURN_PAUSE_MS: i64 = 400;
const TICK_MS: i64 = 100;
const TURN_MAX_TICKS: usize = 3;
const TURN_TOO_LITTLE_DEG: f64 = 9.0;
const TURN_TOO_MUCH_DEG: f64 = 25.0;
const SETTLE_DEG: f64 = 0.7;
const ERROR_MARGIN_DEG: f64 = 4.0;
const MIN_VALID_TURN_DEG: f64 = 0.5;
const MAX_VALID_TURN_DEG: f64 = 90.0;
const SAMPLE_WINDOW: usize = 5;
const MIN_SAMPLES: usize = 2;
const MAX_CALL_GAP_MS: i64 = 500;
const PROBE_MARGIN_DEG: f64 = 26.0;

// The order of `TurnSteps.Side`.
const LEFT: usize = 0;
const RIGHT: usize = 1;

/// How far the last steps of one length went, the oldest first.
#[derive(Default)]
struct Window(Vec<f64>);

impl Window {
    fn add(&mut self, turned_deg: f64) {
        if self.0.len() == SAMPLE_WINDOW {
            self.0.remove(0);
        }
        self.0.push(turned_deg);
    }

    fn median(&self) -> Option<f64> {
        if self.0.len() < MIN_SAMPLES {
            return None;
        }
        let mut v = self.0.clone();
        v.sort_by(f64::total_cmp);
        let mid = v.len() / 2;
        Some(if v.len() % 2 == 1 { v[mid] } else { (v[mid - 1] + v[mid]) / 2.0 })
    }
}

/// What is known of the steps to one side.
struct SideState {
    fallback_ticks: usize,
    windows: [Window; TURN_MAX_TICKS],
}

impl SideState {
    fn of(n: &mut Numbers) -> Option<Self> {
        let mut side = SideState { fallback_ticks: ticks(n)?, windows: Default::default() };
        for w in &mut side.windows {
            let size = n.i32()?;
            if !(0..=SAMPLE_WINDOW as i32).contains(&size) {
                return None;
            }
            // Always as many numbers, the rest of them count for nothing.
            for i in 0..SAMPLE_WINDOW as i32 {
                let turned = n.f64()?;
                if i < size {
                    w.0.push(turned);
                }
            }
        }
        Some(side)
    }

    fn put(&self, out: &mut Out) {
        out.put(self.fallback_ticks as f64);
        for w in &self.windows {
            out.put(w.0.len() as f64);
            for i in 0..SAMPLE_WINDOW {
                out.put(w.0.get(i).copied().unwrap_or(0.0));
            }
        }
    }

    fn learned_deg(&self, ticks: usize) -> Option<f64> {
        self.windows[ticks - 1].median()
    }

    fn choose_ticks(&self, error_deg: Option<f64>, uses_learned: bool) -> usize {
        let error = match error_deg {
            Some(e) if uses_learned => e.abs(),
            _ => return self.fallback_ticks,
        };
        let mut highest: Option<(usize, f64)> = None;
        let mut best = None;
        for ticks in (1..=TURN_MAX_TICKS).rev() {
            let Some(deg) = self.learned_deg(ticks) else { continue };
            highest = highest.or(Some((ticks, deg)));
            if best.is_none() && deg <= error + ERROR_MARGIN_DEG {
                best = Some(ticks);
            }
        }
        let Some((highest, base)) = highest else { return self.fallback_ticks };
        // One tick longer than what is known, when there is ample angle left for it.
        if highest < TURN_MAX_TICKS {
            let probe = highest + 1;
            if error >= (base * ((probe as f64 + 0.5) / highest as f64)).max(base + PROBE_MARGIN_DEG) {
                return probe;
            }
        }
        best.unwrap_or(1)
    }
}

fn ticks(n: &mut Numbers) -> Option<usize> {
    n.i32().filter(|t| (1..=TURN_MAX_TICKS as i32).contains(t)).map(|t| t as usize)
}

fn angle_diff_deg(to: f32, from: f32) -> f64 {
    remainder(to as f64 - from as f64, 360.0)
}

struct TurnSteps {
    last_call_ms: Option<i64>,
    prev_pose_ms: Option<i64>,
    prev_pose_yaw: f32,
    last_pose_ms: Option<i64>,
    last_pose_yaw: f32,
    active_side: Option<usize>,
    active_ticks: usize,
    start_ms: Option<i64>,
    start_yaw: f32,
    start_pose_ms: Option<i64>,
    pause_start_ms: Option<i64>,
    learns: bool,
    last_step_had_pose: bool,
    sides: [SideState; 2],
}

impl TurnSteps {
    /// True: stand still for now; false: the command as it is. `turn`: the rate of a turn on the spot, nothing for any
    /// other command. `yaw`: nothing while the heading is not known.
    fn next(&mut self, turn: Option<f32>, error_deg: Option<f64>, yaw: Option<f32>, pose_ms: i64, now: i64) -> bool {
        let had_active = self.active_side.is_some();
        let is_time_broken = self.last_call_ms.is_some_and(|t| !(0..=MAX_CALL_GAP_MS).contains(&(now - t)));
        self.last_call_ms = Some(now);
        if is_time_broken {
            self.clear_step();
            self.clear_poses();
        }
        let is_cut_by_time = is_time_broken && had_active;
        self.update_pose(yaw, pose_ms);
        let Some(rate) = turn else {
            self.clear_step();
            self.last_step_had_pose = true;
            return false;
        };
        let side = if rate > 0.0 { LEFT } else { RIGHT };
        let is_cut_by_side = self.active_side.is_some_and(|s| s != side);
        if is_cut_by_side {
            self.clear_step();
        }
        let start = match self.start_ms {
            Some(start) if self.active_side.is_some() => start,
            _ => {
                let uses_learned = !is_cut_by_time && self.last_step_had_pose;
                self.start_step(side, error_deg, yaw, now, uses_learned, !is_cut_by_time && !is_cut_by_side && yaw.is_some());
                return false;
            }
        };
        let Some(pause_start) = self.pause_start_ms else {
            // A negative time ends the step too, or the command could run for ever.
            let duration = TURN_STEP_MS + (self.active_ticks as i64 - 1) * TICK_MS;
            if (0..duration).contains(&(now - start)) {
                return false;
            }
            self.pause_start_ms = Some(now);
            return true;
        };
        if (0..TURN_PAUSE_MS).contains(&(now - pause_start)) && !self.is_settled(pause_start, now) {
            return true;
        }
        self.finish_step(yaw);
        let uses_learned = self.last_step_had_pose;
        self.start_step(side, error_deg, yaw, now, uses_learned, yaw.is_some());
        false
    }

    fn update_pose(&mut self, yaw: Option<f32>, pose_ms: i64) {
        // The step goes on without a heading, so that its pause ends in time.
        if yaw.is_none() || self.last_pose_ms.is_some_and(|t| pose_ms < t) {
            if self.active_side.is_some() {
                self.learns = false;
            }
            self.clear_poses();
        }
        let Some(yaw) = yaw else { return };
        if !self.last_pose_ms.is_some_and(|t| pose_ms <= t) {
            self.prev_pose_ms = self.last_pose_ms;
            self.prev_pose_yaw = self.last_pose_yaw;
            self.last_pose_ms = Some(pose_ms);
            self.last_pose_yaw = yaw;
        }
    }

    fn start_step(&mut self, side: usize, error_deg: Option<f64>, yaw: Option<f32>, now: i64, uses_learned: bool, may_learn: bool) {
        self.active_side = Some(side);
        self.active_ticks = self.sides[side].choose_ticks(error_deg, uses_learned && yaw.is_some());
        self.start_ms = Some(now);
        self.start_yaw = yaw.unwrap_or(0.0);
        self.start_pose_ms = yaw.and(self.last_pose_ms);
        self.pause_start_ms = None;
        self.learns = may_learn;
    }

    fn finish_step(&mut self, yaw: Option<f32>) {
        let Some(side) = self.active_side else { return };
        let is_newer = matches!((self.start_pose_ms, self.last_pose_ms), (Some(start), Some(end)) if end > start);
        self.last_step_had_pose = is_newer;
        let yaw = match yaw {
            Some(yaw) if self.learns && is_newer => yaw,
            _ => return,
        };
        let turned = angle_diff_deg(yaw, self.start_yaw) * if side == LEFT { 1.0 } else { -1.0 };
        if !(0.0..=MAX_VALID_TURN_DEG).contains(&turned) {
            return;
        }
        let state = &mut self.sides[side];
        if state.learned_deg(self.active_ticks).is_none() {
            if turned < TURN_TOO_LITTLE_DEG {
                state.fallback_ticks = (state.fallback_ticks + 1).min(TURN_MAX_TICKS);
            } else if turned > TURN_TOO_MUCH_DEG {
                state.fallback_ticks = (state.fallback_ticks - 1).max(1);
            }
        }
        if turned >= MIN_VALID_TURN_DEG {
            state.windows[self.active_ticks - 1].add(turned);
        }
    }

    fn is_settled(&self, pause_start: i64, now: i64) -> bool {
        let (Some(newest), Some(before)) = (self.last_pose_ms, self.prev_pose_ms) else { return false };
        if now - pause_start < MIN_PAUSE_MS || newest <= before || newest > now || newest < pause_start {
            return false;
        }
        newest - pause_start >= MIN_PAUSE_MS && angle_diff_deg(self.last_pose_yaw, self.prev_pose_yaw).abs() < SETTLE_DEG
    }

    fn clear_poses(&mut self) {
        self.prev_pose_ms = None;
        self.prev_pose_yaw = 0.0;
        self.last_pose_ms = None;
        self.last_pose_yaw = 0.0;
    }

    fn clear_step(&mut self) {
        self.active_side = None;
        self.active_ticks = 1;
        self.start_ms = None;
        self.start_yaw = 0.0;
        self.start_pose_ms = None;
        self.pause_start_ms = None;
        self.learns = false;
    }
}

pub fn turn_step(n: &mut Numbers) -> Option<Out> {
    let turn = n.maybe(Numbers::f32)?;
    let error_deg = n.maybe(Numbers::f64)?;
    let yaw = n.maybe(Numbers::f32)?;
    let (pose_ms, now) = (n.i64()?, n.i64()?);
    let mut t = TurnSteps {
        last_call_ms: n.maybe(Numbers::i64)?,
        prev_pose_ms: n.maybe(Numbers::i64)?,
        prev_pose_yaw: n.f32()?,
        last_pose_ms: n.maybe(Numbers::i64)?,
        last_pose_yaw: n.f32()?,
        active_side: match n.i32()? {
            -1 => None,
            0 => Some(LEFT),
            1 => Some(RIGHT),
            _ => return None,
        },
        active_ticks: ticks(n)?,
        start_ms: n.maybe(Numbers::i64)?,
        start_yaw: n.f32()?,
        start_pose_ms: n.maybe(Numbers::i64)?,
        pause_start_ms: n.maybe(Numbers::i64)?,
        learns: n.flag()?,
        last_step_had_pose: n.flag()?,
        sides: [SideState::of(n)?, SideState::of(n)?],
    };
    let pauses = t.next(turn, error_deg, yaw, pose_ms, now);

    let mut out = Out::default();
    out.flag(pauses);
    out.maybe(t.last_call_ms);
    out.maybe(t.prev_pose_ms);
    out.f32(t.prev_pose_yaw);
    out.maybe(t.last_pose_ms);
    out.f32(t.last_pose_yaw);
    out.put(t.active_side.map_or(-1.0, |s| s as f64));
    out.put(t.active_ticks as f64);
    out.maybe(t.start_ms);
    out.f32(t.start_yaw);
    out.maybe(t.start_pose_ms);
    out.maybe(t.pause_start_ms);
    out.flag(t.learns);
    out.flag(t.last_step_had_pose);
    for side in &t.sides {
        side.put(&mut out);
    }
    Some(out)
}

// ---- LookAround ----

const WAIT_MS: i64 = 1_000;
const JUDGED_MS: i64 = 400;
const TOLERANCE_DEG: f64 = 14.0;
const NEW_PLACE_M: f32 = 0.15;
const OFF_WAY_WEIGHT: f64 = 0.5;
const OPEN_WITHIN_DEG: f32 = 25.0;
const BLIND_GAP_MS: i64 = 300;
const SPOT_AHEAD_M: f32 = 0.40;
const SPOTS_LEFT_M: [f32; 3] = [-0.1, 0.0, 0.1];
const SURE_TIMES: i32 = 3;
const FORGET_MS: i64 = 2_000;
const IN_VIEW_FROM_M: f32 = 0.45;
const IN_VIEW_TO_M: f32 = 0.85;
const HALF_COLUMN: f32 = 0.045;
const SAME_FOOT_M: f32 = 0.12;
const MOST_PLACES: usize = 10;
const SPOT_GRID_M: f32 = 0.05;
const CLOSED_M: f32 = 0.60;
const ASIDE_M: f32 = 0.03;
const KNOWN_CLOSED_M: f32 = 0.55;
const TOO_NEAR_M: f32 = 0.50;
const PASS_STEP_DEG: f64 = 10.0;
const KNOWN_CLOSED_ASIDE_M: f32 = 0.06;
const OFFSETS_DEG: [f64; LOOKS_ROUND] = [0.0, 30.0, 60.0, -30.0, -60.0, -90.0, -120.0, -150.0, 180.0, 150.0, 120.0, 90.0];
const LOOKS_ROUND: usize = 12;

// Which way round it looks: near the way to the goal first, or once all the way round.
const NEAR_THE_WAY: i32 = 0;
const LEFT_ROUND: i32 = 1;
const RIGHT_ROUND: i32 = 2;

// What to do. The last two are questions: where the way leads, and whether there is room to these directions.
const STAND: i32 = 0;
const TURN_LEFT: i32 = 1;
const TURN_RIGHT: i32 = 2;
const ASKS_WAY: i32 = 3;
const ASKS_ROOM: i32 = 4;

/// `turnDeg`: rounded to a float, as there.
fn turn_deg(to: f32, from: f32) -> f32 {
    remainder((to - from) as f64, 360.0) as f32
}

fn aside_deg(deg: f64, from: f64) -> f64 {
    remainder(deg - from, 360.0).abs()
}

struct Pose {
    x: f32,
    y: f32,
    yaw_deg: f32,
    /// The same in radians, made in Kotlin.
    yaw: f32,
}

impl Pose {
    fn of(n: &mut Numbers) -> Option<Self> {
        Some(Pose { x: n.f32()?, y: n.f32()?, yaw_deg: n.f32()?, yaw: n.f64()? as f32 })
    }

    fn on_map(&self, ahead: f32, left: f32) -> (f32, f32) {
        let yaw = self.yaw;
        (self.x + ahead * cos(yaw) - left * sin(yaw), self.y + ahead * sin(yaw) + left * cos(yaw))
    }

    fn cell_of(&self, ahead: f32, left: f32) -> (i32, i32) {
        let (x, y) = self.on_map(ahead, left);
        (round(x / SPOT_GRID_M), round(y / SPOT_GRID_M))
    }
}

/// `LookAround.Spot` and its square.
struct Spot {
    at: (i32, i32),
    x: f32,
    y: f32,
    since_ms: i64,
    is_measured: bool,
    times: i32,
    last_ms: i64,
    missed: i32,
    /// New, or not as it came: only these go back.
    is_changed: bool,
}

impl Spot {
    fn is_sure(&self) -> bool {
        !self.is_measured || self.times >= SURE_TIMES && self.times >= self.missed
    }

    fn is_towards(&self, heading: f32, pose: &Pose, within_m: f32, aside_m: f32) -> bool {
        let (dx, dy) = (self.x - pose.x, self.y - pose.y);
        let ahead = dx * cos(heading) + dy * sin(heading);
        (0.0..=within_m).contains(&ahead) && (dy * cos(heading) - dx * sin(heading)).abs() <= aside_m
    }

    /// The picture shows the floor there and past it, and no foot of a wall.
    fn is_missing(&self, feet: &[(f32, f32)], bare: &[(f32, f32)], pose: &Pose) -> bool {
        let (dx, dy) = (self.x - pose.x, self.y - pose.y);
        let ahead = dx * cos(pose.yaw) + dy * sin(pose.yaw);
        let left = dy * cos(pose.yaw) - dx * sin(pose.yaw);
        if ahead <= IN_VIEW_FROM_M || ahead >= IN_VIEW_TO_M || feet.iter().any(|f| hypot(f.0 - ahead, f.1 - left) < SAME_FOOT_M) {
            return false;
        }
        bare.iter().chain(feet).any(|f| f.0 > ahead && (f.1 / f.0 - left / ahead).abs() <= HALF_COLUMN)
    }
}

/// In the order of the map in Kotlin; new ones at the end, as they came.
struct Spots(Vec<Spot>);

impl Spots {
    fn of(n: &mut Numbers) -> Option<Self> {
        let mut all = Vec::new();
        for _ in 0..n.i32()? {
            all.push(Spot {
                at: (n.i32()?, n.i32()?),
                x: n.f32()?,
                y: n.f32()?,
                since_ms: n.i64()?,
                is_measured: n.flag()?,
                times: n.i32()?,
                last_ms: n.i64()?,
                missed: n.i32()?,
                is_changed: false,
            });
        }
        Some(Spots(all))
    }

    fn changed(&self) -> impl Iterator<Item = &Spot> {
        self.0.iter().filter(|s| s.is_changed)
    }

    fn put_changed(&self, out: &mut Out) {
        for s in self.changed() {
            out.put(s.at.0 as f64);
            out.put(s.at.1 as f64);
            out.f32(s.x);
            out.f32(s.y);
            out.i64(s.since_ms);
            out.flag(s.is_measured);
            out.put(s.times as f64);
            out.i64(s.last_ms);
            out.put(s.missed as f64);
        }
    }

    fn add(&mut self, pose: &Pose, ahead: f32, left: f32, now: i64, is_measured: bool) {
        let at = pose.cell_of(ahead, left);
        match self.0.iter().position(|s| s.at == at) {
            Some(i) if self.0[i].is_measured == is_measured => {
                let s = &mut self.0[i];
                s.times = if s.times >= SURE_TIMES || now - s.last_ms <= FORGET_MS { s.times + 1 } else { 1 };
                s.last_ms = now;
                s.is_changed = true;
            }
            // No guess where something was measured.
            Some(_) if !is_measured => {}
            known => {
                let (x, y) = pose.on_map(ahead, left);
                let new = Spot { at, x, y, since_ms: now, is_measured, times: 1, last_ms: now, missed: 0, is_changed: true };
                match known {
                    Some(guess) => self.0[guess] = new,
                    None => self.0.push(new),
                }
            }
        }
    }

    /// One picture: which of them it does not show any more, and `shown`, what it shows.
    fn see(&mut self, shown: &[(f32, f32)], feet: &[(f32, f32)], bare: &[(f32, f32)], pose: &Pose, now: i64) {
        // One a square: at the place of the first, with the numbers of the last.
        let mut seen: Vec<((i32, i32), (f32, f32))> = Vec::new();
        for &p in shown {
            let at = pose.cell_of(p.0, p.1);
            match seen.iter_mut().find(|s| s.0 == at) {
                Some(s) => s.1 = p,
                None => seen.push((at, p)),
            }
        }
        for s in &mut self.0 {
            if s.is_measured && !seen.iter().any(|(at, _)| *at == s.at) && s.is_missing(feet, bare, pose) {
                s.missed += 1;
                s.is_changed = true;
            }
        }
        for (_, p) in seen {
            self.add(pose, p.0, p.1, now, true);
        }
    }

    /// A wall there would fill the picture.
    fn is_too_near(&self, heading: f32, pose: &Pose) -> bool {
        self.0.iter().any(|s| s.is_measured && s.is_sure() && s.is_towards(heading, pose, TOO_NEAR_M, KNOWN_CLOSED_ASIDE_M))
    }

    /// `LookAround.isTurnLeft`: the short way, unless only the long one does not lead past a wall right beside the rover.
    fn is_turn_left(&self, error_deg: f64, pose: &Pose) -> bool {
        let passes_wall = |by: f64| {
            let steps = (by.abs() / PASS_STEP_DEG) as i32;
            (1..steps).any(|k| self.is_too_near(radians(pose.yaw_deg as f64 + by * k as f64 / steps as f64) as f32, pose))
        };
        let is_left = error_deg > 0.0;
        let other_way = error_deg - if is_left { 360.0 } else { -360.0 };
        if passes_wall(error_deg) && !passes_wall(other_way) {
            !is_left
        } else {
            is_left
        }
    }
}

/// What Kotlin has to say before a direction can be chosen.
#[derive(Debug, PartialEq)]
enum Question {
    Way,
    /// Whether there is room to turn to each of these, in degrees on the map.
    Room(Vec<f64>),
}

/// What only a call for the next look needs.
struct Asked {
    is_new_goal: bool,
    is_untrusted: bool,
    has_no_corridor: bool,
    is_nothing_to_follow: bool,
    is_losing_sight: bool,
    is_standing_allowance: bool,
    half_width_m: f32,
    way_deg: Option<f64>,
    /// The answers so far, in the order of the questions.
    rooms: Vec<bool>,
    looked_out: Vec<(f32, f32)>,
}

impl Asked {
    fn of(n: &mut Numbers) -> Option<Self> {
        let mut q = Asked {
            is_new_goal: n.flag()?,
            is_untrusted: n.flag()?,
            has_no_corridor: n.flag()?,
            is_nothing_to_follow: n.flag()?,
            is_losing_sight: n.flag()?,
            is_standing_allowance: n.flag()?,
            half_width_m: n.f32()?,
            way_deg: n.maybe(Numbers::f64)?,
            rooms: Vec::new(),
            looked_out: Vec::new(),
        };
        for _ in 0..n.i32()? {
            q.rooms.push(n.flag()?);
        }
        for _ in 0..n.i32()? {
            q.looked_out.push((n.f32()?, n.f32()?));
        }
        Some(q)
    }
}

struct LookAround {
    pose: Pose,
    now: i64,
    x: f32,
    y: f32,
    looks: i32,
    target_deg: Option<f64>,
    base_deg: f64,
    index: usize,
    round: i32,
    started_ms: i64,
    has_reversed: bool,
    is_turning: bool,
    waiting_since_ms: Option<i64>,
    had_no_room: bool,
    is_done: bool,
    /// Just now there was no direction left to look in from here.
    is_out_of_looks: bool,
    open_deg: Vec<f32>,
    closed_deg: Vec<f32>,
    tried_deg: Vec<f32>,
    spots: Spots,
}

impl LookAround {
    fn of(n: &mut Numbers) -> Option<Self> {
        let mut l = LookAround {
            pose: Pose::of(n)?,
            now: n.i64()?,
            x: n.f32()?,
            y: n.f32()?,
            looks: n.i32()?,
            target_deg: n.maybe(Numbers::f64)?,
            base_deg: n.f64()?,
            index: n.i32().filter(|i| (0..=LOOKS_ROUND as i32).contains(i))? as usize,
            round: n.i32().filter(|r| (NEAR_THE_WAY..=RIGHT_ROUND).contains(r))?,
            started_ms: n.i64()?,
            has_reversed: n.flag()?,
            is_turning: n.flag()?,
            waiting_since_ms: n.maybe(Numbers::i64)?,
            had_no_room: n.flag()?,
            is_done: n.flag()?,
            is_out_of_looks: false,
            open_deg: Vec::new(),
            closed_deg: Vec::new(),
            tried_deg: Vec::new(),
            spots: Spots(Vec::new()),
        };
        for list in [&mut l.open_deg, &mut l.closed_deg, &mut l.tried_deg] {
            for _ in 0..n.i32()? {
                list.push(n.f32()?);
            }
        }
        l.spots = Spots::of(n)?;
        Some(l)
    }

    fn put(&self, out: &mut Out) {
        out.f32(self.x);
        out.f32(self.y);
        out.put(self.looks as f64);
        out.flag(self.target_deg.is_some());
        out.put(self.target_deg.unwrap_or(0.0));
        out.put(self.base_deg);
        out.put(self.index as f64);
        out.put(self.round as f64);
        out.i64(self.started_ms);
        out.flag(self.has_reversed);
        out.flag(self.is_turning);
        out.maybe(self.waiting_since_ms);
        out.flag(self.had_no_room);
        out.flag(self.is_done);
        let lists = [&self.open_deg, &self.closed_deg, &self.tried_deg];
        for list in lists {
            out.put(list.len() as f64);
        }
        out.put(self.spots.changed().count() as f64);
        for &deg in lists.into_iter().flatten() {
            out.f32(deg);
        }
        self.spots.put_changed(out);
    }

    fn next(&mut self, q: &Asked) -> Result<i32, Question> {
        if q.is_new_goal || !self.is_same_place() {
            self.start_here();
            self.started_ms = self.now;
        }
        if q.looked_out.len() >= MOST_PLACES {
            self.is_done = true;
        }
        if self.is_done {
            return Ok(STAND);
        }
        let target = match self.target_deg {
            Some(target) => target,
            None => match self.choose(q)? {
                Some(target) => {
                    self.target_deg = Some(target);
                    self.tried_deg.push(target as f32);
                    target
                }
                None => {
                    self.is_done = true;
                    self.is_out_of_looks = true;
                    return Ok(STAND);
                }
            },
        };
        let since = *self.waiting_since_ms.get_or_insert(self.now);
        let error = remainder(target - self.pose.yaw_deg as f64, 360.0);
        if error.abs() <= TOLERANCE_DEG {
            // What the picture already says needs no longer wait.
            let is_judged = q.is_standing_allowance || q.is_nothing_to_follow;
            let wait = if self.looks > 0 && is_judged { JUDGED_MS } else { WAIT_MS };
            if self.is_turning {
                self.is_turning = false;
                self.waiting_since_ms = Some(self.now);
            } else if self.now - since >= wait {
                let is_measured = self.note(q);
                if self.looks == 0 && !is_measured && (q.is_nothing_to_follow || q.is_losing_sight) {
                    self.circle(self.is_left_of(self.base_deg));
                }
                self.looks += 1;
                self.target_deg = None;
                self.waiting_since_ms = Some(self.now - WAIT_MS);
            }
            return Ok(STAND);
        }
        if !self.is_turning && self.now - since < WAIT_MS {
            return Ok(STAND);
        }
        self.is_turning = true;
        Ok(if self.spots.is_turn_left(error, &self.pose) { TURN_LEFT } else { TURN_RIGHT })
    }

    /// The next direction to look in, or none when all were.
    fn choose(&mut self, q: &Asked) -> Result<Option<f64>, Question> {
        if self.round == NEAR_THE_WAY {
            let way = q.way_deg.ok_or(Question::Way)?;
            if self.looks == 0 {
                self.base_deg = way;
                if self.is_known_closed(way) {
                    self.circle(self.is_left_of(way));
                }
            }
            if self.round == NEAR_THE_WAY {
                let offsets = OFFSETS_DEG.iter().map(|o| self.base_deg + o);
                let wanted: Vec<f64> = offsets.filter(|&d| !self.was_looked_at(d) && !self.is_too_near(d) && !self.is_known_closed(d)).collect();
                if q.rooms.len() != wanted.len() {
                    return Err(Question::Room(wanted));
                }
                let yaw = self.pose.yaw_deg as f64;
                let cost = |deg: f64| {
                    if self.looks == 0 {
                        aside_deg(deg, self.base_deg)
                    } else {
                        aside_deg(deg, yaw) + OFF_WAY_WEIGHT * aside_deg(deg, way)
                    }
                };
                // The first of the best, as in Kotlin.
                let with_room = wanted.iter().zip(&q.rooms).filter(|w| *w.1).map(|w| *w.0);
                return Ok(with_room.min_by(|&a, &b| cost(a).total_cmp(&cost(b))));
            }
        }
        let mut rooms = q.rooms.iter();
        while self.index < LOOKS_ROUND {
            let deg = self.base_deg + self.offset_deg();
            self.index += 1;
            if self.is_too_near(deg) {
                self.closed_deg.push(deg as f32);
                // It cannot be passed without seeing nothing: the rest of the circle from the other side.
                if self.index > 1 {
                    if self.has_reversed {
                        break;
                    }
                    self.has_reversed = true;
                    self.circle(self.round == RIGHT_ROUND);
                }
            } else if !self.was_looked_at(deg) && !self.is_known_closed(deg) {
                // Asked one at a time: only the first with room counts.
                match rooms.next() {
                    None => return Err(Question::Room(vec![deg])),
                    Some(true) => return Ok(Some(deg)),
                    Some(false) => {}
                }
            }
        }
        Ok(None)
    }

    fn offset_deg(&self) -> f64 {
        match self.round {
            LEFT_ROUND => self.index as f64 * 30.0,
            RIGHT_ROUND => self.index as f64 * -30.0,
            _ => OFFSETS_DEG[self.index],
        }
    }

    fn circle(&mut self, to_left: bool) {
        self.round = if to_left { LEFT_ROUND } else { RIGHT_ROUND };
        self.index = 1;
        self.target_deg = None;
    }

    fn is_left_of(&self, goal_deg: f64) -> bool {
        remainder(self.pose.yaw_deg as f64 - goal_deg, 360.0) >= 0.0
    }

    fn was_looked_at(&self, deg: f64) -> bool {
        self.tried_deg.iter().any(|&t| turn_deg(deg as f32, t).abs() as f64 <= TOLERANCE_DEG)
    }

    fn is_too_near(&self, deg: f64) -> bool {
        self.spots.is_too_near(radians(deg) as f32, &self.pose)
    }

    fn is_known_closed(&self, deg: f64) -> bool {
        let heading = radians(deg) as f32;
        let counts = |s: &Spot| s.is_sure() && (s.is_measured || s.since_ms < self.started_ms);
        self.spots.0.iter().any(|s| counts(s) && s.is_towards(heading, &self.pose, KNOWN_CLOSED_M, KNOWN_CLOSED_ASIDE_M))
    }

    fn start_here(&mut self) {
        self.round = NEAR_THE_WAY;
        self.has_reversed = false;
        self.x = self.pose.x;
        self.y = self.pose.y;
        self.index = 0;
        self.is_turning = false;
        self.had_no_room = false;
        self.waiting_since_ms = None;
        self.open_deg.clear();
        self.closed_deg.clear();
        self.tried_deg.clear();
        self.target_deg = None;
        self.looks = 0;
        self.is_done = false;
    }

    fn is_same_place(&self) -> bool {
        hypot(self.pose.x - self.x, self.pose.y - self.y) <= NEW_PLACE_M
    }

    /// True when it measured a wall there.
    fn note(&mut self, q: &Asked) -> bool {
        let is_wall = |s: &Spot| s.is_measured && s.is_sure() && s.is_towards(self.pose.yaw, &self.pose, CLOSED_M, q.half_width_m + ASIDE_M);
        let is_wall_ahead = self.spots.0.iter().any(is_wall);
        if !is_wall_ahead && !q.is_untrusted && !q.has_no_corridor {
            self.open_deg.push(self.pose.yaw_deg);
        } else {
            let is_blind = q.is_nothing_to_follow || q.is_untrusted || q.is_losing_sight;
            self.close(is_wall_ahead || !is_blind);
        }
        is_wall_ahead
    }

    /// Without a place in the map (`is_known`) something is guessed to be ahead.
    fn close(&mut self, is_known: bool) {
        self.closed_deg.push(self.pose.yaw_deg);
        if !is_known {
            for left in SPOTS_LEFT_M {
                self.spots.add(&self.pose, SPOT_AHEAD_M, left, self.now, false);
            }
        }
    }

    /// `isFacingBlind`; `since` and `last`: from when to when it faced something it cannot see.
    fn is_facing_blind(&mut self, heading_deg: f32, since: &mut i64, last: &mut i64) -> bool {
        let yaw = self.pose.yaw_deg;
        if turn_deg(heading_deg, yaw).abs() as f64 > TOLERANCE_DEG {
            return false;
        }
        if !(0..=BLIND_GAP_MS).contains(&(self.now - *last)) {
            *since = self.now;
        }
        *last = self.now;
        if self.now - *since < WAIT_MS {
            return true;
        }
        if !self.is_same_place() {
            self.start_here();
        }
        if self.looks == 0 {
            self.base_deg = yaw as f64;
            self.circle(true);
            self.looks += 1;
        }
        self.open_deg.retain(|&deg| turn_deg(deg, yaw).abs() > OPEN_WITHIN_DEG);
        self.tried_deg.push(yaw);
        self.close(false);
        true
    }
}

/// What to do now, whether this place was looked round from in vain, and what is remembered; or only a question.
pub fn look_next(n: &mut Numbers) -> Option<Out> {
    let q = Asked::of(n)?;
    let mut l = LookAround::of(n)?;
    let mut out = Out::default();
    match l.next(&q) {
        Ok(what) => {
            out.put(what as f64);
            // Compared by their numbers, as in Kotlin.
            let is_noted = q.looked_out.iter().any(|p| p.0.to_bits() == l.x.to_bits() && p.1.to_bits() == l.y.to_bits());
            out.flag(l.is_out_of_looks && !is_noted);
            l.put(&mut out);
        }
        Err(Question::Way) => out.put(ASKS_WAY as f64),
        Err(Question::Room(directions)) => {
            out.put(ASKS_ROOM as f64);
            for deg in directions {
                out.put(deg);
            }
        }
    }
    Some(out)
}

/// See `LookAround.isFacingBlind`: whether it faces there, since when and until when, and what is remembered.
pub fn look_facing_blind(n: &mut Numbers) -> Option<Out> {
    let (heading_deg, mut since, mut last) = (n.f32()?, n.i64()?, n.i64()?);
    let mut l = LookAround::of(n)?;
    let mut out = Out::default();
    out.flag(l.is_facing_blind(heading_deg, &mut since, &mut last));
    out.i64(since);
    out.i64(last);
    l.put(&mut out);
    Some(out)
}

pub fn look_turns_left(n: &mut Numbers) -> Option<Out> {
    let (error_deg, pose) = (n.f64()?, Pose::of(n)?);
    let spots = Spots::of(n)?;
    let mut out = Out::default();
    out.flag(spots.is_turn_left(error_deg, &pose));
    Some(out)
}

fn floor_places(n: &mut Numbers) -> Option<Vec<(f32, f32)>> {
    let mut all = Vec::new();
    for _ in 0..n.i32()? {
        all.push((n.f32()?, n.f32()?));
    }
    Some(all)
}

/// What one picture says about the walls and where they go on: how many spots of walls changed, those, then the others.
pub fn look_at_feet(n: &mut Numbers) -> Option<Out> {
    let (pose, now) = (Pose::of(n)?, n.i64()?);
    let (feet, bare, joined) = (floor_places(n)?, floor_places(n)?, floor_places(n)?);
    let (mut spots, mut ends) = (Spots::of(n)?, Spots::of(n)?);
    spots.see(&feet, &feet, &bare, &pose, now);
    ends.see(&joined, &feet, &bare, &pose, now);
    let mut out = Out::default();
    out.put(spots.changed().count() as f64);
    spots.put_changed(&mut out);
    ends.put_changed(&mut out);
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn side(fallback_ticks: usize, learned: [&[f64]; 3]) -> SideState {
        SideState { fallback_ticks, windows: learned.map(|w| Window(w.to_vec())) }
    }

    fn steps() -> TurnSteps {
        TurnSteps {
            last_call_ms: None,
            prev_pose_ms: None,
            prev_pose_yaw: 0.0,
            last_pose_ms: None,
            last_pose_yaw: 0.0,
            active_side: None,
            active_ticks: 1,
            start_ms: None,
            start_yaw: 0.0,
            start_pose_ms: None,
            pause_start_ms: None,
            learns: false,
            last_step_had_pose: true,
            sides: [side(1, [&[], &[], &[]]), side(1, [&[], &[], &[]])],
        }
    }

    /// To the left, with a heading as new as the call.
    fn left(t: &mut TurnSteps, yaw: f32, now: i64) -> bool {
        t.next(Some(0.6), Some(20.0), Some(yaw), now, now)
    }

    #[test]
    fn turns_for_a_step_and_stands_until_the_heading_is_still() {
        let mut t = steps();
        assert!(!left(&mut t, 0.0, 0));
        assert!(!left(&mut t, 0.0, 89));
        assert!(left(&mut t, 5.0, 100));
        assert!(left(&mut t, 12.0, 240));
        // Still for 150 ms, and hardly any difference between the last two pictures.
        assert!(!left(&mut t, 12.25, 250));
        assert_eq!(t.sides[LEFT].windows[0].0, [12.25]);
        assert_eq!((t.start_ms, t.active_ticks, t.last_step_had_pose), (Some(250), 1, true));
    }

    #[test]
    fn without_a_heading_it_waits_the_whole_pause_and_learns_nothing() {
        let mut t = steps();
        let mut blind = |now: i64| t.next(Some(-0.6), Some(20.0), None, now, now);
        assert_eq!([0, 100, 400, 499].map(&mut blind), [false, true, true, true]);
        assert!(!blind(500));
        assert!(!t.last_step_had_pose && t.sides[RIGHT].windows[0].0.is_empty());
    }

    #[test]
    fn a_jump_of_the_clock_and_any_other_command_end_the_step() {
        let mut t = steps();
        left(&mut t, 0.0, 0);
        assert!(!left(&mut t, 30.0, 501));
        assert_eq!((t.start_ms, t.learns), (Some(501), false));
        assert!(!t.next(None, None, Some(30.0), 510, 510));
        assert_eq!((t.active_side, t.start_ms, t.last_step_had_pose), (None, None, true));
    }

    /// A step of one tick to the left from 0 that ended at `yaw`.
    fn after_a_step(yaw: f32) -> SideState {
        let mut t = steps();
        left(&mut t, 0.0, 0);
        left(&mut t, 0.0, 100);
        left(&mut t, yaw, 500);
        let [left, _] = t.sides;
        left
    }

    #[test]
    fn only_a_turn_the_right_way_counts() {
        let little = after_a_step(4.0);
        assert_eq!((little.fallback_ticks, little.windows[0].0.len()), (2, 1));
        let hardly = after_a_step(0.25);
        assert_eq!((hardly.fallback_ticks, hardly.windows[0].0.len()), (2, 0));
        for wrong in [-15.0, 95.0] {
            let s = after_a_step(wrong);
            assert_eq!((s.fallback_ticks, s.windows[0].0.len()), (1, 0));
        }
    }

    #[test]
    fn takes_the_longest_step_that_fits_or_tries_a_longer_one() {
        // One tick turns 12 degrees; two are tried from 12 + 26 on.
        let one = side(2, [&[14.0, 10.0], &[], &[]]);
        assert_eq!([5.0, 20.0, 37.9, 38.0].map(|e| one.choose_ticks(Some(e), true)), [1, 1, 1, 2]);
        assert_eq!((one.choose_ticks(None, true), one.choose_ticks(Some(5.0), false)), (2, 2));
        // Three turn 32.
        let three = side(2, [&[14.0, 10.0], &[], &[30.0, 34.0]]);
        assert_eq!([27.9, -28.0, 120.0].map(|e| three.choose_ticks(Some(e), true)), [1, 3, 3]);
        assert_eq!(side(3, [&[9.0], &[], &[]]).choose_ticks(Some(50.0), true), 3);
    }

    #[test]
    fn only_the_last_five_steps_count() {
        let mut w = Window::default();
        for turned in [80.0, 1.0, 5.0, 3.0, 2.0, 4.0] {
            w.add(turned);
        }
        assert_eq!((w.0.len(), w.0[0], w.median()), (5, 1.0, Some(3.0)));
    }

    /// The first turn of all: to the left, 20 degrees to go, heading 0.
    fn first_turn(size: f64) -> Vec<f64> {
        let mut v = vec![1.0, 0.5, 1.0, 20.0, 1.0, 0.0, 1_000.0, 1_050.0];
        v.extend([0.0; 8]);
        v.extend([-1.0, 1.0]);
        v.extend([0.0; 8]);
        v.push(1.0);
        for _ in 0..2 {
            v.push(1.0);
            v.extend([size, 7.0, 0.0, 0.0, 0.0, 0.0].repeat(3));
        }
        v
    }

    #[test]
    fn what_is_remembered_goes_out_as_it_came_in() {
        let mut n = Numbers::of(first_turn(1.0)).unwrap();
        let out = turn_step(&mut n).unwrap().0;
        assert_eq!((n.left(), out.len()), (0, 58));
        let expected = [0.0, 1.0, 1_050.0, 0.0, 0.0, 0.0, 1.0, 1_000.0, 0.0, 0.0, 1.0, 1.0, 1_050.0, 0.0, 1.0, 1_000.0, 0.0, 0.0, 1.0, 1.0];
        assert_eq!(out[..20], expected);
        assert_eq!(out[20..], first_turn(1.0)[27..]);
        assert!(turn_step(&mut Numbers::of(first_turn(6.0)).unwrap()).is_none());
    }

    fn at_start(yaw_deg: f32, now: i64) -> LookAround {
        LookAround {
            pose: Pose { x: 0.0, y: 0.0, yaw_deg, yaw: radians(yaw_deg as f64) as f32 },
            now,
            x: 0.0,
            y: 0.0,
            looks: 0,
            target_deg: None,
            base_deg: 0.0,
            index: 0,
            round: NEAR_THE_WAY,
            started_ms: 0,
            has_reversed: false,
            is_turning: false,
            waiting_since_ms: None,
            had_no_room: false,
            is_done: false,
            is_out_of_looks: false,
            open_deg: Vec::new(),
            closed_deg: Vec::new(),
            tried_deg: Vec::new(),
            spots: Spots(Vec::new()),
        }
    }

    /// The way leads straight along the map, and the picture is good.
    fn good(rooms: &[bool]) -> Asked {
        Asked {
            is_new_goal: false,
            is_untrusted: false,
            has_no_corridor: false,
            is_nothing_to_follow: false,
            is_losing_sight: false,
            is_standing_allowance: false,
            half_width_m: 0.1,
            way_deg: Some(0.0),
            rooms: rooms.to_vec(),
            looked_out: Vec::new(),
        }
    }

    fn wall(x: f32, y: f32) -> Spot {
        Spot { at: (round(x / SPOT_GRID_M), round(y / SPOT_GRID_M)), x, y, since_ms: 0, is_measured: true, times: 3, last_ms: 0, missed: 0, is_changed: false }
    }

    #[test]
    fn asks_for_the_way_and_the_room_before_it_chooses() {
        let mut l = at_start(0.0, 1_000);
        assert_eq!(l.next(&Asked { way_deg: None, ..good(&[]) }), Err(Question::Way));
        assert_eq!(l.next(&good(&[])), Err(Question::Room(OFFSETS_DEG.to_vec())));
        assert_eq!(l.next(&good(&[true; 12])), Ok(STAND));
        assert_eq!((l.target_deg, l.waiting_since_ms, l.tried_deg.len()), (Some(0.0), Some(1_000), 1));
        // It looks for a second, and the way is open there.
        l.now = 1_999;
        assert_eq!((l.next(&good(&[])), l.looks), (Ok(STAND), 0));
        l.now = 2_000;
        assert_eq!((l.next(&good(&[])), l.looks), (Ok(STAND), 1));
        assert_eq!((l.open_deg.len(), l.closed_deg.len(), l.target_deg), (1, 0, None));
        // Then to the nearest one on the left.
        l.now = 2_100;
        assert_eq!(l.next(&good(&[true; 11])), Ok(TURN_LEFT));
        assert_eq!(l.target_deg, Some(30.0));
    }

    #[test]
    fn without_room_anywhere_it_is_done() {
        let mut l = at_start(0.0, 1_000);
        assert_eq!(l.next(&good(&[false; 12])), Ok(STAND));
        assert!(l.is_done && l.is_out_of_looks);
        let mut l = at_start(0.0, 1_000);
        let q = Asked { looked_out: vec![(1.0, 1.0); MOST_PLACES], ..good(&[]) };
        assert_eq!(l.next(&q), Ok(STAND));
        assert!(l.is_done && !l.is_out_of_looks);
    }

    #[test]
    fn before_something_plain_it_turns_all_the_way_round() {
        let mut l = at_start(5.0, 1_000);
        l.target_deg = Some(0.0);
        l.waiting_since_ms = Some(0);
        assert_eq!(l.next(&Asked { is_untrusted: true, is_nothing_to_follow: true, ..good(&[]) }), Ok(STAND));
        assert_eq!((l.round, l.index, l.looks), (LEFT_ROUND, 1, 1));
        assert_eq!(l.spots.0.len(), 3);
        assert!(l.spots.0.iter().all(|s| !s.is_measured && s.is_sure()));
    }

    #[test]
    fn a_wall_too_near_sends_it_round_the_other_way() {
        let mut l = at_start(0.0, 1_000);
        (l.round, l.index, l.looks) = (LEFT_ROUND, 1, 1);
        // 0.4 m away at 60 degrees.
        l.spots.0.push(wall(0.2, 0.3464));
        assert_eq!(l.choose(&good(&[])), Err(Question::Room(vec![30.0])));
        let mut l = LookAround { spots: l.spots, ..at_start(0.0, 1_000) };
        (l.round, l.index, l.looks) = (LEFT_ROUND, 1, 1);
        assert_eq!(l.choose(&good(&[false])), Err(Question::Room(vec![-30.0])));
        assert_eq!((l.round, l.has_reversed, l.closed_deg.as_slice()), (RIGHT_ROUND, true, &[60.0f32][..]));
    }

    #[test]
    fn turns_the_long_way_only_past_a_wall() {
        let mut spots = Spots(Vec::new());
        let pose = at_start(0.0, 0).pose;
        assert!(spots.is_turn_left(120.0, &pose) && !spots.is_turn_left(-120.0, &pose));
        spots.0.push(wall(0.0, 0.4));
        assert!(!spots.is_turn_left(120.0, &pose) && !spots.is_turn_left(-120.0, &pose));
        // One on each side: then the short way.
        spots.0.push(wall(0.0, -0.4));
        assert!(spots.is_turn_left(120.0, &pose));
    }

    #[test]
    fn a_wall_is_sure_after_three_pictures_and_until_more_show_none() {
        let pose = at_start(0.0, 0).pose;
        let foot = [(0.6, 0.0)];
        let mut spots = Spots(Vec::new());
        for (k, is_sure) in [(1, false), (2, false), (3, true)] {
            spots.see(&foot, &foot, &[], &pose, k * 100);
            assert_eq!((spots.0.len(), spots.0[0].is_sure()), (1, is_sure));
        }
        // Nothing seen there is no evidence, nor is the floor beside it.
        spots.see(&[], &[], &[], &pose, 400);
        spots.see(&[], &[], &[(0.9, 0.3)], &pose, 500);
        assert_eq!(spots.0[0].missed, 0);
        for k in 1..=4 {
            spots.see(&[], &[], &[(0.9, 0.0)], &pose, 500 + k);
            assert_eq!((spots.0[0].missed as i64, spots.0[0].is_sure()), (k, k <= 3));
        }
        // Seen twice with too long a pause between: that is once.
        let mut spots = Spots(Vec::new());
        spots.see(&foot, &foot, &[], &pose, 0);
        spots.see(&foot, &foot, &[], &pose, 2_001);
        assert_eq!(spots.0[0].times, 1);
    }

    #[test]
    fn facing_something_it_cannot_see_for_a_second_closes_that_way() {
        let mut l = at_start(0.0, 5_000);
        l.open_deg = vec![10.0, 40.0];
        let (mut since, mut last) = (0, 0);
        assert!(!l.is_facing_blind(15.0, &mut since, &mut last));
        for now in [5_000, 5_300, 5_600, 5_900] {
            l.now = now;
            assert!(l.is_facing_blind(14.0, &mut since, &mut last) && l.closed_deg.is_empty());
        }
        l.now = 6_000;
        assert!(l.is_facing_blind(14.0, &mut since, &mut last));
        assert_eq!((since, last, l.looks, l.round), (5_000, 6_000, 1, LEFT_ROUND));
        assert_eq!((l.open_deg.as_slice(), l.closed_deg.as_slice(), l.spots.0.len()), (&[40.0f32][..], &[0.0f32][..], 3));
    }
}
