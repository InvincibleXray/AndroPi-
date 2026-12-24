//! Where something was seen standing on the floor, see `ObstacleMemory`; names and reasons are the same there.
//! The one part that keeps something between two calls: copying every place on every call would cost more than the
//! computing. Kotlin holds only a number for it. Every change is made on a copy that takes the place of the old
//! memory when all went well, so after a refusal or a panic Kotlin fetches the memory as it was and carries on.
//!
//! Places are kept in the order of their keys, here and in Kotlin, so that lists come out in the same order.

use crate::jni::{answer, Env, Java, Object};
use crate::map::seen_through;
use crate::math::{hypot, radians, remainder};
use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

const CELL_M: f32 = 0.10;
const FRONT_AHEAD_M: f32 = 0.11;
const MIN_RANGE_M: f32 = 0.05;
const MAX_RANGE_M: f32 = 0.80;
const MAX_LEG_RANGE_M: f32 = 1.25;
const MIN_POINTS: i32 = 4;
const HIDDEN_DEPTHS_M: [f32; 2] = [0.10, 0.20];
const THINNEST_M: f32 = 0.05;
const MAX_SONAR_M: f32 = 0.60;
const STEADY_READINGS: i32 = 3;
const MIN_PICTURES: i32 = 2;
const LASTING_PICTURES: i32 = 8;
const SEEN_THROUGH_M: f32 = 0.01;
const MIN_SEEN_THROUGH: i32 = 2;
const SEEN_BESIDE_M: (f32, f32) = (0.03, 0.06);
const MIN_SEEN_BESIDE: i32 = 1;
const FAR_M: f32 = 3.0;
const SEEN_EMPTY_MS: i64 = 15_000;
const CHECKED_WITHIN_M: f32 = 0.05;
const VIEW_STEP_M: f32 = 0.02;
const VIEW_STEP_DEG: f64 = 3.0;
const MAX_VIEWS: usize = 60;
const FORGET_MS: i64 = 30_000;
const FORGET_LASTING_MS: i64 = 180_000;
const KEEP_WITHIN_M: f32 = 0.50;

/// Ahead of the sensor and to the left of it; or x, y in the map.
type Point = (f32, f32);

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Pose {
    timestamp_ns: i64,
    x: f32,
    y: f32,
    yaw_deg: f32,
}

impl Pose {
    /// Nothing when a value is not a number.
    fn of(timestamp_ns: i64, x: f32, y: f32, yaw_deg: f32) -> Option<Pose> {
        (x.is_finite() && y.is_finite() && yaw_deg.is_finite()).then_some(Pose { timestamp_ns, x, y, yaw_deg })
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Cell {
    points: i32,
    pictures: i32,
    last_seen_ms: i64,
    sum_x: f64,
    sum_y: f64,
    seen_past: [i32; 3],
    back_points: i32,
    back_x: f64,
    back_y: f64,
    earlier: bool,
    is_checked: bool,
    empty_since_ms: Option<i64>,
}

impl Cell {
    fn x(&self) -> f32 {
        (self.sum_x / self.points as f64) as f32
    }

    fn y(&self) -> f32 {
        (self.sum_y / self.points as f64) as f32
    }

    fn at(&self) -> Point {
        (self.x(), self.y())
    }

    fn is_seen_through(&self) -> bool {
        self.seen_past[0] >= MIN_SEEN_THROUGH && self.seen_past[1] >= MIN_SEEN_BESIDE && self.seen_past[2] >= MIN_SEEN_BESIDE
    }

    fn is_solid(&self) -> bool {
        self.points >= MIN_POINTS && self.pictures >= MIN_PICTURES
    }

    fn is_outdated(&self, pose: &Pose, now_ms: i64) -> bool {
        let distance = hypot(self.x() - pose.x, self.y() - pose.y);
        let forget_ms = if self.pictures >= LASTING_PICTURES { FORGET_LASTING_MS } else { FORGET_MS };
        distance > FAR_M || (now_ms.wrapping_sub(self.last_seen_ms) > forget_ms && distance > KEEP_WITHIN_M)
    }

    fn is_known_empty(&self, now_ms: i64) -> bool {
        self.empty_since_ms.is_some_and(|since| (0..=SEEN_EMPTY_MS).contains(&now_ms.wrapping_sub(since)))
    }
}

type Cells = BTreeMap<i64, Cell>;

/// The floor as seen from one of the last places. Shared, because the memory is copied for every change.
#[derive(Clone, Debug, PartialEq)]
struct View {
    pose: Pose,
    floor: Arc<[f32]>,
}

#[derive(Clone, Debug, Default, PartialEq)]
struct Memory {
    cells: Cells,
    hidden: Cells,
    /// None: the very cell that stands in `cells` under this key, one object in two lists in Kotlin.
    lasting: BTreeMap<i64, Option<Cell>>,
    views: VecDeque<View>,
    range_yaw_deg: f32,
    range_steady: i32,
}

fn key(x: f32, y: f32) -> i64 {
    (((x / CELL_M).floor() as i64) << 32) | ((y / CELL_M).floor() as i64 & 0xffff_ffff)
}

fn in_range(points: &[Point], max_range_m: f32) -> impl Iterator<Item = Point> + '_ {
    points.iter().copied().filter(move |p| p.0 >= MIN_RANGE_M && p.0 <= max_range_m)
}

/// Each point as often as it takes for two pictures to make it solid.
fn repeated(points: &[Point]) -> Vec<Point> {
    points.iter().flat_map(|&p| std::iter::repeat(p).take((MIN_POINTS / MIN_PICTURES) as usize)).collect()
}

/// Only the front of things, strip by strip in the order in which the strips turn up.
fn fronts(points: &[Point]) -> Vec<Point> {
    let mut strips: Vec<Vec<Point>> = Vec::new();
    let mut number: HashMap<i32, usize> = HashMap::new();
    for p in in_range(points, MAX_RANGE_M) {
        let at = *number.entry((p.1 / CELL_M).floor() as i32).or_insert(strips.len());
        if at == strips.len() {
            strips.push(Vec::new());
        }
        strips[at].push(p);
    }
    let mut near = Vec::new();
    for strip in strips {
        let front = strip.iter().fold(f32::INFINITY, |a, p| a.min(p.0));
        near.extend(strip.into_iter().filter(|p| p.0 <= front + CELL_M));
    }
    near
}

/// Nothing when a place is not a number. The cells are half changed then.
fn put(cells: &mut Cells, points: impl Iterator<Item = Point>, sensor_ahead_m: f32, pose: &Pose, now_ms: i64, has_back: bool) -> Option<()> {
    let yaw = radians(pose.yaw_deg as f64);
    let (cos, sin) = (yaw.cos(), yaw.sin());
    let mut in_picture = HashSet::new();
    for (ahead, left) in points {
        let (ahead, left) = ((ahead + sensor_ahead_m) as f64, left as f64);
        let x = (pose.x as f64 + ahead * cos - left * sin) as f32;
        let y = (pose.y as f64 + ahead * sin + left * cos) as f32;
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let k = key(x, y);
        let cell = cells.entry(k).or_insert(Cell { last_seen_ms: now_ms, ..Cell::default() });
        if (cell.is_checked || cell.empty_since_ms.is_some()) && hypot(x - cell.x(), y - cell.y()) > CHECKED_WITHIN_M {
            // Another corner of the same cell, see Kotlin.
            if cell.empty_since_ms.is_some() {
                cell.points = 0;
                cell.pictures = 0;
                cell.sum_x = 0.0;
                cell.sum_y = 0.0;
                in_picture.remove(&k);
            }
            cell.is_checked = false;
            cell.empty_since_ms = None;
        }
        cell.points = cell.points.wrapping_add(1);
        cell.sum_x += x as f64;
        cell.sum_y += y as f64;
        if has_back {
            cell.back_points = cell.back_points.wrapping_add(1);
            cell.back_x += x as f64 + THINNEST_M as f64 * cos;
            cell.back_y += y as f64 + THINNEST_M as f64 * sin;
        }
        if in_picture.insert(k) {
            cell.pictures = cell.pictures.wrapping_add(1);
        }
        cell.last_seen_ms = now_ms;
        cell.seen_past = [0; 3];
    }
    Some(())
}

fn count_seen_through(places: &mut [&mut Cell], pose: &Pose, floor: &[f32], camera_ahead_m: f32) {
    if places.is_empty() || floor.is_empty() {
        return;
    }
    let at: Vec<f32> = places.iter().flat_map(|c| [c.x(), c.y()]).collect();
    let counts = seen_through(&at, floor, (pose.x, pose.y), pose.yaw_deg, camera_ahead_m, CELL_M, SEEN_THROUGH_M, SEEN_BESIDE_M);
    for (cell, n) in places.iter_mut().zip(counts.chunks_exact(3)) {
        for k in 0..3 {
            cell.seen_past[k] = cell.seen_past[k].wrapping_add(n[k]);
        }
    }
}

impl Memory {
    fn add(&mut self, points: &[Point], camera_ahead_m: f32, pose: &Pose, now_ms: i64) -> Option<()> {
        self.place(points, camera_ahead_m, pose, now_ms, true, MAX_RANGE_M)?;
        let near = fronts(points);
        self.hidden.retain(|_, c| !(c.is_outdated(pose, now_ms) || (c.empty_since_ms.is_some() && !c.is_known_empty(now_ms))));
        // Each depth counts as a picture of its own.
        for depth in HIDDEN_DEPTHS_M {
            put(&mut self.hidden, near.iter().map(|p| (p.0 + depth, p.1)), camera_ahead_m, pose, now_ms, false)?;
        }
        self.hidden.retain(|_, c| !c.is_outdated(pose, now_ms));
        self.suppose_only_unseen(camera_ahead_m, pose, now_ms);
        Some(())
    }

    fn suppose_only_unseen(&mut self, camera_ahead_m: f32, pose: &Pose, now_ms: i64) {
        let mut new: Vec<&mut Cell> = self.hidden.values_mut().filter(|c| !c.is_checked && c.is_solid()).collect();
        new.iter_mut().for_each(|c| c.is_checked = true);
        for view in self.views.iter().rev() {
            let age_ms = pose.timestamp_ns.wrapping_sub(view.pose.timestamp_ns) / 1_000_000;
            if !(0..=SEEN_EMPTY_MS).contains(&age_ms) {
                break;
            }
            let mut open: Vec<&mut Cell> = new.iter_mut().map(|c| &mut **c).filter(|c| c.empty_since_ms.is_none()).collect();
            if open.is_empty() {
                break;
            }
            count_seen_through(&mut open, &view.pose, &view.floor, camera_ahead_m);
            for c in open {
                if c.is_seen_through() {
                    c.empty_since_ms = Some(now_ms.wrapping_sub(age_ms));
                }
            }
        }
        new.iter_mut().for_each(|c| c.seen_past = [0; 3]);
    }

    fn add_legs(&mut self, legs: &[Point], pose: &Pose, now_ms: i64) -> Option<()> {
        self.place(&repeated(legs), 0.0, pose, now_ms, false, MAX_LEG_RANGE_M)
    }

    fn place(&mut self, points: &[Point], sensor_ahead_m: f32, pose: &Pose, now_ms: i64, has_back: bool, max_range_m: f32) -> Option<()> {
        put(&mut self.cells, in_range(points, max_range_m), sensor_ahead_m, pose, now_ms, has_back)?;
        for (&k, _) in self.cells.iter().filter(|(_, c)| c.pictures >= LASTING_PICTURES) {
            self.lasting.insert(k, None);
        }
        let lasting = &mut self.lasting;
        self.cells.retain(|k, c| {
            let is_gone = c.is_outdated(pose, now_ms);
            if is_gone {
                // From now on it stands only among the lasting ones.
                if let Some(place) = lasting.get_mut(k) {
                    place.get_or_insert(*c);
                }
            }
            !is_gone
        });
        Some(())
    }

    /// `distance_m` is not a number when nothing was measured.
    fn add_range(&mut self, distance_m: f32, pose: &Pose, now_ms: i64) -> Option<()> {
        let is_steady = remainder((pose.yaw_deg - self.range_yaw_deg) as f64, 360.0).abs() <= 3.0;
        self.range_steady = if is_steady { self.range_steady.wrapping_add(1) } else { 0 };
        self.range_yaw_deg = pose.yaw_deg;
        if !(distance_m >= MIN_RANGE_M && distance_m <= MAX_SONAR_M) || self.range_steady < STEADY_READINGS {
            return Some(());
        }
        self.place(&repeated(&[(distance_m, -0.05), (distance_m, 0.05)]), FRONT_AHEAD_M, pose, now_ms, false, MAX_RANGE_M)
    }

    fn nearest_ahead(&self, pose: &Pose, direction_deg: f32, half_width_m: f32, now_ms: i64) -> Option<f32> {
        let a = radians((pose.yaw_deg + direction_deg) as f64);
        let (cos, sin) = (a.cos(), a.sin());
        let mut nearest: Option<f32> = None;
        for c in self.cells.values().filter(|c| c.is_solid() && !c.is_outdated(pose, now_ms)) {
            let (dx, dy) = ((c.x() - pose.x) as f64, (c.y() - pose.y) as f64);
            let ahead = (dx * cos + dy * sin) as f32;
            let left = (-dx * sin + dy * cos) as f32;
            if ahead <= 0.0 || left.abs() > half_width_m {
                continue;
            }
            let from_front = if ahead - FRONT_AHEAD_M < 0.0 { 0.0 } else { ahead - FRONT_AHEAD_M };
            if nearest.map_or(true, |n| from_front < n) {
                nearest = Some(from_front);
            }
        }
        nearest
    }

    fn floor_seen(&mut self, camera_ahead_m: f32, pose: &Pose, floor: &[f32], now_ms: i64) {
        // A cell that stands in two of the lists is here only once.
        let measured = self.cells.values_mut().chain(self.hidden.values_mut());
        let mut all: Vec<&mut Cell> = measured.chain(self.lasting.values_mut().flatten()).collect();
        count_seen_through(&mut all, pose, floor, camera_ahead_m);
        let cells = &self.cells;
        self.lasting.retain(|k, c| !c.as_ref().or_else(|| cells.get(k)).is_some_and(Cell::is_seen_through));
        self.cells.retain(|_, c| !c.is_seen_through());
        for c in self.hidden.values_mut().filter(|c| c.is_seen_through()) {
            c.empty_since_ms = Some(now_ms);
            c.seen_past = [0; 3];
        }
        let is_new = self.views.back().map_or(true, |last| {
            hypot(pose.x - last.pose.x, pose.y - last.pose.y) >= VIEW_STEP_M
                || remainder((pose.yaw_deg - last.pose.yaw_deg) as f64, 360.0).abs() >= VIEW_STEP_DEG
        });
        if !floor.is_empty() && is_new {
            self.views.push_back(View { pose: *pose, floor: floor.into() });
            if self.views.len() > MAX_VIEWS {
                self.views.pop_front();
            }
        }
    }

    fn load_earlier(&mut self, places: &[Point]) {
        for &(x, y) in places.iter().filter(|p| p.0.is_finite() && p.1.is_finite()) {
            let place = Cell { points: 1, sum_x: x as f64, sum_y: y as f64, earlier: true, ..Cell::default() };
            self.lasting.entry(key(x, y)).or_insert(Some(place));
        }
    }

    fn lasting_positions(&self, only_earlier: bool) -> Vec<Point> {
        let all = self.lasting.iter().filter_map(|(k, c)| c.as_ref().or_else(|| self.cells.get(k)));
        all.filter(|c| c.earlier || !only_earlier).map(Cell::at).collect()
    }

    fn positions(&self, pose: &Pose, now_ms: i64) -> Vec<Point> {
        self.cells.values().filter(|c| c.is_solid() && !c.is_outdated(pose, now_ms)).map(Cell::at).collect()
    }

    fn hidden_positions(&self, pose: &Pose, now_ms: i64) -> Vec<Point> {
        let supposed = self.hidden.iter().filter(|(k, c)| {
            !self.cells.get(*k).is_some_and(Cell::is_solid) && c.empty_since_ms.is_none() && c.is_solid() && !c.is_outdated(pose, now_ms)
        });
        let mut out: Vec<Point> = supposed.map(|(_, c)| c.at()).collect();
        let walls = self.cells.values().filter(|c| c.back_points > 0 && c.is_solid() && !c.is_outdated(pose, now_ms));
        out.extend(walls.map(|c| ((c.back_x / c.back_points as f64) as f32, (c.back_y / c.back_points as f64) as f32)));
        out
    }

    /// The steadiness of the range sensor is no place and stays.
    fn clear(&mut self) {
        *self = Memory { range_yaw_deg: self.range_yaw_deg, range_steady: self.range_steady, ..Memory::default() };
    }

    /// Everything, for Kotlin, in the order of `ObstacleMemory.words`. Broken numbers go as the bits of a double.
    fn words(&self) -> Vec<i64> {
        let mut out = vec![bits(self.range_yaw_deg as f64), self.range_steady as i64];
        for list in [&self.cells, &self.hidden] {
            out.push(list.len() as i64);
            list.iter().for_each(|(&k, c)| cell_words(&mut out, k, c, 0));
        }
        out.push(self.lasting.len() as i64);
        for (&k, c) in &self.lasting {
            match c {
                Some(c) => cell_words(&mut out, k, c, 0),
                None => cell_words(&mut out, k, &Cell::default(), IS_SHARED),
            }
        }
        out.push(self.views.len() as i64);
        for v in &self.views {
            out.extend([v.pose.timestamp_ns, bits(v.pose.x as f64), bits(v.pose.y as f64), bits(v.pose.yaw_deg as f64), v.floor.len() as i64]);
            out.extend(v.floor.iter().map(|&f| bits(f as f64)));
        }
        out
    }

    /// Nothing when a number is broken or missing.
    fn of_words(words: &[i64]) -> Option<Memory> {
        let mut w = Words(words.iter());
        let mut m = Memory { range_yaw_deg: w.f64()? as f32, range_steady: w.int()?, ..Memory::default() };
        for _ in 0..w.next()? {
            let (k, c, _) = w.cell()?;
            m.cells.insert(k, c?);
        }
        for _ in 0..w.next()? {
            let (k, c, _) = w.cell()?;
            m.hidden.insert(k, c?);
        }
        for _ in 0..w.next()? {
            let (k, c, is_shared) = w.cell()?;
            if is_shared && !m.cells.contains_key(&k) {
                return None;
            }
            m.lasting.insert(k, if is_shared { None } else { Some(c?) });
        }
        for _ in 0..w.next()? {
            let pose = Pose { timestamp_ns: w.next()?, x: w.f64()? as f32, y: w.f64()? as f32, yaw_deg: w.f64()? as f32 };
            let mut floor = Vec::new();
            for _ in 0..w.next()? {
                floor.push(w.f64()? as f32);
            }
            m.views.push_back(View { pose, floor: floor.into() });
        }
        w.0.next().is_none().then_some(m)
    }
}

const IS_EARLIER: i64 = 1;
const IS_CHECKED: i64 = 2;
const IS_EMPTY: i64 = 4;
/// Among the lasting ones: the same object as in `cells`, the other numbers say nothing.
const IS_SHARED: i64 = 8;

fn bits(v: f64) -> i64 {
    v.to_bits() as i64
}

fn cell_words(out: &mut Vec<i64>, key: i64, c: &Cell, more_flags: i64) {
    let flag = |is_set: bool, flag: i64| if is_set { flag } else { 0 };
    let flags = more_flags | flag(c.earlier, IS_EARLIER) | flag(c.is_checked, IS_CHECKED) | flag(c.empty_since_ms.is_some(), IS_EMPTY);
    out.extend([key, flags, c.points as i64, c.pictures as i64, c.last_seen_ms, bits(c.sum_x), bits(c.sum_y)]);
    out.extend(c.seen_past.map(i64::from));
    out.extend([c.back_points as i64, bits(c.back_x), bits(c.back_y), c.empty_since_ms.unwrap_or(0)]);
}

struct Words<'a>(std::slice::Iter<'a, i64>);

impl Words<'_> {
    fn next(&mut self) -> Option<i64> {
        self.0.next().copied()
    }

    fn int(&mut self) -> Option<i32> {
        i32::try_from(self.next()?).ok()
    }

    fn f64(&mut self) -> Option<f64> {
        Some(f64::from_bits(self.next()? as u64)).filter(|v| v.is_finite())
    }

    /// Key, the cell if it can be one, and whether it is the one in `cells`.
    fn cell(&mut self) -> Option<(i64, Option<Cell>, bool)> {
        let (key, flags) = (self.next()?, self.next()?);
        let mut c = Cell {
            points: self.int()?,
            pictures: self.int()?,
            last_seen_ms: self.next()?,
            sum_x: self.f64()?,
            sum_y: self.f64()?,
            seen_past: [self.int()?, self.int()?, self.int()?],
            back_points: self.int()?,
            back_x: self.f64()?,
            back_y: self.f64()?,
            earlier: flags & IS_EARLIER != 0,
            is_checked: flags & IS_CHECKED != 0,
            empty_since_ms: None,
        };
        let empty_since_ms = self.next()?;
        c.empty_since_ms = (flags & IS_EMPTY != 0).then_some(empty_since_ms);
        Some((key, (c.points > 0).then_some(c), flags & IS_SHARED != 0))
    }
}

/// Every memory in use. Kotlin gets a number that is never given out twice: one that was freed finds nothing, and
/// freeing while another thread still works with it only takes it off this list.
struct Held {
    last: i64,
    all: BTreeMap<i64, Arc<Mutex<Memory>>>,
}

static HELD: Mutex<Held> = Mutex::new(Held { last: 0, all: BTreeMap::new() });

/// A panic never leaves a memory half changed, so a lock is good after one too.
fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

fn hold(memory: Memory) -> i64 {
    let mut held = lock(&HELD);
    held.last += 1;
    let handle = held.last;
    held.all.insert(handle, Arc::new(Mutex::new(memory)));
    handle
}

fn held(handle: i64) -> Option<Arc<Mutex<Memory>>> {
    lock(&HELD).all.get(&handle).cloned()
}

fn free(handle: i64) {
    let gone = lock(&HELD).all.remove(&handle);
    drop(gone);
}

fn look<T>(handle: i64, work: impl FnOnce(&Memory) -> T) -> Option<T> {
    let memory = held(handle)?;
    let memory = lock(&memory);
    Some(work(&memory))
}

/// All of the change or nothing of it.
fn change(handle: i64, work: impl FnOnce(&mut Memory) -> Option<()>) -> Option<()> {
    let memory = held(handle)?;
    let mut memory = lock(&memory);
    let mut next = memory.clone();
    work(&mut next)?;
    *memory = next;
    Some(())
}

// From here on only the way to Kotlin (`NativeMemory`). A handle that is not in use any more, a value that is not a
// number or a panic changes nothing and gives false or `null`.

fn done(env: Env, work: impl FnOnce(&Java) -> Option<()>) -> u8 {
    let mut is_done = 0;
    answer(env, |java| {
        work(java)?;
        is_done = 1;
        None
    });
    is_done
}

fn points(java: &Java, array: Object) -> Option<Vec<Point>> {
    let v = java.floats(array)?;
    (v.len() % 2 == 0).then(|| v.chunks_exact(2).map(|p| (p[0], p[1])).collect())
}

fn flat(java: &Java, places: Vec<Point>) -> Option<Object> {
    Some(java.new_doubles(&places.iter().flat_map(|p| [p.0 as f64, p.1 as f64]).collect::<Vec<_>>()))
}

/// The handle of a memory with these contents, 0 when they are refused.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_load0(env: Env, _this: Object, words: Object) -> i64 {
    let mut handle = 0;
    done(env, |java| {
        handle = hold(Memory::of_words(&java.longs(words)?)?);
        Some(())
    });
    handle
}

/// How many numbers `save0` writes, 0 when there is no such memory.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_size0(env: Env, _this: Object, handle: i64) -> i32 {
    let mut size = 0;
    done(env, |_| {
        size = look(handle, |m| m.words().len())? as i32;
        Some(())
    });
    size
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_save0(env: Env, _this: Object, handle: i64, words: Object) -> u8 {
    done(env, |java| {
        let all = look(handle, Memory::words)?;
        if java.longs(words)?.len() != all.len() {
            return None;
        }
        java.put_longs(words, &all);
        Some(())
    })
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_free0(env: Env, _this: Object, handle: i64) {
    done(env, |_| {
        free(handle);
        Some(())
    });
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_add0(
    env: Env, _this: Object, handle: i64, shown: Object, camera_ahead_m: f32, timestamp_ns: i64, x: f32, y: f32, yaw_deg: f32, now_ms: i64,
) -> u8 {
    done(env, |java| {
        let (shown, pose) = (points(java, shown)?, Pose::of(timestamp_ns, x, y, yaw_deg)?);
        change(handle, |m| m.add(&shown, camera_ahead_m, &pose, now_ms))
    })
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_addLegs0(
    env: Env, _this: Object, handle: i64, legs: Object, x: f32, y: f32, yaw_deg: f32, now_ms: i64,
) -> u8 {
    done(env, |java| {
        let (legs, pose) = (points(java, legs)?, Pose::of(0, x, y, yaw_deg)?);
        change(handle, |m| m.add_legs(&legs, &pose, now_ms))
    })
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_addRange0(
    env: Env, _this: Object, handle: i64, distance_m: f32, x: f32, y: f32, yaw_deg: f32, now_ms: i64,
) -> u8 {
    done(env, |_| {
        let pose = Pose::of(0, x, y, yaw_deg)?;
        change(handle, |m| m.add_range(distance_m, &pose, now_ms))
    })
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_floorSeen0(
    env: Env, _this: Object, handle: i64, floor: Object, camera_ahead_m: f32, timestamp_ns: i64, x: f32, y: f32, yaw_deg: f32, now_ms: i64,
) -> u8 {
    done(env, |java| {
        let (floor, pose) = (java.floats(floor)?, Pose::of(timestamp_ns, x, y, yaw_deg)?);
        if floor.len() % 2 != 0 || !floor.iter().all(|v| v.is_finite()) || !camera_ahead_m.is_finite() {
            return None;
        }
        change(handle, |m| {
            m.floor_seen(camera_ahead_m, &pose, &floor, now_ms);
            Some(())
        })
    })
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_loadEarlier0(env: Env, _this: Object, handle: i64, places: Object) -> u8 {
    done(env, |java| {
        let places = points(java, places)?;
        change(handle, |m| {
            m.load_earlier(&places);
            Some(())
        })
    })
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_clear0(env: Env, _this: Object, handle: i64) -> u8 {
    done(env, |_| {
        change(handle, |m| {
            m.clear();
            Some(())
        })
    })
}

/// The distance, or an empty array when nothing is in the way.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_nearestAhead0(
    env: Env, _this: Object, handle: i64, x: f32, y: f32, yaw_deg: f32, direction_deg: f32, half_width_m: f32, now_ms: i64,
) -> Object {
    answer(env, |java| {
        let pose = Pose::of(0, x, y, yaw_deg)?;
        if !direction_deg.is_finite() || !half_width_m.is_finite() {
            return None;
        }
        let nearest = look(handle, |m| m.nearest_ahead(&pose, direction_deg, half_width_m, now_ms))?;
        Some(java.new_doubles(&nearest.map(f64::from).into_iter().collect::<Vec<_>>()))
    })
}

/// x, y of every measured place.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_positions0(env: Env, _this: Object, handle: i64, x: f32, y: f32, now_ms: i64) -> Object {
    answer(env, |java| {
        let pose = Pose::of(0, x, y, 0.0)?;
        flat(java, look(handle, |m| m.positions(&pose, now_ms))?)
    })
}

/// x, y of every place the camera could not see.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_hiddenPositions0(env: Env, _this: Object, handle: i64, x: f32, y: f32, now_ms: i64) -> Object {
    answer(env, |java| {
        let pose = Pose::of(0, x, y, 0.0)?;
        flat(java, look(handle, |m| m.hidden_positions(&pose, now_ms))?)
    })
}

/// x, y of every lasting place, or only of those known from an earlier run.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_rust_NativeMemory_lastingPositions0(env: Env, _this: Object, handle: i64, only_earlier: u8) -> Object {
    answer(env, |java| flat(java, look(handle, |m| m.lasting_positions(only_earlier != 0))?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::panic::{catch_unwind, AssertUnwindSafe};

    const START: Pose = Pose { timestamp_ns: 0, x: 0.0, y: 0.0, yaw_deg: 0.0 };
    const HALF_WIDTH_M: f32 = 0.35 / 2.0 + 0.03;

    fn at(x: f32, y: f32, yaw_deg: f32) -> Pose {
        Pose { timestamp_ns: 0, x, y, yaw_deg }
    }

    fn later(pose: Pose, ms: i64) -> Pose {
        Pose { timestamp_ns: ms * 1_000_000, ..pose }
    }

    fn a_box() -> Vec<Point> {
        (0..5).map(|i| (0.45, -0.08 + i as f32 * 0.04)).collect()
    }

    fn with_box() -> Memory {
        let mut m = Memory::default();
        (0..4).for_each(|i| m.add(&a_box(), FRONT_AHEAD_M, &START, i * 60).unwrap());
        m
    }

    fn floor(points: &[Point]) -> Vec<f32> {
        points.iter().flat_map(|p| [p.0, p.1]).collect()
    }

    /// Floor 0.8 m ahead, that far to the left.
    fn across(left: &[f32]) -> Vec<f32> {
        left.iter().flat_map(|&l| [0.8, l]).collect()
    }

    const ALL_OVER: [f32; 7] = [-0.11, -0.08, -0.04, 0.0, 0.04, 0.08, 0.11];

    fn cm(places: Vec<Point>) -> Vec<i32> {
        let mut out: Vec<i32> = places.iter().map(|p| (p.0 * 100.0).round() as i32).collect();
        out.sort();
        out
    }

    fn near(expected: f32, actual: Option<f32>, tolerance: f32) {
        let actual = actual.expect("something is there");
        assert!((expected - actual).abs() <= tolerance, "{expected} {actual}");
    }

    fn see_thing(m: &mut Memory, t: i64) {
        (0..4).for_each(|i| m.add(&[(0.55, 0.0); 2], 0.0, &later(START, t + i), t + i).unwrap());
    }

    #[test]
    fn a_box_stays_known_and_only_what_is_in_the_way_counts() {
        let m = with_box();
        let nearest = |pose: Pose, direction: f32, now: i64| m.nearest_ahead(&pose, direction, HALF_WIDTH_M, now);
        near(0.45, nearest(START, 0.0, 10_000), 0.07);
        near(0.25, nearest(at(0.2, 0.0, 0.0), 0.0, 10_000), 0.07);
        assert_eq!(None, nearest(at(0.0, 0.0, 60.0), 0.0, 1_000), "turned away");
        assert!(nearest(at(0.0, 0.0, 22.5), -22.5, 1_000).is_some(), "that sector still looks at it");
        assert_eq!(None, nearest(at(0.0, 0.5, 0.0), 0.0, 1_000), "driven past it at the side");
        assert_eq!(None, nearest(at(1.0, 0.0, 0.0), 0.0, 1_000), "behind");
        assert_eq!(None, nearest(START, 0.0, 40_000), "forgotten from afar");
        assert!(nearest(at(0.25, 0.0, 0.0), 0.0, 400_000).is_some(), "never when nearly touching");
    }

    #[test]
    fn floor_seen_behind_it_removes_it_floor_up_to_it_does_not() {
        let mut m = with_box();
        let floor_at = |ahead: f32| floor(&(0..17).map(|i| (ahead, (-0.16 + i as f32 * 0.02) * ahead / 0.45)).collect::<Vec<_>>());
        (0..5).for_each(|_| m.floor_seen(FRONT_AHEAD_M, &START, &floor_at(0.45), 0));
        assert!(!m.positions(&START, 1_000).is_empty());
        (0..5).for_each(|_| m.floor_seen(FRONT_AHEAD_M, &START, &floor_at(0.8), 0));
        assert!(m.positions(&START, 1_000).is_empty());
    }

    #[test]
    fn range_sensor_is_remembered_but_not_while_turning() {
        let mut m = Memory::default();
        (0..10).for_each(|i| m.add_range(0.47, &at(0.0, 0.0, i as f32 * 20.0), i * 100).unwrap());
        for d in [2.0, f32::NAN, 0.60f32.next_up(), 0.05f32.next_down()] {
            (0..10).for_each(|i| m.add_range(d, &START, 1_000 + i * 100).unwrap());
        }
        assert!(m.cells.is_empty());
        (0..3).for_each(|i| m.add_range(0.47, &START, 2_000 + i * 100).unwrap());
        near(0.47, m.nearest_ahead(&START, 0.0, HALF_WIDTH_M, 2_300), 0.06);
        assert!(m.hidden_positions(&START, 2_300).is_empty());
    }

    #[test]
    fn a_leg_counts_from_the_second_picture_with_nothing_behind_it() {
        let mut m = Memory::default();
        m.add_legs(&[(1.20, 0.10), (1.30, 0.10)], &START, 0).unwrap();
        assert!(m.positions(&START, 1).is_empty());
        m.add_legs(&[(1.20, 0.10), (1.30, 0.10)], &START, 60).unwrap();
        assert_eq!(vec![120], cm(m.positions(&START, 61)));
        assert!(m.hidden_positions(&START, 61).is_empty());
    }

    #[test]
    fn what_a_thing_hides_counts_until_floor_is_seen_there() {
        let mut m = Memory::default();
        (0..4).for_each(|_| m.add(&[(0.55, 0.0); 2], 0.0, &START, 0).unwrap());
        assert_eq!(vec![60, 65, 75], cm(m.hidden_positions(&START, 0)));
        (0..2).for_each(|_| m.floor_seen(0.0, &at(0.70, -0.5, 90.0), &across(&[-0.15, -0.08, -0.01]), 0));
        assert_eq!(vec![60, 65], cm(m.hidden_positions(&START, 0)));
    }

    #[test]
    fn nothing_is_supposed_where_floor_was_seen_just_before() {
        let mut m = Memory::default();
        (0..2).for_each(|i| m.floor_seen(0.0, &at(0.75 + i as f32 * 0.03, -0.5, 90.0), &across(&ALL_OVER), 0));
        see_thing(&mut m, 100);
        assert_eq!(vec![60, 65], cm(m.hidden_positions(&START, 104)));
        see_thing(&mut m, 1_000);
        assert_eq!(vec![60, 65], cm(m.hidden_positions(&START, 1_004)));
        see_thing(&mut m, SEEN_EMPTY_MS + 2_000);
        see_thing(&mut m, SEEN_EMPTY_MS + 2_100);
        assert_eq!(vec![60, 65, 75], cm(m.hidden_positions(&START, SEEN_EMPTY_MS + 2_104)));
    }

    #[test]
    fn two_halves_of_a_look_far_apart_do_not_add_up() {
        let mut m = Memory::default();
        let beside = at(0.75, -0.5, 90.0);
        m.floor_seen(0.0, &beside, &across(&[0.0, -0.07, 0.0]), 0);
        see_thing(&mut m, 14_000);
        m.floor_seen(0.0, &later(beside, 29_000), &across(&[0.07]), 29_000);
        assert_eq!(vec![60, 65, 75], cm(m.hidden_positions(&START, 29_001)));
    }

    #[test]
    fn floor_seen_in_one_corner_of_a_cell_does_not_empty_the_other() {
        let mut m = Memory::default();
        let hide = |m: &mut Memory, x: f32, left: f32, t: i64| m.add(&[(x - 0.20, left)], 0.0, &later(START, t), t).unwrap();
        hide(&mut m, 0.72, 0.02, 100);
        (0..3).for_each(|_| m.floor_seen(0.0, &at(0.72, -0.5, 90.0), &across(&ALL_OVER), 200));
        assert_eq!(Some(200), m.hidden[&key(0.72, 0.02)].empty_since_ms);
        (0..6).for_each(|i| hide(&mut m, 0.79, 0.09, 300 + i));
        let c = m.hidden[&key(0.79, 0.09)];
        assert_eq!((6, 6, None), (c.points, c.pictures, c.empty_since_ms));
        near(0.79, Some(c.x()), 0.001);
    }

    #[test]
    fn a_lasting_place_is_the_measured_one_until_that_is_forgotten() {
        let mut m = Memory::default();
        m.load_earlier(&[(0.55, 0.0), (f32::NAN, 0.0), (2.0, 2.0)]);
        assert_eq!(vec![55, 200], cm(m.lasting_positions(true)));
        let k = key(0.55, 0.0);
        (0..8).for_each(|t| m.add(&[(0.55, 0.0)], 0.0, &START, t).unwrap());
        assert_eq!(Some(&None), m.lasting.get(&k));
        assert_eq!(vec![200], cm(m.lasting_positions(true)), "measured now");
        // Another point in the same cell moves both.
        m.add(&[(0.59, 0.0)], 0.0, &START, 8).unwrap();
        assert!(m.lasting_positions(false).contains(&m.cells[&k].at()));
        let before = m.cells[&k];
        m.add(&[], 0.0, &START, 200_000).unwrap();
        assert!(m.cells.is_empty());
        assert_eq!(Some(&Some(before)), m.lasting.get(&k));
        // Measured again it is another one, until it is well measured too.
        m.add(&[(0.55, 0.0)], 0.0, &START, 200_001).unwrap();
        assert_eq!(Some(&Some(before)), m.lasting.get(&k));
        (0..7).for_each(|t| m.add(&[(0.55, 0.0)], 0.0, &START, 200_002 + t).unwrap());
        assert_eq!(Some(&None), m.lasting.get(&k));
        // Seen through, both are gone.
        (0..3).for_each(|_| m.floor_seen(0.0, &at(0.55, -0.5, 90.0), &across(&ALL_OVER), 200_010));
        assert!(!m.cells.contains_key(&k) && !m.lasting.contains_key(&k));
    }

    #[test]
    fn clearing_keeps_only_the_steadiness_of_the_range_sensor() {
        let mut m = with_box();
        (0..3).for_each(|i| m.add_range(0.3, &at(0.0, 0.0, 7.0), 300 + i).unwrap());
        m.clear();
        assert_eq!(Memory { range_yaw_deg: 7.0, range_steady: 2, ..Memory::default() }, m);
    }

    #[test]
    fn only_the_front_of_each_strip_has_something_behind_it() {
        let shown = [(0.5, 0.05), (0.4, -0.05), (0.55, 0.05), (0.7, 0.05), (0.45, -0.05), (0.02, 0.05)];
        assert_eq!(vec![(0.5, 0.05), (0.55, 0.05), (0.4, -0.05), (0.45, -0.05)], fronts(&shown));
    }

    #[test]
    fn keys_below_zero_and_beyond_all_limits() {
        assert_eq!(0, key(0.05, 0.05));
        assert_eq!(-1, key(-0.05, -0.05));
        assert_eq!((-1i64 << 32) | 2, key(-0.05, 0.25));
        // Long.MAX_VALUE shl 32, and its low half.
        assert_eq!(-1, key(f32::MAX, f32::MAX));
    }

    /// Numbers that only look like chance.
    struct Chance(u64);

    impl Chance {
        fn below(&mut self, n: u64) -> u64 {
            self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            (self.0 >> 33) % n
        }

        fn between(&mut self, low: f32, high: f32) -> f32 {
            low + self.below(1 << 20) as f32 / (1 << 20) as f32 * (high - low)
        }
    }

    /// Kotlin may take the memory over and give it back at any moment.
    #[test]
    fn written_down_and_read_again_in_the_middle_of_a_drive_nothing_changes() {
        for seed in 0..10 {
            let mut r = Chance(seed);
            let (mut a, mut b) = (Memory::default(), Memory::default());
            let (mut pose, mut now) = (START, 1_000_000);
            let mut full = 0;
            for _ in 0..200 {
                now += if r.below(25) == 0 { r.below(200_000) as i64 } else { 60 };
                pose = later(at(pose.x + r.between(-0.03, 0.03), pose.y + r.between(-0.03, 0.03), pose.yaw_deg + r.between(-3.0, 3.0)), now);
                let shown: Vec<Point> = (0..r.below(20)).map(|_| (r.between(0.0, 0.9), r.between(-0.3, 0.3))).collect();
                let seen: Vec<Point> = (0..r.below(20)).map(|_| (r.between(0.2, 2.0), r.between(-0.5, 0.5))).collect();
                let distance = r.between(0.0, 0.8);
                for m in [&mut a, &mut b] {
                    m.add(&shown, 0.1, &pose, now).unwrap();
                    m.add_legs(&shown, &pose, now).unwrap();
                    m.add_range(distance, &pose, now).unwrap();
                    m.floor_seen(0.1, &pose, &floor(&seen), now);
                    m.load_earlier(&seen[..seen.len().min(1)]);
                }
                b = Memory::of_words(&b.words()).unwrap();
                assert_eq!(a, b);
                if !a.cells.is_empty() && !a.hidden.is_empty() && !a.lasting.is_empty() && !a.views.is_empty() {
                    full += 1;
                }
            }
            assert!(full > 50, "{full}");
        }
    }

    #[test]
    fn broken_words_are_refused() {
        let words = with_box().words();
        assert!(Memory::of_words(&words).is_some());
        assert!(Memory::of_words(&[]).is_none());
        assert!(Memory::of_words(&words[..words.len() - 1]).is_none());
        assert!(Memory::of_words(&[&words[..], &[0]].concat()).is_none());
        let mut nan = words.clone();
        nan[0] = bits(f64::NAN);
        assert!(Memory::of_words(&nan).is_none());
        // Shared with a cell that is not there.
        let mut alone = Memory::default();
        alone.lasting.insert(5, None);
        assert!(Memory::of_words(&alone.words()).is_none());
    }

    #[test]
    fn a_refused_or_broken_change_leaves_the_memory_as_it_was() {
        let handle = hold(with_box());
        let before = look(handle, Memory::clone).unwrap();
        assert_eq!(None, change(handle, |m| m.add(&[(0.4, 0.0), (0.4, f32::NAN)], 0.0, &START, 500)));
        assert_eq!(None, change(handle, |m| m.add_legs(&[(0.4, 0.0), (0.4, f32::INFINITY)], &START, 500)));
        let panic = catch_unwind(AssertUnwindSafe(|| {
            change(handle, |m| {
                m.clear();
                panic!("in the middle")
            })
        }));
        assert!(panic.is_err());
        assert_eq!(Some(before), look(handle, Memory::clone));
        free(handle);
    }

    #[test]
    fn a_handle_that_was_freed_finds_nothing_and_never_comes_back() {
        let first = hold(with_box());
        let in_use = held(first).unwrap();
        free(first);
        free(first);
        assert!(!lock(&in_use).cells.is_empty(), "who still works with it may go on");
        assert_eq!(None, look(first, Memory::words));
        assert_eq!(None, change(first, |_| Some(())));
        let second = hold(Memory::default());
        assert!(second > first && look(0, |_| ()).is_none() && look(-1, |_| ()).is_none());
        free(second);
    }
}
