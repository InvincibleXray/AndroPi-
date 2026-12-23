//! Numbers the way Java makes them, so that Rust and Kotlin agree to the last bit.

use std::f64::consts::PI;

/// `Math.hypot` of two floats.
#[inline]
pub fn hypot(a: f32, b: f32) -> f32 {
    (a as f64).hypot(b as f64) as f32
}

/// `Math.round(float)`: halves go up, also below zero.
#[inline]
pub fn round(v: f32) -> i32 {
    (v as f64 + 0.5).floor() as i32
}

/// `Math.IEEEremainder`, exact.
pub fn remainder(x: f64, y: f64) -> f64 {
    let y = y.abs();
    let mut r = (x % (y + y)).abs();
    let half = 0.5 * y;
    if r > half {
        r -= y;
        if r >= half {
            r -= y;
        }
    }
    if x.is_sign_negative() {
        -r
    } else {
        r
    }
}

#[inline]
pub fn radians(degrees: f64) -> f64 {
    degrees / 180.0 * PI
}

#[inline]
pub fn degrees(radians: f64) -> f64 {
    radians * 180.0 / PI
}

/// `Float.coerceIn`: a value that is not a number stays one.
#[inline]
pub fn within(v: f32, low: f32, high: f32) -> f32 {
    if v < low {
        low
    } else if v > high {
        high
    } else {
        v
    }
}

/// `values.sorted()` of floats and the middle of them, the mean of two for an even count.
pub fn median(values: &[f32]) -> f32 {
    if values.is_empty() {
        return 0.0;
    }
    let mut v = values.to_vec();
    v.sort_by(f32::total_cmp);
    let mid = v.len() / 2;
    if v.len() % 2 == 0 {
        (v[mid - 1] + v[mid]) / 2.0
    } else {
        v[mid]
    }
}

/// `java.util.PriorityQueue`: which of two equal entries comes first depends on how it is built.
pub struct JavaQueue<T, F: Fn(&T, &T) -> std::cmp::Ordering> {
    q: Vec<T>,
    compare: F,
}

impl<T: Copy, F: Fn(&T, &T) -> std::cmp::Ordering> JavaQueue<T, F> {
    pub fn new(compare: F) -> Self {
        JavaQueue { q: Vec::new(), compare }
    }

    pub fn add(&mut self, x: T) {
        let mut k = self.q.len();
        self.q.push(x);
        while k > 0 {
            let parent = (k - 1) / 2;
            if (self.compare)(&x, &self.q[parent]).is_ge() {
                break;
            }
            self.q[k] = self.q[parent];
            k = parent;
        }
        self.q[k] = x;
    }

    pub fn poll(&mut self) -> Option<T> {
        let first = *self.q.first()?;
        let x = self.q.pop()?;
        let n = self.q.len();
        if n > 0 {
            let mut k = 0;
            while k < n / 2 {
                let mut child = 2 * k + 1;
                if child + 1 < n && (self.compare)(&self.q[child], &self.q[child + 1]).is_gt() {
                    child += 1;
                }
                if (self.compare)(&x, &self.q[child]).is_le() {
                    break;
                }
                self.q[k] = self.q[child];
                k = child;
            }
            self.q[k] = x;
        }
        Some(first)
    }
}
