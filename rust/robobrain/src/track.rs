//! Follows points from one picture to the next (Lucas-Kanade), see `LucasKanadeOpticalFlow` and `SmallImage.coarse`.

use crate::picture::SCALE;

/// One picture of brightness bytes.
#[derive(Clone, Copy)]
pub struct Picture<'a> {
    pub luma: &'a [u8],
    pub width: usize,
    pub height: usize,
}

/// One quarter-size picture.
#[derive(Clone, Copy)]
pub struct Small<'a> {
    pub px: &'a [f32],
    pub w: usize,
    pub h: usize,
}

/// Settings of `LucasKanadeOpticalFlow`.
pub struct Settings {
    pub radius: i32,
    pub max_iterations: i32,
    pub min_eig: f32,
    pub max_error: f32,
}

/// Numbers per point in the answer: x, y, confidence, 1 when valid.
pub const OUT: usize = 4;

/// Like `Float.coerceIn`: a value that is not a number stays one.
#[inline(always)]
fn within(v: f32, low: f32, high: f32) -> f32 {
    if v < low {
        low
    } else if v > high {
        high
    } else {
        v
    }
}

#[inline(always)]
fn at(p: &Picture, x: f32, y: f32) -> f32 {
    let cx = within(x, 0.0, p.width as f32 - 2.0);
    let cy = within(y, 0.0, p.height as f32 - 2.0);
    let (x0, y0) = (cx as i32, cy as i32);
    let (fx, fy) = (cx - x0 as f32, cy - y0 as f32);
    let o = y0 as usize * p.width + x0 as usize;
    let top = &p.luma[o..o + 2];
    let bottom = &p.luma[o + p.width..o + p.width + 2];
    let a = top[0] as f32 * (1.0 - fx) + top[1] as f32 * fx;
    let b = bottom[0] as f32 * (1.0 - fx) + bottom[1] as f32 * fx;
    a * (1.0 - fy) + b * fy
}

impl Small<'_> {
    #[inline(always)]
    fn at(&self, x: f32, y: f32) -> f32 {
        let cx = within(x, 0.0, self.w as f32 - 1.001);
        let cy = within(y, 0.0, self.h as f32 - 1.001);
        let (x0, y0) = (cx as i32, cy as i32);
        let (fx, fy) = (cx - x0 as f32, cy - y0 as f32);
        let i = y0 as usize * self.w + x0 as usize;
        let top = &self.px[i..i + 2];
        let bottom = &self.px[i + self.w..i + self.w + 2];
        (top[0] * (1.0 - fx) + top[1] * fx) * (1.0 - fy) + (bottom[0] * (1.0 - fx) + bottom[1] * fx) * fy
    }
}

const COARSE_RADIUS: i32 = 3;
const COARSE_N: usize = 49;
const COARSE_ITERATIONS: usize = 8;
const COARSE_REACH_PX: f32 = 24.0;

/// Motion of the patch at (x, y) in full-size pixels, searched in the small pictures from a guess.
pub fn coarse(a: &Small, b: &Small, x: f32, y: f32, guess_x: f32, guess_y: f32) -> (f32, f32) {
    let scale = SCALE as f32;
    let px = (x - 1.5) / scale;
    let py = (y - 1.5) / scale;
    let mut u = guess_x / scale;
    let mut v = guess_y / scale;
    let (mut ix, mut iy, mut t) = ([0f32; COARSE_N], [0f32; COARSE_N], [0f32; COARSE_N]);
    let (mut g00, mut g01, mut g11) = (0f32, 0f32, 0f32);
    let mut k = 0;
    for dy in -COARSE_RADIUS..=COARSE_RADIUS {
        for dx in -COARSE_RADIUS..=COARSE_RADIUS {
            let qx = px + dx as f32;
            let qy = py + dy as f32;
            t[k] = a.at(qx, qy);
            ix[k] = (a.at(qx + 1.0, qy) - a.at(qx - 1.0, qy)) * 0.5;
            iy[k] = (a.at(qx, qy + 1.0) - a.at(qx, qy - 1.0)) * 0.5;
            g00 += ix[k] * ix[k];
            g01 += ix[k] * iy[k];
            g11 += iy[k] * iy[k];
            k += 1;
        }
    }
    let det = g00 * g11 - g01 * g01;
    let eig = (g00 + g11 - ((g00 - g11) * (g00 - g11) + 4.0 * g01 * g01).sqrt()) / 2.0;
    if det <= 1e-3 || eig < 20.0 {
        return (guess_x, guess_y);
    }
    for _ in 0..COARSE_ITERATIONS {
        let (mut b0, mut b1) = (0f32, 0f32);
        k = 0;
        for dy in -COARSE_RADIUS..=COARSE_RADIUS {
            for dx in -COARSE_RADIUS..=COARSE_RADIUS {
                let d = b.at(px + u + dx as f32, py + v + dy as f32) - t[k];
                b0 += ix[k] * d;
                b1 += iy[k] * d;
                k += 1;
            }
        }
        let du = -(g11 * b0 - g01 * b1) / det;
        let dv = -(g00 * b1 - g01 * b0) / det;
        u += du;
        v += dv;
        if du * du + dv * dv < 1e-3 {
            break;
        }
    }
    if (u * scale - guess_x).abs() > COARSE_REACH_PX || (v * scale - guess_y).abs() > COARSE_REACH_PX {
        return (guess_x, guess_y);
    }
    (u * scale, v * scale)
}

/// Follows `points` (x, y, x, y, ...) from `prev` to `now`, each search starting at `guess` (dx, dy, ...).
pub fn track(prev: &Picture, now: &Picture, points: &[f32], guess: &[f32], s: &Settings) -> Vec<f32> {
    let side = (2 * s.radius + 1) as usize;
    let n = side * side;
    let (mut ix, mut iy, mut t) = (vec![0f32; n], vec![0f32; n], vec![0f32; n]);
    let mut out = Vec::with_capacity(points.len() / 2 * OUT);
    for (p, g) in points.chunks_exact(2).zip(guess.chunks_exact(2)) {
        out.extend_from_slice(&track_one(prev, now, p[0], p[1], g[0], g[1], s, &mut ix, &mut iy, &mut t));
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn track_one(
    prev: &Picture, now: &Picture, px: f32, py: f32, guess_x: f32, guess_y: f32, s: &Settings,
    ix: &mut [f32], iy: &mut [f32], t: &mut [f32],
) -> [f32; OUT] {
    let w = s.radius;
    let (width, height) = (prev.width as f32, prev.height as f32);
    let edge = (w + 2) as f32;
    let not_followed = [px, py, 0.0, 0.0];
    if px < edge || px > width - w as f32 - 2.0 || py < edge || py > height - w as f32 - 2.0 {
        return not_followed;
    }

    let (mut g00, mut g01, mut g11) = (0f32, 0f32, 0f32);
    let mut k = 0;
    for dy in -w..=w {
        for dx in -w..=w {
            let x = px + dx as f32;
            let y = py + dy as f32;
            let gx = (at(prev, x + 1.0, y) - at(prev, x - 1.0, y)) * 0.5;
            let gy = (at(prev, x, y + 1.0) - at(prev, x, y - 1.0)) * 0.5;
            t[k] = at(prev, x, y);
            ix[k] = gx;
            iy[k] = gy;
            g00 += gx * gx;
            g01 += gx * gy;
            g11 += gy * gy;
            k += 1;
        }
    }
    let det = g00 * g11 - g01 * g01;
    let trace = g00 + g11;
    let disc = ((g00 - g11) * (g00 - g11) + 4.0 * g01 * g01).max(0.0).sqrt();
    let min_eig = (trace - disc) * 0.5;
    if min_eig < s.min_eig || det <= 1e-6 {
        return not_followed;
    }
    let inv = 1.0 / det;

    let (mut u, mut v) = (guess_x, guess_y);
    let mut converged = false;
    for _ in 0..s.max_iterations {
        let cur_x = px + u;
        let cur_y = py + v;
        if cur_x < edge || cur_x > width - w as f32 - 2.0 || cur_y < edge || cur_y > height - w as f32 - 2.0 {
            break;
        }
        let (mut b0, mut b1) = (0f32, 0f32);
        k = 0;
        for dy in -w..=w {
            for dx in -w..=w {
                let it = at(now, cur_x + dx as f32, cur_y + dy as f32) - t[k];
                b0 += ix[k] * it;
                b1 += iy[k] * it;
                k += 1;
            }
        }
        let du = -(g11 * b0 - g01 * b1) * inv;
        let dv = -(-g01 * b0 + g00 * b1) * inv;
        u += du;
        v += dv;
        if du * du + dv * dv < 0.001 {
            converged = true;
            break;
        }
    }

    let (x, y) = (px + u, py + v);
    let rim = (w + 1) as f32;
    if x < rim || x > width - w as f32 - 1.0 || y < rim || y > height - w as f32 - 1.0 {
        return [x, y, 0.0, 0.0];
    }
    let mut sum = 0f32;
    k = 0;
    for dy in -w..=w {
        for dx in -w..=w {
            sum += (at(now, x + dx as f32, y + dy as f32) - t[k]).abs();
            k += 1;
        }
    }
    let mean = sum / k as f32;
    let valid = mean <= s.max_error && converged;
    [x, y, within(1.0 - mean / s.max_error, 0.0, 1.0), if valid { 1.0 } else { 0.0 }]
}
