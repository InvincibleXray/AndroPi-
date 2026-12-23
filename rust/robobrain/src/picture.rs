//! Corners, grain and small pictures. Pictures are one byte of brightness per pixel, row by row.

/// Side of a pixel block that becomes one pixel of a small picture.
pub const SCALE: usize = 4;

/// Quarter-size picture, see `SmallImage.of`.
pub fn small(luma: &[u8], width: usize, height: usize) -> Vec<f32> {
    let (w, h) = (width / SCALE, height / SCALE);
    let mut out = Vec::with_capacity(w * h);
    for y in 0..h {
        let rows: [&[u8]; SCALE] = std::array::from_fn(|j| &luma[(y * SCALE + j) * width..][..width]);
        for x in 0..w {
            let mut sum = 0i32;
            for row in rows {
                for &p in &row[x * SCALE..x * SCALE + SCALE] {
                    sum += p as i32;
                }
            }
            out.push(sum as f32 / 16.0);
        }
    }
    out
}

/// What the visibility is made of: sum and sum of squares of the brightness, darkest, brightest, sum and sum of
/// squares of the 3 x 3 Laplacian with mirrored rims, see `VisibilityEstimator`. Whole numbers, so nothing is rounded.
pub fn clearness(luma: &[u8], width: usize, height: usize) -> [i64; 6] {
    let (mut sum, mut squares, mut low, mut high) = (0i64, 0i64, 255u8, 0u8);
    let (mut edges, mut edge_squares) = (0i64, 0i64);
    let row = |y: usize| &luma[y * width..][..width];
    for y in 0..height {
        let mid = row(y);
        let up = row(if y == 0 { 1 } else { y - 1 });
        let down = row(if y + 1 == height { height - 2 } else { y + 1 });
        let (mut s, mut s2) = (0u32, 0u32);
        for &p in mid {
            s += p as u32;
            s2 += p as u32 * p as u32;
            low = low.min(p);
            high = high.max(p);
        }
        sum += s as i64;
        squares += s2 as i64;
        let at = |x: usize, left: usize, right: usize| up[x] as i32 + down[x] as i32 + mid[left] as i32 + mid[right] as i32 - 4 * mid[x] as i32;
        let (mut e, mut e2) = (at(0, 1, 1), 0i64);
        e2 += (e * e) as i64;
        let last = at(width - 1, width - 2, width - 2);
        e += last;
        e2 += (last * last) as i64;
        let inner = width - 2;
        let (u, d, l, m, r) = (&up[1..][..inner], &down[1..][..inner], &mid[..inner], &mid[1..][..inner], &mid[2..][..inner]);
        // At most 1020 each: a few thousand squares fit into 32 bits.
        for start in (0..inner).step_by(2048) {
            let mut part = 0u32;
            for x in start..inner.min(start + 2048) {
                let v = u[x] as i32 + d[x] as i32 + l[x] as i32 + r[x] as i32 - 4 * m[x] as i32;
                e += v;
                part += (v * v) as u32;
            }
            e2 += part as i64;
        }
        edges += e as i64;
        edge_squares += e2;
    }
    [sum, squares, low as i64, high as i64, edges, edge_squares]
}

/// Settings of `ShiTomasiFeatureDetector`.
pub struct Corners {
    pub min_quality: f32,
    pub min_distance: i32,
    pub patch_radius: usize,
    pub border: usize,
    pub step: usize,
}

const COLS: usize = 8;
const ROWS: usize = 6;

/// Corners as (x, y, score), strongest first within each of 8 x 6 parts of the picture.
pub fn corners(luma: &[u8], width: usize, height: usize, max: usize, c: &Corners) -> Vec<[f32; 3]> {
    if width < c.border * 2 || height < c.border * 2 {
        return Vec::new();
    }
    let (start_x, end_x) = (c.border, width - c.border);
    let (start_y, end_y) = (c.border, height - c.border);
    let bucket_w = (end_x - start_x) / COLS;
    let bucket_h = (end_y - start_y) / ROWS;
    if bucket_w == 0 || bucket_h == 0 {
        return Vec::new();
    }
    let mut buckets: Vec<Vec<[f32; 3]>> = vec![Vec::new(); COLS * ROWS];
    let r = c.patch_radius;
    let side = 2 * r + 1;
    let mut max_score = 0.0f32;
    let (mut sxx, mut sxy, mut syy) = (vec![0i32; width], vec![0i32; width], vec![0i32; width]);

    let mut y = start_y;
    while y < end_y {
        let from = start_x - r;
        let to = end_x + r;
        sxx[from..to].fill(0);
        sxy[from..to].fill(0);
        syy[from..to].fill(0);
        for j in 0..side {
            let o = (y - r + j) * width;
            let above = &luma[o - width + from..o - width + to];
            let below = &luma[o + width + from..o + width + to];
            let left = &luma[o + from - 1..o + to - 1];
            let right = &luma[o + from + 1..o + to + 1];
            let n = to - from;
            let (xx, xy, yy) = (&mut sxx[from..to], &mut sxy[from..to], &mut syy[from..to]);
            for i in 0..n {
                let ix = right[i] as i32 - left[i] as i32;
                let iy = below[i] as i32 - above[i] as i32;
                xx[i] += ix * ix;
                xy[i] += ix * iy;
                yy[i] += iy * iy;
            }
        }
        let mut x = start_x;
        while x < end_x {
            let (mut xx, mut xy, mut yy) = (0i32, 0i32, 0i32);
            for px in x - r..=x + r {
                xx += sxx[px];
                xy += sxy[px];
                yy += syy[px];
            }
            let m00 = xx as f32 * 0.25;
            let m01 = xy as f32 * 0.25;
            let m11 = yy as f32 * 0.25;
            let trace = m00 + m11;
            let diff = m00 - m11;
            let disc = (diff * diff + 4.0 * m01 * m01).sqrt();
            let score = (trace - disc) * 0.5;
            if score > 10.0 {
                if score > max_score {
                    max_score = score;
                }
                let col = ((x - start_x) / bucket_w).min(COLS - 1);
                let row = ((y - start_y) / bucket_h).min(ROWS - 1);
                buckets[row * COLS + col].push([x as f32, y as f32, score]);
            }
            x += c.step;
        }
        y += c.step;
    }
    if max_score <= 0.0 {
        return Vec::new();
    }

    let threshold = max_score * c.min_quality;
    let quota = (max / (COLS * ROWS) + 1).max(1);
    let near = (c.min_distance * c.min_distance) as f32;
    let mut selected: Vec<[f32; 3]> = Vec::with_capacity(max + quota);
    for b in &mut buckets {
        if b.is_empty() {
            continue;
        }
        b.sort_by(|p, q| q[2].total_cmp(&p[2])); // keeps the order of equal ones
        let mut added = 0;
        for p in b.iter() {
            if p[2] < threshold {
                break;
            }
            let is_far = selected.iter().all(|s| {
                let (dx, dy) = (p[0] - s[0], p[1] - s[1]);
                dx * dx + dy * dy >= near
            });
            if is_far {
                selected.push(*p);
                added += 1;
                if added >= quota {
                    break;
                }
            }
        }
        if selected.len() >= max {
            break;
        }
    }
    selected.truncate(max);
    selected
}

const NOISE_STEP: usize = 24;
const NOISE_SIDE: usize = 6;

/// Grain of the smoothest fifth of small patches, see `NoisyPicture.noise`.
pub fn noise(luma: &[u8], width: usize, height: usize) -> f32 {
    let mut found = Vec::new();
    for y in (0..height.saturating_sub(NOISE_SIDE)).step_by(NOISE_STEP) {
        for x in (0..width.saturating_sub(NOISE_SIDE + 1)).step_by(NOISE_STEP) {
            let mut sum = 0i32;
            for j in 0..NOISE_SIDE {
                let row = &luma[(y + j) * width + x..][..NOISE_SIDE + 1];
                for i in 0..NOISE_SIDE {
                    let d = row[i + 1] as i32 - row[i] as i32;
                    sum += d * d;
                }
            }
            found.push((sum as f32 / (2.0 * NOISE_SIDE as f32 * NOISE_SIDE as f32)).sqrt());
        }
    }
    if found.is_empty() {
        return 0.0;
    }
    found.sort_by(f32::total_cmp);
    found[found.len() / 5]
}

/// Mean of 5 x 5 pixels; the border stays as it is, see `NoisyPicture.average5`.
pub fn average5(luma: &[u8], w: usize, h: usize) -> Vec<u8> {
    let mut out = luma.to_vec();
    if w < 5 || h < 5 {
        return out;
    }
    let mut rows = vec![0i32; w * h];
    for (row, sums) in luma.chunks_exact(w).zip(rows.chunks_exact_mut(w)) {
        let mut s: i32 = row[..5].iter().map(|&p| p as i32).sum();
        for x in 2..w - 2 {
            sums[x] = s;
            if x + 3 < w {
                s += row[x + 3] as i32 - row[x - 2] as i32;
            }
        }
    }
    let mut sums = vec![0i32; w];
    for y in 0..5 {
        for x in 0..w {
            sums[x] += rows[y * w + x];
        }
    }
    for y in 2..h - 2 {
        for x in 2..w - 2 {
            out[y * w + x] = ((sums[x] + 12) / 25) as u8;
        }
        if y + 3 < h {
            for x in 0..w {
                sums[x] += rows[(y + 3) * w + x] - rows[(y - 2) * w + x];
            }
        }
    }
    out
}
