//! Floor texture matching for drift correction on a small robot with a forward-looking phone camera.
//! Odometry heading stays close over a loop, while position drifts slowly; projecting the visible floor
//! into a map-aligned bird's-eye grid lets masked normalised cross-correlation recover `(dx, dy, dyaw)`
//! when the robot revisits a patch from any heading. False "sure" matches shift the whole map, so every
//! uncertain case stays silent.

/// Grid cell size of the fine bird's-eye view, in metres (1 cm).
pub const CELL_M: f32 = 0.01;
/// Number of image column blocks carried in `obstacle_free_to_m`.
pub const OBSTACLE_BLOCKS: usize = 16;

// Floor patch limits from the camera mount and foreshortening budget.
const MIN_AHEAD_M: f32 = 0.25;
const MAX_AHEAD_M: f32 = 1.60;
const MAX_FOOTPRINT_M: f32 = 0.025;
const MAX_IMAGE_SIDE: usize = 16_384;
const MAX_GRID_SIDE: usize = 400;
const MAX_ROTATED_SIDE: usize = 640;
const BBOX_SAMPLES: usize = 128;

// Local mean removal (~15 cm x 15 cm) removes slow shadows and exposure offsets.
const LOCAL_MEAN_RADIUS: usize = 7;
const MIN_MEAN_CELLS: u32 = 25;

// Noise estimation via Immerkaer's 3x3 Laplacian ignores linear ramps and smooth textures.
const NOISE_GRID_STEP: usize = 3;
const MAD_TO_SIGMA: f32 = 1.4826;

// Coarse pyramid level (4 cm cells averaged over a 6 cm box to keep peaks visible between grid lines).
const COARSE_FACTOR: usize = 4;
const COARSE_CELL_M: f32 = CELL_M * COARSE_FACTOR as f32;
const COARSE_BOX: i32 = 6;
const COARSE_CENTER_SHIFT_M: f32 = 1.5 * CELL_M;
const MIN_COARSE_FILL: u32 = 18;
const COARSE_YAW_STEP_DEG: f32 = 2.0;
const MIN_BILINEAR_WEIGHT: f32 = 0.75;

// Matching, peak-width exclusion, and conservative certainty thresholds.
const SECOND_MARGIN_M: f32 = 0.15;
const MIN_OVERLAP_CELLS: usize = 1500;
const MIN_SECOND_OVERLAP_CELLS: usize = 1000;
const MIN_COARSE_INNER_CELLS: usize = 85;
const MIN_COARSE_SECOND_CELLS: usize = 60;
const MIN_CONTRAST_LUMA: f32 = 4.0;
const MIN_CONTRAST_NOISE_RATIO: f32 = 2.0;
const MIN_SCORE: f32 = 0.60;
const MIN_MARGIN: f32 = 0.15;
const MIN_PEAK_SEP_M: f32 = 0.06;
const MAX_PEAK_RADIUS_M: f32 = 0.14;
const PEAK_HALF_HEIGHT: f32 = 0.50;
const PEAK_MARGIN_M: f32 = 0.01;
const VALLEY_EPS: f32 = 0.03;

// Coarse-to-fine search controls.
const MAX_INNER_CANDIDATES: usize = 3;
const INNER_CANDIDATE_RATIO: f32 = 0.60;
const MAX_SECOND_CANDIDATES: usize = 6;
const SECOND_CANDIDATE_RATIO: f32 = 0.35;
const SECOND_ALT_ANGLE_RATIO: f32 = 0.50;
const MAX_SECOND_ALT_ANGLES: usize = 2;
const ALT_ANGLE_DIFF_DEG: f32 = 1.5;
const FINE_CLIMB_STEPS: usize = 4;
const FINE_YAW_STEP_DEG: f32 = 0.5;
const FINE_YAW_EDGE_RISE_EPS: f32 = 0.005;
const MIN_PARABOLA_CURVATURE: f32 = 1e-6;
const MIN_DENOM: f64 = 1e-12;
const COARSE_MIN_SEPARATION_SQ: i32 = 4;

// Compact versioned serialization header.
const MAGIC: [u8; 4] = *b"FLRV";
const FORMAT_VERSION: u8 = 1;
const FORMAT_FLAGS: u8 = 0;
const HEADER_LEN: usize = 42;
const CHECKSUM_LEN: usize = 4;
const QUANT_MAX: f32 = 127.0;
const QUANT_RESERVED_INVALID: i8 = -128;

/// Camera intrinsics and mounting geometry used to project pixels onto the horizontal floor plane.
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub width: usize,
    pub height: usize,
    pub fx: f32,
    pub fy: f32,
    /// Height of the lens optical centre above the floor, in metres.
    pub height_m: f32,
    /// Downward pitch below the horizon in degrees (negative tilts slightly upward).
    pub pitch_deg: f32,
    /// Distance of the lens ahead of the robot centre, in metres.
    pub ahead_m: f32,
}

/// Robot pose on the map: east (`x`), north (`y`) in metres, and heading (`yaw_deg`, 0 = east, +90 = north).
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub yaw_deg: f32,
}

/// Outcome of comparing a current view against a known view.
/// Add `(dx, dy, dyaw)` to `now`'s odometry pose only when `sure` is true.
#[derive(Clone, Copy, Debug)]
pub struct Match {
    /// East correction to add to `now`'s pose, in metres.
    pub dx: f32,
    /// North correction to add to `now`'s pose, in metres.
    pub dy: f32,
    /// Heading correction to add to `now`'s pose, in degrees.
    pub dyaw: f32,
    /// Best masked normalised cross-correlation in the inner search area.
    pub score: f32,
    /// Best score at least 6 cm (and one peak width) away inside the extended search area.
    pub second: f32,
    /// Number of mutually visible 1 cm cells at the best alignment.
    pub overlap_cells: usize,
    /// Lower of the two overlap standard deviations, in luma units.
    pub contrast: f32,
    /// True only when overlap, contrast, score, peak separation and interior placement all pass.
    pub sure: bool,
}

impl Match {
    fn none() -> Self {
        Match {
            dx: 0.0,
            dy: 0.0,
            dyaw: 0.0,
            score: 0.0,
            second: 0.0,
            overlap_cells: 0,
            contrast: 0.0,
            sure: false,
        }
    }
}

/// Map-aligned bird's-eye grid of mean-removed floor brightness with a validity mask.
#[derive(Clone, Debug)]
pub struct View {
    fine: Grid,
    coarse: Grid,
    pose_x: f32,
    pose_y: f32,
    yaw_deg: f32,
    noise_luma: f32,
    valid_cells: usize,
    // Centroid of valid fine cells relative to `(pose_x, pose_y)` for compensating yaw pivots.
    centroid_x: f32,
    centroid_y: f32,
}

/// Rectangular float grid aligned to integer multiples of the cell size.
/// Masked-out cells hold `0.0` in both `data` and `mask` so correlation loops run branchlessly.
#[derive(Clone, Debug)]
struct Grid {
    origin_ix: i32,
    origin_iy: i32,
    w: usize,
    h: usize,
    data: Vec<f32>,
    mask: Vec<f32>,
    /// Per-row half-open `[start, end)` bounds of valid cells (`start == end` when empty).
    spans: Vec<(usize, usize)>,
}

impl Grid {
    fn empty() -> Self {
        Grid {
            origin_ix: 0,
            origin_iy: 0,
            w: 0,
            h: 0,
            data: Vec::new(),
            mask: Vec::new(),
            spans: Vec::new(),
        }
    }
}

/// Two-dimensional summed-area table for exact masked box averages.
struct SumTable {
    w: usize,
    h: usize,
    sum: Vec<f64>,
    cnt: Vec<u32>,
}

impl SumTable {
    fn build(data: &[f32], mask: &[f32], w: usize, h: usize) -> Self {
        let sw = w + 1;
        let mut sum = vec![0.0f64; (h + 1) * sw];
        let mut cnt = vec![0u32; (h + 1) * sw];
        for y in 0..h {
            let mut row_sum = 0.0f64;
            let mut row_cnt = 0u32;
            let src = y * w;
            let prev = y * sw;
            let cur = (y + 1) * sw;
            for x in 0..w {
                if mask[src + x] > 0.5 {
                    row_sum += data[src + x] as f64;
                    row_cnt += 1;
                }
                sum[cur + x + 1] = sum[prev + x + 1] + row_sum;
                cnt[cur + x + 1] = cnt[prev + x + 1] + row_cnt;
            }
        }
        SumTable { w, h, sum, cnt }
    }

    /// Sums over the half-open box `[x0, x1) x [y0, y1)`, clamped to table bounds.
    fn query(&self, x0: i32, y0: i32, x1: i32, y1: i32) -> (f64, u32) {
        let cx0 = x0.clamp(0, self.w as i32) as usize;
        let cy0 = y0.clamp(0, self.h as i32) as usize;
        let cx1 = x1.clamp(0, self.w as i32) as usize;
        let cy1 = y1.clamp(0, self.h as i32) as usize;
        if cx0 >= cx1 || cy0 >= cy1 {
            return (0.0, 0);
        }
        let sw = self.w + 1;
        let s = (self.sum[cy1 * sw + cx1] + self.sum[cy0 * sw + cx0])
            - (self.sum[cy0 * sw + cx1] + self.sum[cy1 * sw + cx0]);
        // Add positive terms first so unsigned subtraction can never underflow.
        let c = (self.cnt[cy1 * sw + cx1] + self.cnt[cy0 * sw + cx0])
            - (self.cnt[cy0 * sw + cx1] + self.cnt[cy1 * sw + cx0]);
        (s, c)
    }
}

#[derive(Clone, Copy, Debug)]
struct Ncc {
    score: f32,
    overlap_cells: usize,
    std_a: f32,
    std_b: f32,
}

#[derive(Clone, Copy, Debug)]
struct CoarsePeak {
    csx: i32,
    csy: i32,
    angle: f32,
    score: f32,
}

#[derive(Clone, Copy, Debug)]
struct YawEval {
    dyaw: f32,
    bx: i32,
    by: i32,
    ncc: Ncc,
    peak_score: f32,
}

impl View {
    /// Builds a map-aligned bird's-eye floor view from a row-major 8-bit luma image.
    /// Returns `None` when the camera parameters or buffer size are invalid.
    pub fn from_luma(
        luma: &[u8],
        cam: &Camera,
        pose: Pose,
        obstacle_free_to_m: &[f32; OBSTACLE_BLOCKS],
    ) -> Option<Self> {
        let expected = cam.width.checked_mul(cam.height)?;
        if cam.width < 2
            || cam.height < 2
            || cam.width > MAX_IMAGE_SIDE
            || cam.height > MAX_IMAGE_SIDE
            || luma.len() != expected
        {
            return None;
        }
        if !cam.fx.is_finite()
            || !cam.fy.is_finite()
            || cam.fx <= 0.0
            || cam.fy <= 0.0
            || !cam.height_m.is_finite()
            || cam.height_m <= 0.0
            || !cam.pitch_deg.is_finite()
            || !cam.ahead_m.is_finite()
            || !pose.x.is_finite()
            || !pose.y.is_finite()
            || !pose.yaw_deg.is_finite()
        {
            return None;
        }

        let (sin_p64, cos_p64) = (cam.pitch_deg as f64).to_radians().sin_cos();
        let (sin_y64, cos_y64) = (pose.yaw_deg as f64).to_radians().sin_cos();
        let (sin_p, cos_p) = (sin_p64 as f32, cos_p64 as f32);
        let (sin_y, cos_y) = (sin_y64 as f32, cos_y64 as f32);

        let (min_x, max_x, min_y, max_y) =
            match visible_map_bounds(cam, pose, sin_p, cos_p, sin_y, cos_y) {
                Some(b) => b,
                None => return Some(View::empty(pose, 0.0)),
            };

        let origin_ix = (min_x / CELL_M as f64).floor() as i32 - 1;
        let max_ix = (max_x / CELL_M as f64).ceil() as i32 + 1;
        let origin_iy = (min_y / CELL_M as f64).floor() as i32 - 1;
        let max_iy = (max_y / CELL_M as f64).ceil() as i32 + 1;
        if max_ix < origin_ix || max_iy < origin_iy {
            return Some(View::empty(pose, 0.0));
        }
        let w = (max_ix - origin_ix + 1) as usize;
        let h = (max_iy - origin_iy + 1) as usize;
        if w > MAX_GRID_SIDE || h > MAX_GRID_SIDE {
            return None;
        }

        let total = w * h;
        let mut raw = vec![0.0f32; total];
        let mut mask = vec![0.0f32; total];
        let mut noise_samples = Vec::with_capacity(total / (NOISE_GRID_STEP * NOISE_GRID_STEP) + 1);

        let cx = cam.width as f32 * 0.5;
        let cy = cam.height as f32 * 0.5;
        let max_col = (cam.width - 1) as f32;
        let max_row = (cam.height - 1) as f32;
        let cos_p2 = cos_p * cos_p;
        let inv_h_fy = 1.0 / (cam.height_m * cam.fy);
        // Subtract pose in f64 so large map coordinates keep sub-millimetre precision.
        let off_x = (origin_ix as f64 * CELL_M as f64 - pose.x as f64) as f32;
        let off_y = (origin_iy as f64 * CELL_M as f64 - pose.y as f64) as f32;

        for gy in 0..h {
            let ry = off_y + gy as f32 * CELL_M;
            let row_off = gy * w;
            let sample_noise_row = gy % NOISE_GRID_STEP == 0;
            for gx in 0..w {
                let rx = off_x + gx as f32 * CELL_M;
                let ahead = rx * cos_y + ry * sin_y;
                if ahead < MIN_AHEAD_M || ahead > MAX_AHEAD_M {
                    continue;
                }
                let left = -rx * sin_y + ry * cos_y;
                let da = ahead - cam.ahead_m;
                let depth = da * cos_p + cam.height_m * sin_p;
                if depth <= 1e-4 {
                    continue;
                }
                let v = (cam.height_m * cos_p - da * sin_p) / depth;
                let u = -left / depth;
                let col = u * cam.fx + cx;
                let row = v * cam.fy + cy;
                if col < 0.0 || row < 0.0 || col >= max_col || row >= max_row {
                    continue;
                }
                // Ground displacement of one vertical pixel step along the viewing ray.
                let footprint = (depth * depth * inv_h_fy) * (1.0 + u * u * cos_p2).sqrt();
                if footprint > MAX_FOOTPRINT_M {
                    continue;
                }

                let c0 = col.floor() as usize;
                let r0 = row.floor() as usize;
                let b0 = ((c0 as u64 * OBSTACLE_BLOCKS as u64) / cam.width as u64)
                    .min((OBSTACLE_BLOCKS - 1) as u64) as usize;
                let b1 = (((c0 + 1) as u64 * OBSTACLE_BLOCKS as u64) / cam.width as u64)
                    .min((OBSTACLE_BLOCKS - 1) as u64) as usize;
                // Written as negated `<=` so NaN obstacle limits mask the cell out.
                if !(ahead <= obstacle_free_to_m[b0] && ahead <= obstacle_free_to_m[b1]) {
                    continue;
                }

                let fx = col - c0 as f32;
                let fy = row - r0 as f32;
                let row0 = r0 * cam.width;
                let row1 = row0 + cam.width;
                let p00 = luma[row0 + c0] as f32;
                let p10 = luma[row0 + c0 + 1] as f32;
                let p01 = luma[row1 + c0] as f32;
                let p11 = luma[row1 + c0 + 1] as f32;
                let top = p00 + (p10 - p00) * fx;
                let bot = p01 + (p11 - p01) * fx;
                raw[row_off + gx] = top + (bot - top) * fy;
                mask[row_off + gx] = 1.0;

                if sample_noise_row && gx % NOISE_GRID_STEP == 0 {
                    let ic = col.round() as usize;
                    let ir = row.round() as usize;
                    if ic >= 1 && ic + 1 < cam.width && ir >= 1 && ir + 1 < cam.height {
                        let up = (ir - 1) * cam.width;
                        let mid = ir * cam.width;
                        let dn = (ir + 1) * cam.width;
                        let lap = luma[up + ic - 1] as i32
                            - 2 * luma[up + ic] as i32
                            + luma[up + ic + 1] as i32
                            - 2 * luma[mid + ic - 1] as i32
                            + 4 * luma[mid + ic] as i32
                            - 2 * luma[mid + ic + 1] as i32
                            + luma[dn + ic - 1] as i32
                            - 2 * luma[dn + ic] as i32
                            + luma[dn + ic + 1] as i32;
                        noise_samples.push(lap.abs() as f32 / 6.0);
                    }
                }
            }
        }

        let noise_luma = if noise_samples.is_empty() {
            0.0
        } else {
            noise_samples.sort_by(f32::total_cmp);
            MAD_TO_SIGMA * noise_samples[noise_samples.len() / 2]
        };

        let table = SumTable::build(&raw, &mask, w, h);
        let r = LOCAL_MEAN_RADIUS as i32;
        let mut hp = vec![0.0f32; total];
        let mut hp_mask = vec![0.0f32; total];
        let mut min_gx = w;
        let mut max_gx = 0usize;
        let mut min_gy = h;
        let mut max_gy = 0usize;
        let mut valid_cells = 0usize;

        for gy in 0..h {
            let y = gy as i32;
            let row_off = gy * w;
            for gx in 0..w {
                if mask[row_off + gx] <= 0.5 {
                    continue;
                }
                let x = gx as i32;
                let (s, c) = table.query(x - r, y - r, x + r + 1, y + r + 1);
                if c < MIN_MEAN_CELLS {
                    continue;
                }
                let mean = (s / c as f64) as f32;
                hp[row_off + gx] = raw[row_off + gx] - mean;
                hp_mask[row_off + gx] = 1.0;
                valid_cells += 1;
                if gx < min_gx {
                    min_gx = gx;
                }
                if gx > max_gx {
                    max_gx = gx;
                }
                if gy < min_gy {
                    min_gy = gy;
                }
                if gy > max_gy {
                    max_gy = gy;
                }
            }
        }

        if valid_cells == 0 {
            return Some(View::empty(pose, noise_luma));
        }

        let tw = max_gx - min_gx + 1;
        let th = max_gy - min_gy + 1;
        let trimmed_ox = origin_ix + min_gx as i32;
        let trimmed_oy = origin_iy + min_gy as i32;
        let mut t_data = vec![0.0f32; tw * th];
        let mut t_mask = vec![0.0f32; tw * th];
        let mut spans = vec![(0usize, 0usize); th];
        for ty in 0..th {
            let src = (min_gy + ty) * w + min_gx;
            let dst = ty * tw;
            t_data[dst..dst + tw].copy_from_slice(&hp[src..src + tw]);
            t_mask[dst..dst + tw].copy_from_slice(&hp_mask[src..src + tw]);
            let mut first = 0usize;
            let mut last = 0usize;
            let mut has_any = false;
            for tx in 0..tw {
                if t_mask[dst + tx] > 0.5 {
                    if !has_any {
                        first = tx;
                        has_any = true;
                    }
                    last = tx + 1;
                }
            }
            if has_any {
                spans[ty] = (first, last);
            }
        }

        let fine = Grid {
            origin_ix: trimmed_ox,
            origin_iy: trimmed_oy,
            w: tw,
            h: th,
            data: t_data,
            mask: t_mask,
            spans,
        };
        let (centroid_x, centroid_y, counted) = compute_centroid(&fine, pose.x, pose.y);
        let coarse = build_coarse(&fine);
        Some(View {
            fine,
            coarse,
            pose_x: pose.x,
            pose_y: pose.y,
            yaw_deg: pose.yaw_deg,
            noise_luma,
            valid_cells: counted,
            centroid_x,
            centroid_y,
        })
    }

    fn empty(pose: Pose, noise_luma: f32) -> Self {
        View {
            fine: Grid::empty(),
            coarse: Grid::empty(),
            pose_x: pose.x,
            pose_y: pose.y,
            yaw_deg: pose.yaw_deg,
            noise_luma,
            valid_cells: 0,
            centroid_x: 0.0,
            centroid_y: 0.0,
        }
    }

    /// Serialises this view into a compact, versioned byte buffer with a packed mask and 8-bit values.
    pub fn to_bytes(&self) -> Vec<u8> {
        let cells = self.fine.w * self.fine.h;
        let mask_bytes = (cells + 7) / 8;
        let mut max_abs = 0.0f32;
        for i in 0..cells {
            if self.fine.mask[i] > 0.5 {
                let a = self.fine.data[i].abs();
                if a > max_abs {
                    max_abs = a;
                }
            }
        }
        let scale = if max_abs > 1e-6 {
            max_abs / QUANT_MAX
        } else {
            0.0
        };

        let mut out = Vec::with_capacity(HEADER_LEN + mask_bytes + self.valid_cells + CHECKSUM_LEN);
        out.extend_from_slice(&MAGIC);
        out.push(FORMAT_VERSION);
        out.push(FORMAT_FLAGS);
        out.extend_from_slice(&self.fine.origin_ix.to_le_bytes());
        out.extend_from_slice(&self.fine.origin_iy.to_le_bytes());
        out.extend_from_slice(&(self.fine.w as u16).to_le_bytes());
        out.extend_from_slice(&(self.fine.h as u16).to_le_bytes());
        out.extend_from_slice(&self.pose_x.to_le_bytes());
        out.extend_from_slice(&self.pose_y.to_le_bytes());
        out.extend_from_slice(&self.yaw_deg.to_le_bytes());
        out.extend_from_slice(&self.noise_luma.to_le_bytes());
        out.extend_from_slice(&scale.to_le_bytes());
        out.extend_from_slice(&(self.valid_cells as u32).to_le_bytes());

        let mask_start = out.len();
        out.resize(mask_start + mask_bytes, 0u8);
        for i in 0..cells {
            if self.fine.mask[i] > 0.5 {
                out[mask_start + (i >> 3)] |= 1u8 << (i & 7);
                let q = if scale > 0.0 {
                    (self.fine.data[i] / scale)
                        .round()
                        .clamp(-QUANT_MAX, QUANT_MAX) as i8
                } else {
                    0i8
                };
                out.push(q as u8);
            }
        }

        let checksum = fnv1a32(&out);
        out.extend_from_slice(&checksum.to_le_bytes());
        out
    }

    /// Reconstructs a view from bytes produced by `to_bytes`, returning `None` on any corruption or mismatch.
    pub fn from_bytes(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < HEADER_LEN + CHECKSUM_LEN {
            return None;
        }
        let body_len = bytes.len() - CHECKSUM_LEN;
        let expected_sum = u32::from_le_bytes(bytes[body_len..].try_into().ok()?);
        if fnv1a32(&bytes[..body_len]) != expected_sum {
            return None;
        }

        let payload = &bytes[..body_len];
        if payload[..4] != MAGIC || payload[4] != FORMAT_VERSION || payload[5] != FORMAT_FLAGS {
            return None;
        }
        let mut pos = 6usize;
        let origin_ix = read_i32(payload, &mut pos)?;
        let origin_iy = read_i32(payload, &mut pos)?;
        let w = read_u16(payload, &mut pos)? as usize;
        let h = read_u16(payload, &mut pos)? as usize;
        let pose_x = read_f32(payload, &mut pos)?;
        let pose_y = read_f32(payload, &mut pos)?;
        let yaw_deg = read_f32(payload, &mut pos)?;
        let noise_luma = read_f32(payload, &mut pos)?;
        let scale = read_f32(payload, &mut pos)?;
        let valid_cells = read_u32(payload, &mut pos)? as usize;

        if w > MAX_GRID_SIDE || h > MAX_GRID_SIDE {
            return None;
        }
        if !pose_x.is_finite()
            || !pose_y.is_finite()
            || !yaw_deg.is_finite()
            || !noise_luma.is_finite()
            || noise_luma < 0.0
            || !scale.is_finite()
            || scale < 0.0
        {
            return None;
        }
        if (w == 0 || h == 0) && (w != 0 || h != 0 || valid_cells != 0) {
            return None;
        }

        let cells = w * h;
        let mask_bytes = (cells + 7) / 8;
        if payload.len() != HEADER_LEN + mask_bytes + valid_cells {
            return None;
        }
        let mask_slice = &payload[HEADER_LEN..HEADER_LEN + mask_bytes];
        let val_slice = &payload[HEADER_LEN + mask_bytes..];

        // Unused padding bits in the final mask byte must be zero so encodings stay canonical.
        let rem = cells & 7;
        if rem != 0 && (mask_slice[mask_bytes - 1] >> rem) != 0 {
            return None;
        }

        let pose = Pose {
            x: pose_x,
            y: pose_y,
            yaw_deg,
        };
        if cells == 0 {
            return Some(View::empty(pose, noise_luma));
        }

        let mut data = vec![0.0f32; cells];
        let mut mask = vec![0.0f32; cells];
        let mut spans = vec![(0usize, 0usize); h];
        let mut vi = 0usize;

        for y in 0..h {
            let mut first = 0usize;
            let mut last = 0usize;
            let mut has_any = false;
            let row_off = y * w;
            for x in 0..w {
                let i = row_off + x;
                if (mask_slice[i >> 3] & (1u8 << (i & 7))) != 0 {
                    if vi >= val_slice.len() {
                        return None;
                    }
                    let q = val_slice[vi] as i8;
                    if q == QUANT_RESERVED_INVALID {
                        return None;
                    }
                    vi += 1;
                    data[i] = q as f32 * scale;
                    mask[i] = 1.0;
                    if !has_any {
                        first = x;
                        has_any = true;
                    }
                    last = x + 1;
                }
            }
            if has_any {
                spans[y] = (first, last);
            }
        }
        if vi != valid_cells {
            return None;
        }

        let fine = Grid {
            origin_ix,
            origin_iy,
            w,
            h,
            data,
            mask,
            spans,
        };
        let (centroid_x, centroid_y, counted) = compute_centroid(&fine, pose_x, pose_y);
        let coarse = build_coarse(&fine);
        Some(View {
            fine,
            coarse,
            pose_x,
            pose_y,
            yaw_deg,
            noise_luma,
            valid_cells: counted,
            centroid_x,
            centroid_y,
        })
    }

    pub fn width(&self) -> usize {
        self.fine.w
    }

    pub fn height(&self) -> usize {
        self.fine.h
    }

    pub fn valid_cells(&self) -> usize {
        self.valid_cells
    }

    pub fn pose(&self) -> Pose {
        Pose {
            x: self.pose_x,
            y: self.pose_y,
            yaw_deg: self.yaw_deg,
        }
    }

    pub fn noise_luma(&self) -> f32 {
        self.noise_luma
    }

    pub fn origin_m(&self) -> (f32, f32) {
        (
            self.fine.origin_ix as f32 * CELL_M,
            self.fine.origin_iy as f32 * CELL_M,
        )
    }
}

/// Estimates the pose correction `(dx, dy, dyaw)` that aligns `now` onto `known`.
/// Searches `[-search_m, +search_m]` in east/north and `[-search_deg, +search_deg]` in heading,
/// while scanning `second` over the search box extended by 15 cm on every side to catch repeating floors.
pub fn compare(known: &View, now: &View, search_m: f32, search_deg: f32) -> Match {
    if !search_m.is_finite() || search_m < 0.0 || !search_deg.is_finite() || search_deg < 0.0 {
        return Match::none();
    }
    if known.valid_cells < MIN_OVERLAP_CELLS || now.valid_cells < MIN_OVERLAP_CELLS {
        return Match::none();
    }

    let max_search_cells = (search_m / CELL_M).round() as i32;
    let ext_search_cells = ((search_m + SECOND_MARGIN_M) / CELL_M).round() as i32;
    let cf = COARSE_FACTOR as i32;
    let c_inner = (max_search_cells + cf - 1) / cf;
    let c_ext = (ext_search_cells + cf - 1) / cf;
    let c_side = (2 * c_ext + 1) as usize;
    let c_total = c_side * c_side;

    let mut coarse_score = vec![f32::NEG_INFINITY; c_total];
    let mut coarse_angle = vec![0.0f32; c_total];
    let mut coarse_overlap = vec![0usize; c_total];

    let angles = coarse_angles(search_deg);
    let coarse_step = if angles.len() > 1 {
        angles[1] - angles[0]
    } else {
        0.0
    };

    let mut rot_coarse = Grid::empty();
    let mut rot_fine = Grid::empty();
    let mut cached_fine_yaw: Option<f32> = None;

    for &dyaw in &angles {
        let moving = if dyaw == 0.0 {
            &now.coarse
        } else {
            if !rotate_grid(
                &now.coarse,
                COARSE_CELL_M,
                COARSE_CENTER_SHIFT_M,
                now.pose_x,
                now.pose_y,
                dyaw,
                &mut rot_coarse,
            ) {
                continue;
            }
            &rot_coarse
        };
        let base_dx = moving.origin_ix - known.coarse.origin_ix;
        let base_dy = moving.origin_iy - known.coarse.origin_iy;
        for csy in -c_ext..=c_ext {
            let row = (csy + c_ext) as usize * c_side;
            let dy_cells = base_dy + csy;
            for csx in -c_ext..=c_ext {
                let dx_cells = base_dx + csx;
                if let Some((score, overlap)) =
                    ncc_coarse(&known.coarse, moving, dx_cells, dy_cells, MIN_COARSE_SECOND_CELLS)
                {
                    let idx = row + (csx + c_ext) as usize;
                    if score > coarse_score[idx] {
                        coarse_score[idx] = score;
                        coarse_angle[idx] = dyaw;
                        coarse_overlap[idx] = overlap;
                    }
                }
            }
        }
    }

    let inner_cands = pick_inner_candidates(&coarse_score, &coarse_angle, &coarse_overlap, c_ext, c_inner, c_side);
    if inner_cands.is_empty() {
        return Match::none();
    }

    let mut best_opt: Option<(f32, i32, i32, Ncc)> = None;
    for cand in &inner_cands {
        prepare_fine(now, &mut rot_fine, &mut cached_fine_yaw, cand.angle);
        let moving = if cand.angle == 0.0 {
            &now.fine
        } else {
            &rot_fine
        };
        if let Some((bx, by, ncc)) = refine_xy(
            &known.fine,
            moving,
            cand.csx * cf,
            cand.csy * cf,
            max_search_cells,
            MIN_OVERLAP_CELLS,
            None,
        ) {
            let better = match best_opt {
                None => true,
                Some((_, _, _, prev)) => ncc.score > prev.score,
            };
            if better {
                best_opt = Some((cand.angle, bx, by, ncc));
            }
        }
    }

    let (init_yaw, init_bx, init_by, init_ncc) = match best_opt {
        Some(b) => b,
        None => return Match::none(),
    };
    let best_coarse_score = inner_cands[0].score;

    let mut yaw_cache: Vec<YawEval> = Vec::with_capacity(12);
    let mut cur = match eval_yaw(
        &known.fine,
        now,
        &mut rot_fine,
        &mut cached_fine_yaw,
        init_yaw,
        (init_bx, init_by),
        init_yaw,
        max_search_cells,
        0,
        &mut yaw_cache,
    ) {
        Some(e) => e,
        None => YawEval {
            dyaw: init_yaw,
            bx: init_bx,
            by: init_by,
            ncc: init_ncc,
            peak_score: init_ncc.score,
        },
    };

    // Refine yaw in two stages: half the coarse step first, then 0.5 deg plus a parabola fit.
    if search_deg > 1e-4 && coarse_step > 0.0 {
        let half = coarse_step * 0.5;
        let ym = (cur.dyaw - half).max(-search_deg);
        let yp = (cur.dyaw + half).min(search_deg);
        let mut next = cur;
        if cur.dyaw - ym > 1e-4 {
            if let Some(e) = eval_yaw(
                &known.fine,
                now,
                &mut rot_fine,
                &mut cached_fine_yaw,
                ym,
                (cur.bx, cur.by),
                cur.dyaw,
                max_search_cells,
                1,
                &mut yaw_cache,
            ) {
                if e.peak_score > next.peak_score {
                    next = e;
                }
            }
        }
        if yp - cur.dyaw > 1e-4 {
            if let Some(e) = eval_yaw(
                &known.fine,
                now,
                &mut rot_fine,
                &mut cached_fine_yaw,
                yp,
                (cur.bx, cur.by),
                cur.dyaw,
                max_search_cells,
                1,
                &mut yaw_cache,
            ) {
                if e.peak_score > next.peak_score {
                    next = e;
                }
            }
        }
        cur = next;

        if search_deg >= FINE_YAW_STEP_DEG * 0.5 {
            let h = FINE_YAW_STEP_DEG;
            for _ in 0..2 {
                let ym = (cur.dyaw - h).max(-search_deg);
                let yp = (cur.dyaw + h).min(search_deg);
                let em = if cur.dyaw - ym > 1e-4 {
                    eval_yaw(
                        &known.fine,
                        now,
                        &mut rot_fine,
                        &mut cached_fine_yaw,
                        ym,
                        (cur.bx, cur.by),
                        cur.dyaw,
                        max_search_cells,
                        1,
                        &mut yaw_cache,
                    )
                } else {
                    None
                };
                let ep = if yp - cur.dyaw > 1e-4 {
                    eval_yaw(
                        &known.fine,
                        now,
                        &mut rot_fine,
                        &mut cached_fine_yaw,
                        yp,
                        (cur.bx, cur.by),
                        cur.dyaw,
                        max_search_cells,
                        1,
                        &mut yaw_cache,
                    )
                } else {
                    None
                };
                let mut stepped = cur;
                if let Some(e) = em {
                    if e.peak_score > stepped.peak_score {
                        stepped = e;
                    }
                }
                if let Some(e) = ep {
                    if e.peak_score > stepped.peak_score {
                        stepped = e;
                    }
                }
                if (stepped.dyaw - cur.dyaw).abs() <= 1e-4 {
                    if let (Some(left), Some(right)) = (em, ep) {
                        if ((cur.dyaw - left.dyaw) - h).abs() <= 1e-3
                            && ((right.dyaw - cur.dyaw) - h).abs() <= 1e-3
                        {
                            let off = parabola_offset(
                                left.peak_score,
                                cur.peak_score,
                                right.peak_score,
                            );
                            let fitted = (cur.dyaw + off * h).clamp(-search_deg, search_deg);
                            if (fitted - cur.dyaw).abs() > 0.02 {
                                if let Some(ef) = eval_yaw(
                                    &known.fine,
                                    now,
                                    &mut rot_fine,
                                    &mut cached_fine_yaw,
                                    fitted,
                                    (cur.bx, cur.by),
                                    cur.dyaw,
                                    max_search_cells,
                                    1,
                                    &mut yaw_cache,
                                ) {
                                    if ef.peak_score >= cur.peak_score
                                        || ef.ncc.score >= cur.ncc.score
                                    {
                                        cur = ef;
                                    }
                                }
                            }
                        }
                    }
                    break;
                }
                cur = stepped;
            }
        }
    }

    // Check if the heading score keeps climbing past the search limit.
    let mut yaw_edge_rising = false;
    if search_deg > 1e-4 {
        let probe = if cur.dyaw >= search_deg - 0.01 {
            Some(search_deg + FINE_YAW_STEP_DEG)
        } else if cur.dyaw <= -search_deg + 0.01 {
            Some(-search_deg - FINE_YAW_STEP_DEG)
        } else {
            None
        };
        if let Some(p_yaw) = probe {
            if let Some(ep) = eval_yaw(
                &known.fine,
                now,
                &mut rot_fine,
                &mut cached_fine_yaw,
                p_yaw,
                (cur.bx, cur.by),
                cur.dyaw,
                max_search_cells,
                1,
                &mut yaw_cache,
            ) {
                if ep.peak_score > cur.peak_score + FINE_YAW_EDGE_RISE_EPS {
                    yaw_edge_rising = true;
                }
            }
        }
    }

    prepare_fine(now, &mut rot_fine, &mut cached_fine_yaw, cur.dyaw);
    let best_moving = if cur.dyaw == 0.0 {
        &now.fine
    } else {
        &rot_fine
    };
    let mut bx = cur.bx;
    let mut by = cur.by;
    let mut best_ncc = cur.ncc;
    let base_dx = best_moving.origin_ix - known.fine.origin_ix;
    let base_dy = best_moving.origin_iy - known.fine.origin_iy;

    // Confirm `(bx, by)` is an integer local maximum before fitting sub-cell parabolas.
    for _ in 0..2 {
        let mut improved = false;
        let (cx, cy) = (bx, by);
        for sy in (cy - 1).max(-max_search_cells)..=(cy + 1).min(max_search_cells) {
            for sx in (cx - 1).max(-max_search_cells)..=(cx + 1).min(max_search_cells) {
                if sx == cx && sy == cy {
                    continue;
                }
                if let Some(ncc) = ncc_fine(
                    &known.fine,
                    best_moving,
                    base_dx + sx,
                    base_dy + sy,
                    MIN_OVERLAP_CELLS,
                ) {
                    if ncc.score > best_ncc.score {
                        bx = sx;
                        by = sy;
                        best_ncc = ncc;
                        improved = true;
                    }
                }
            }
        }
        if !improved {
            break;
        }
    }

    let off_x = if bx > -max_search_cells && bx < max_search_cells {
        match (
            ncc_fine(&known.fine, best_moving, base_dx + bx - 1, base_dy + by, MIN_OVERLAP_CELLS),
            ncc_fine(&known.fine, best_moving, base_dx + bx + 1, base_dy + by, MIN_OVERLAP_CELLS),
        ) {
            (Some(sm), Some(sp)) => parabola_offset(sm.score, best_ncc.score, sp.score),
            _ => 0.0,
        }
    } else {
        0.0
    };
    let off_y = if by > -max_search_cells && by < max_search_cells {
        match (
            ncc_fine(&known.fine, best_moving, base_dx + bx, base_dy + by - 1, MIN_OVERLAP_CELLS),
            ncc_fine(&known.fine, best_moving, base_dx + bx, base_dy + by + 1, MIN_OVERLAP_CELLS),
        ) {
            (Some(sm), Some(sp)) => parabola_offset(sm.score, best_ncc.score, sp.score),
            _ => 0.0,
        }
    } else {
        0.0
    };

    let exclusion_r_m = measure_peak_radius(
        &known.fine,
        best_moving,
        bx,
        by,
        best_ncc.score,
        ext_search_cells,
    );
    let excl_cells = exclusion_r_m / CELL_M;
    let excl_sq = excl_cells * excl_cells;
    let second_cands = pick_second_candidates(
        &coarse_score,
        &coarse_angle,
        c_ext,
        c_side,
        bx,
        by,
        exclusion_r_m,
    );

    let mut second_best: Option<f32> = None;
    for cand in &second_cands {
        // Always evaluate candidates until at least one valid runner-up lands outside the exclusion circle.
        if second_best.is_some()
            && best_coarse_score > 0.0
            && cand.score < best_coarse_score * SECOND_CANDIDATE_RATIO
        {
            continue;
        }
        if let Some((_, _, ncc)) = refine_xy(
            &known.fine,
            best_moving,
            cand.csx * cf,
            cand.csy * cf,
            ext_search_cells,
            MIN_SECOND_OVERLAP_CELLS,
            Some((bx, by, excl_sq)),
        ) {
            second_best = Some(match second_best {
                None => ncc.score,
                Some(prev) => prev.max(ncc.score),
            });
        }
    }

    // Also test a runner-up's own coarse angle when it differs significantly from `cur.dyaw`.
    let mut alt_checked = 0usize;
    for cand in &second_cands {
        if alt_checked >= MAX_SECOND_ALT_ANGLES {
            break;
        }
        if (cand.angle - cur.dyaw).abs() <= ALT_ANGLE_DIFF_DEG {
            continue;
        }
        if best_coarse_score > 0.0 && cand.score < best_coarse_score * SECOND_ALT_ANGLE_RATIO {
            continue;
        }
        alt_checked += 1;
        prepare_fine(now, &mut rot_fine, &mut cached_fine_yaw, cand.angle);
        let moving = if cand.angle == 0.0 {
            &now.fine
        } else {
            &rot_fine
        };
        if let Some((_, _, ncc)) = refine_xy(
            &known.fine,
            moving,
            cand.csx * cf,
            cand.csy * cf,
            ext_search_cells,
            MIN_SECOND_OVERLAP_CELLS,
            Some((bx, by, excl_sq)),
        ) {
            second_best = Some(match second_best {
                None => ncc.score,
                Some(prev) => prev.max(ncc.score),
            });
        }
    }

    let (second, second_found) = match second_best {
        Some(s) => (s, true),
        None => (0.0, false),
    };
    let contrast = best_ncc.std_a.min(best_ncc.std_b);
    let known_ok = best_ncc.std_a >= MIN_CONTRAST_LUMA
        && best_ncc.std_a >= MIN_CONTRAST_NOISE_RATIO * known.noise_luma;
    let now_ok = best_ncc.std_b >= MIN_CONTRAST_LUMA
        && best_ncc.std_b >= MIN_CONTRAST_NOISE_RATIO * now.noise_luma;
    let xy_on_edge =
        max_search_cells > 0 && (bx.abs() >= max_search_cells || by.abs() >= max_search_cells);

    let sure = best_ncc.overlap_cells >= MIN_OVERLAP_CELLS
        && known_ok
        && now_ok
        && best_ncc.score >= MIN_SCORE
        && second_found
        && (best_ncc.score - second) >= MIN_MARGIN
        && !xy_on_edge
        && !yaw_edge_rising;

    Match {
        dx: (bx as f32 + off_x) * CELL_M,
        dy: (by as f32 + off_y) * CELL_M,
        dyaw: cur.dyaw,
        score: best_ncc.score,
        second,
        overlap_cells: best_ncc.overlap_cells,
        contrast,
        sure,
    }
}

/// Bounds of the floor cells visible inside both the image and the projection/footprint limits.
fn visible_map_bounds(
    cam: &Camera,
    pose: Pose,
    sin_p: f32,
    cos_p: f32,
    sin_y: f32,
    cos_y: f32,
) -> Option<(f64, f64, f64, f64)> {
    let v_top = -(cam.height as f32 * 0.5) / cam.fy;
    let v_bot = (cam.height as f32 * 0.5 - 1.0) / cam.fy;
    let u_max = (cam.width as f32 * 0.5) / cam.fx;
    let h_fy = cam.height_m * cam.fy;

    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut found = false;

    for i in 0..=BBOX_SAMPLES {
        let t = i as f32 / BBOX_SAMPLES as f32;
        let ahead = MIN_AHEAD_M + (MAX_AHEAD_M - MIN_AHEAD_M) * t;
        let da = ahead - cam.ahead_m;
        let depth = da * cos_p + cam.height_m * sin_p;
        if depth <= 1e-4 {
            continue;
        }
        let v = (cam.height_m * cos_p - da * sin_p) / depth;
        if v < v_top || v > v_bot {
            continue;
        }
        // Centre ray has the smallest footprint, so this is a safe outer bound for the bbox.
        if depth * depth > MAX_FOOTPRINT_M * h_fy {
            continue;
        }
        let half_left = u_max * depth;
        for &left in &[-half_left, half_left] {
            let mx = pose.x as f64 + ahead as f64 * cos_y as f64 - left as f64 * sin_y as f64;
            let my = pose.y as f64 + ahead as f64 * sin_y as f64 + left as f64 * cos_y as f64;
            if mx < min_x {
                min_x = mx;
            }
            if mx > max_x {
                max_x = mx;
            }
            if my < min_y {
                min_y = my;
            }
            if my > max_y {
                max_y = my;
            }
            found = true;
        }
    }
    if found {
        Some((min_x, max_x, min_y, max_y))
    } else {
        None
    }
}

fn compute_centroid(fine: &Grid, pose_x: f32, pose_y: f32) -> (f32, f32, usize) {
    let off_x = fine.origin_ix as f64 * CELL_M as f64 - pose_x as f64;
    let off_y = fine.origin_iy as f64 * CELL_M as f64 - pose_y as f64;
    let mut sx = 0.0f64;
    let mut sy = 0.0f64;
    let mut count = 0usize;
    for y in 0..fine.h {
        let (start, end) = fine.spans[y];
        let row = y * fine.w;
        for x in start..end {
            if fine.mask[row + x] > 0.5 {
                sx += off_x + x as f64 * CELL_M as f64;
                sy += off_y + y as f64 * CELL_M as f64;
                count += 1;
            }
        }
    }
    if count == 0 {
        (0.0, 0.0, 0)
    } else {
        ((sx / count as f64) as f32, (sy / count as f64) as f32, count)
    }
}

/// Builds the 4 cm coarse pyramid anchored to `4 * cx + 1.5` in global fine-cell coordinates
/// so views with different bounding boxes (including negative coordinates) share one lattice.
fn build_coarse(fine: &Grid) -> Grid {
    if fine.w == 0 || fine.h == 0 {
        return Grid::empty();
    }
    let cf = COARSE_FACTOR as i32;
    let c_min_x = fine.origin_ix.div_euclid(cf);
    let c_max_x = (fine.origin_ix + fine.w as i32 - 1).div_euclid(cf);
    let c_min_y = fine.origin_iy.div_euclid(cf);
    let c_max_y = (fine.origin_iy + fine.h as i32 - 1).div_euclid(cf);
    let cw = (c_max_x - c_min_x + 1) as usize;
    let ch = (c_max_y - c_min_y + 1) as usize;

    let table = SumTable::build(&fine.data, &fine.mask, fine.w, fine.h);
    let mut data = vec![0.0f32; cw * ch];
    let mut mask = vec![0.0f32; cw * ch];
    let mut spans = vec![(0usize, 0usize); ch];

    for cy in 0..ch {
        let gy0 = (c_min_y + cy as i32) * cf - 1 - fine.origin_iy;
        let row = cy * cw;
        let mut first = 0usize;
        let mut last = 0usize;
        let mut has_any = false;
        for cx in 0..cw {
            let gx0 = (c_min_x + cx as i32) * cf - 1 - fine.origin_ix;
            let (s, c) = table.query(gx0, gy0, gx0 + COARSE_BOX, gy0 + COARSE_BOX);
            if c >= MIN_COARSE_FILL {
                data[row + cx] = (s / c as f64) as f32;
                mask[row + cx] = 1.0;
                if !has_any {
                    first = cx;
                    has_any = true;
                }
                last = cx + 1;
            }
        }
        if has_any {
            spans[cy] = (first, last);
        }
    }

    Grid {
        origin_ix: c_min_x,
        origin_iy: c_min_y,
        w: cw,
        h: ch,
        data,
        mask,
        spans,
    }
}

fn coarse_angles(search_deg: f32) -> Vec<f32> {
    if search_deg <= 1e-4 {
        return vec![0.0];
    }
    let half_steps = (search_deg / COARSE_YAW_STEP_DEG).ceil() as i32;
    let step = search_deg / half_steps as f32;
    let mut out = Vec::with_capacity((2 * half_steps + 1) as usize);
    for i in -half_steps..=half_steps {
        out.push(i as f32 * step);
    }
    out
}

fn prepare_fine(now: &View, rot_fine: &mut Grid, cached_yaw: &mut Option<f32>, dyaw: f32) {
    if dyaw == 0.0 {
        return;
    }
    if let Some(prev) = *cached_yaw {
        if (prev - dyaw).abs() <= 1e-4 {
            return;
        }
    }
    rotate_grid(&now.fine, CELL_M, 0.0, now.pose_x, now.pose_y, dyaw, rot_fine);
    *cached_yaw = Some(dyaw);
}

/// Rotates `src` by `dyaw_deg` about `(pivot_x, pivot_y)` into `dst`, reusing `dst`'s buffers.
fn rotate_grid(
    src: &Grid,
    cell_m: f32,
    center_shift_m: f32,
    pivot_x: f32,
    pivot_y: f32,
    dyaw_deg: f32,
    dst: &mut Grid,
) -> bool {
    if src.w == 0 || src.h == 0 {
        dst.w = 0;
        dst.h = 0;
        dst.spans.clear();
        return false;
    }
    let (sin64, cos64) = (dyaw_deg as f64).to_radians().sin_cos();
    let cm = cell_m as f64;
    let shift = center_shift_m as f64;
    let ox = src.origin_ix as f64 * cm + shift - pivot_x as f64;
    let oy = src.origin_iy as f64 * cm + shift - pivot_y as f64;
    let x1 = ox + (src.w - 1) as f64 * cm;
    let y1 = oy + (src.h - 1) as f64 * cm;

    let mut min_tx = f64::INFINITY;
    let mut max_tx = f64::NEG_INFINITY;
    let mut min_ty = f64::INFINITY;
    let mut max_ty = f64::NEG_INFINITY;
    for &(cx, cy) in &[(ox, oy), (x1, oy), (ox, y1), (x1, y1)] {
        let tx = cx * cos64 - cy * sin64;
        let ty = cx * sin64 + cy * cos64;
        if tx < min_tx {
            min_tx = tx;
        }
        if tx > max_tx {
            max_tx = tx;
        }
        if ty < min_ty {
            min_ty = ty;
        }
        if ty > max_ty {
            max_ty = ty;
        }
    }

    let dst_min_ix = ((min_tx + pivot_x as f64 - shift) / cm).floor() as i32 - 1;
    let dst_max_ix = ((max_tx + pivot_x as f64 - shift) / cm).ceil() as i32 + 1;
    let dst_min_iy = ((min_ty + pivot_y as f64 - shift) / cm).floor() as i32 - 1;
    let dst_max_iy = ((max_ty + pivot_y as f64 - shift) / cm).ceil() as i32 + 1;
    if dst_max_ix < dst_min_ix || dst_max_iy < dst_min_iy {
        dst.w = 0;
        dst.h = 0;
        dst.spans.clear();
        return false;
    }
    let dst_w = (dst_max_ix - dst_min_ix + 1) as usize;
    let dst_h = (dst_max_iy - dst_min_iy + 1) as usize;
    if dst_w > MAX_ROTATED_SIDE || dst_h > MAX_ROTATED_SIDE {
        dst.w = 0;
        dst.h = 0;
        dst.spans.clear();
        return false;
    }

    let total = dst_w * dst_h;
    dst.origin_ix = dst_min_ix;
    dst.origin_iy = dst_min_iy;
    dst.w = dst_w;
    dst.h = dst_h;
    dst.data.clear();
    dst.data.resize(total, 0.0);
    dst.mask.clear();
    dst.mask.resize(total, 0.0);
    dst.spans.clear();
    dst.spans.resize(dst_h, (0, 0));

    let d_ox = (dst_min_ix as f64 * cm + shift - pivot_x as f64) as f32;
    let d_oy = (dst_min_iy as f64 * cm + shift - pivot_y as f64) as f32;
    let ox_f = ox as f32;
    let oy_f = oy as f32;
    let inv_cell = 1.0 / cell_m;
    let (sin_f, cos_f) = (sin64 as f32, cos64 as f32);
    let sw = src.w as i32;
    let sh = src.h as i32;
    let max_fx = (src.w - 1) as f32;
    let max_fy = (src.h - 1) as f32;

    for dy in 0..dst_h {
        let uy = d_oy + dy as f32 * cell_m;
        let rx0 = d_ox * cos_f + uy * sin_f;
        let ry0 = -d_ox * sin_f + uy * cos_f;
        let mut fx = (rx0 - ox_f) * inv_cell;
        let mut fy = (ry0 - oy_f) * inv_cell;
        let row_off = dy * dst_w;
        let mut first = 0usize;
        let mut last = 0usize;
        let mut has_any = false;

        for dx in 0..dst_w {
            if fx >= 0.0 && fy >= 0.0 && fx <= max_fx && fy <= max_fy {
                let xf = fx.floor();
                let yf = fy.floor();
                let tx = fx - xf;
                let ty = fy - yf;
                let x0 = xf as i32;
                let y0 = yf as i32;
                let x1 = x0 + 1;
                let y1 = y0 + 1;
                let wx0 = 1.0 - tx;
                let wy0 = 1.0 - ty;
                let mut sum = 0.0f32;
                let mut wsum = 0.0f32;

                if x0 < sw && y0 < sh {
                    let i = y0 as usize * src.w + x0 as usize;
                    let w = wx0 * wy0 * src.mask[i];
                    sum += src.data[i] * w;
                    wsum += w;
                }
                if x1 < sw && y0 < sh {
                    let i = y0 as usize * src.w + x1 as usize;
                    let w = tx * wy0 * src.mask[i];
                    sum += src.data[i] * w;
                    wsum += w;
                }
                if x0 < sw && y1 < sh {
                    let i = y1 as usize * src.w + x0 as usize;
                    let w = wx0 * ty * src.mask[i];
                    sum += src.data[i] * w;
                    wsum += w;
                }
                if x1 < sw && y1 < sh {
                    let i = y1 as usize * src.w + x1 as usize;
                    let w = tx * ty * src.mask[i];
                    sum += src.data[i] * w;
                    wsum += w;
                }
                if wsum >= MIN_BILINEAR_WEIGHT {
                    let di = row_off + dx;
                    dst.data[di] = sum / wsum;
                    dst.mask[di] = 1.0;
                    if !has_any {
                        first = dx;
                        has_any = true;
                    }
                    last = dx + 1;
                }
            }
            fx += cos_f;
            fy -= sin_f;
        }
        if has_any {
            dst.spans[dy] = (first, last);
        }
    }
    true
}

/// Fast coarse masked cosine correlation (local means were already removed).
fn ncc_coarse(a: &Grid, b: &Grid, dx_cells: i32, dy_cells: i32, min_cells: usize) -> Option<(f32, usize)> {
    let by_start = 0i32.max(-dy_cells);
    let by_end = (b.h as i32).min(a.h as i32 - dy_cells);
    if by_start >= by_end {
        return None;
    }
    if (by_end - by_start) as usize * a.w.min(b.w) < min_cells {
        return None;
    }

    let mut total_sab = 0.0f64;
    let mut total_sa2 = 0.0f64;
    let mut total_sb2 = 0.0f64;
    let mut total_cnt = 0.0f64;

    for by in by_start..by_end {
        let by_u = by as usize;
        let (bs, be) = b.spans[by_u];
        if bs == be {
            continue;
        }
        let ay_u = (by + dy_cells) as usize;
        let (as_, ae) = a.spans[ay_u];
        if as_ == ae {
            continue;
        }
        let ax_start = (bs as i32 + dx_cells).max(as_ as i32);
        let ax_end = (be as i32 + dx_cells).min(ae as i32);
        if ax_start >= ax_end {
            continue;
        }
        let len = (ax_end - ax_start) as usize;
        let a_off = ay_u * a.w + ax_start as usize;
        let b_off = by_u * b.w + (ax_start - dx_cells) as usize;

        // Four independent lanes allow LLVM to auto-vectorise without fast-math.
        let mut sab = [0.0f32; 4];
        let mut sa2 = [0.0f32; 4];
        let mut sb2 = [0.0f32; 4];
        let mut cnt = [0.0f32; 4];

        let ad = &a.data[a_off..a_off + len];
        let am = &a.mask[a_off..a_off + len];
        let bd = &b.data[b_off..b_off + len];
        let bm = &b.mask[b_off..b_off + len];

        let ad_it = ad.chunks_exact(4);
        let am_it = am.chunks_exact(4);
        let bd_it = bd.chunks_exact(4);
        let bm_it = bm.chunks_exact(4);
        let ad_rem = ad_it.remainder();
        let am_rem = am_it.remainder();
        let bd_rem = bd_it.remainder();
        let bm_rem = bm_it.remainder();

        for (((ac, amc), bc), bmc) in ad_it.zip(am_it).zip(bd_it).zip(bm_it) {
            for k in 0..4 {
                let va = ac[k];
                let vb = bc[k];
                let ma = amc[k];
                let mb = bmc[k];
                sab[k] += va * vb;
                sa2[k] += va * va * mb;
                sb2[k] += vb * vb * ma;
                cnt[k] += ma * mb;
            }
        }
        for k in 0..ad_rem.len() {
            let va = ad_rem[k];
            let vb = bd_rem[k];
            let ma = am_rem[k];
            let mb = bm_rem[k];
            sab[k] += va * vb;
            sa2[k] += va * va * mb;
            sb2[k] += vb * vb * ma;
            cnt[k] += ma * mb;
        }

        total_sab += (sab[0] + sab[1] + sab[2] + sab[3]) as f64;
        total_sa2 += (sa2[0] + sa2[1] + sa2[2] + sa2[3]) as f64;
        total_sb2 += (sb2[0] + sb2[1] + sb2[2] + sb2[3]) as f64;
        total_cnt += (cnt[0] + cnt[1] + cnt[2] + cnt[3]) as f64;
    }

    if total_cnt < min_cells as f64 {
        return None;
    }
    let overlap = total_cnt.round() as usize;
    let denom = (total_sa2 * total_sb2).sqrt();
    if denom <= MIN_DENOM {
        return Some((0.0, overlap));
    }
    Some(((total_sab / denom).clamp(-1.0, 1.0) as f32, overlap))
}

/// Exact masked zero-mean normalised cross-correlation over mutually valid cells.
fn ncc_fine(a: &Grid, b: &Grid, dx_cells: i32, dy_cells: i32, min_cells: usize) -> Option<Ncc> {
    let by_start = 0i32.max(-dy_cells);
    let by_end = (b.h as i32).min(a.h as i32 - dy_cells);
    if by_start >= by_end {
        return None;
    }
    if (by_end - by_start) as usize * a.w.min(b.w) < min_cells {
        return None;
    }

    let mut total_sab = 0.0f64;
    let mut total_sa = 0.0f64;
    let mut total_sb = 0.0f64;
    let mut total_sa2 = 0.0f64;
    let mut total_sb2 = 0.0f64;
    let mut total_cnt = 0.0f64;

    for by in by_start..by_end {
        let by_u = by as usize;
        let (bs, be) = b.spans[by_u];
        if bs == be {
            continue;
        }
        let ay_u = (by + dy_cells) as usize;
        let (as_, ae) = a.spans[ay_u];
        if as_ == ae {
            continue;
        }
        let ax_start = (bs as i32 + dx_cells).max(as_ as i32);
        let ax_end = (be as i32 + dx_cells).min(ae as i32);
        if ax_start >= ax_end {
            continue;
        }
        let len = (ax_end - ax_start) as usize;
        let a_off = ay_u * a.w + ax_start as usize;
        let b_off = by_u * b.w + (ax_start - dx_cells) as usize;

        let mut sab = [0.0f32; 4];
        let mut sa = [0.0f32; 4];
        let mut sb = [0.0f32; 4];
        let mut sa2 = [0.0f32; 4];
        let mut sb2 = [0.0f32; 4];
        let mut cnt = [0.0f32; 4];

        let ad = &a.data[a_off..a_off + len];
        let am = &a.mask[a_off..a_off + len];
        let bd = &b.data[b_off..b_off + len];
        let bm = &b.mask[b_off..b_off + len];

        let ad_it = ad.chunks_exact(4);
        let am_it = am.chunks_exact(4);
        let bd_it = bd.chunks_exact(4);
        let bm_it = bm.chunks_exact(4);
        let ad_rem = ad_it.remainder();
        let am_rem = am_it.remainder();
        let bd_rem = bd_it.remainder();
        let bm_rem = bm_it.remainder();

        for (((ac, amc), bc), bmc) in ad_it.zip(am_it).zip(bd_it).zip(bm_it) {
            for k in 0..4 {
                let va = ac[k];
                let vb = bc[k];
                let ma = amc[k];
                let mb = bmc[k];
                sab[k] += va * vb;
                sa[k] += va * mb;
                sb[k] += vb * ma;
                sa2[k] += va * va * mb;
                sb2[k] += vb * vb * ma;
                cnt[k] += ma * mb;
            }
        }
        for k in 0..ad_rem.len() {
            let va = ad_rem[k];
            let vb = bd_rem[k];
            let ma = am_rem[k];
            let mb = bm_rem[k];
            sab[k] += va * vb;
            sa[k] += va * mb;
            sb[k] += vb * ma;
            sa2[k] += va * va * mb;
            sb2[k] += vb * vb * ma;
            cnt[k] += ma * mb;
        }

        total_sab += (sab[0] + sab[1] + sab[2] + sab[3]) as f64;
        total_sa += (sa[0] + sa[1] + sa[2] + sa[3]) as f64;
        total_sb += (sb[0] + sb[1] + sb[2] + sb[3]) as f64;
        total_sa2 += (sa2[0] + sa2[1] + sa2[2] + sa2[3]) as f64;
        total_sb2 += (sb2[0] + sb2[1] + sb2[2] + sb2[3]) as f64;
        total_cnt += (cnt[0] + cnt[1] + cnt[2] + cnt[3]) as f64;
    }

    if total_cnt < min_cells as f64 {
        return None;
    }
    let overlap_cells = total_cnt.round() as usize;
    let cov = total_sab - total_sa * total_sb / total_cnt;
    let var_a = (total_sa2 - total_sa * total_sa / total_cnt).max(0.0);
    let var_b = (total_sb2 - total_sb * total_sb / total_cnt).max(0.0);
    let std_a = (var_a / total_cnt).sqrt() as f32;
    let std_b = (var_b / total_cnt).sqrt() as f32;
    let denom = (var_a * var_b).sqrt();
    let score = if denom <= MIN_DENOM {
        0.0
    } else {
        (cov / denom).clamp(-1.0, 1.0) as f32
    };
    Some(Ncc {
        score,
        overlap_cells,
        std_a,
        std_b,
    })
}

fn pick_inner_candidates(
    scores: &[f32],
    angles: &[f32],
    overlaps: &[usize],
    c_ext: i32,
    c_inner: i32,
    c_side: usize,
) -> Vec<CoarsePeak> {
    let mut all = Vec::new();
    for csy in -c_inner..=c_inner {
        let row = (csy + c_ext) as usize * c_side;
        for csx in -c_inner..=c_inner {
            let idx = row + (csx + c_ext) as usize;
            let s = scores[idx];
            if s.is_finite() && overlaps[idx] >= MIN_COARSE_INNER_CELLS {
                all.push(CoarsePeak {
                    csx,
                    csy,
                    angle: angles[idx],
                    score: s,
                });
            }
        }
    }
    all.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut chosen: Vec<CoarsePeak> = Vec::with_capacity(MAX_INNER_CANDIDATES);
    if let Some(&first) = all.first() {
        chosen.push(first);
        let floor = first.score * INNER_CANDIDATE_RATIO;
        if first.score > 0.0 {
            for &cand in &all[1..] {
                if chosen.len() >= MAX_INNER_CANDIDATES || cand.score < floor {
                    break;
                }
                let far = chosen.iter().all(|c| {
                    let dx = cand.csx - c.csx;
                    let dy = cand.csy - c.csy;
                    dx * dx + dy * dy >= COARSE_MIN_SEPARATION_SQ
                });
                if far {
                    chosen.push(cand);
                }
            }
        }
    }
    chosen
}

fn pick_second_candidates(
    scores: &[f32],
    angles: &[f32],
    c_ext: i32,
    c_side: usize,
    bx: i32,
    by: i32,
    exclusion_r_m: f32,
) -> Vec<CoarsePeak> {
    // Allow one coarse cell of slack here; fine refinement enforces the exact exclusion radius.
    let coarse_min_m = (exclusion_r_m - COARSE_CELL_M).max(0.02);
    let coarse_min_sq = (coarse_min_m / CELL_M) * (coarse_min_m / CELL_M);
    let cf = COARSE_FACTOR as i32;

    let mut local_max = Vec::new();
    let mut highest: Option<CoarsePeak> = None;

    for csy in -c_ext..=c_ext {
        let row = (csy + c_ext) as usize * c_side;
        for csx in -c_ext..=c_ext {
            let idx = row + (csx + c_ext) as usize;
            let s = scores[idx];
            if !s.is_finite() {
                continue;
            }
            let ddx = (csx * cf - bx) as f32;
            let ddy = (csy * cf - by) as f32;
            if ddx * ddx + ddy * ddy < coarse_min_sq {
                continue;
            }
            let peak = CoarsePeak {
                csx,
                csy,
                angle: angles[idx],
                score: s,
            };
            if highest.map_or(true, |h| s > h.score) {
                highest = Some(peak);
            }

            let mut is_max = true;
            for ny in (csy - 1).max(-c_ext)..=(csy + 1).min(c_ext) {
                let nrow = (ny + c_ext) as usize * c_side;
                for nx in (csx - 1).max(-c_ext)..=(csx + 1).min(c_ext) {
                    if nx == csx && ny == csy {
                        continue;
                    }
                    if scores[nrow + (nx + c_ext) as usize] > s {
                        is_max = false;
                        break;
                    }
                }
                if !is_max {
                    break;
                }
            }
            if is_max {
                local_max.push(peak);
            }
        }
    }

    local_max.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut chosen: Vec<CoarsePeak> = Vec::with_capacity(MAX_SECOND_CANDIDATES + 1);
    for cand in local_max {
        if chosen.len() >= MAX_SECOND_CANDIDATES {
            break;
        }
        let far = chosen.iter().all(|c| {
            let dx = cand.csx - c.csx;
            let dy = cand.csy - c.csy;
            dx * dx + dy * dy >= COARSE_MIN_SEPARATION_SQ
        });
        if far {
            chosen.push(cand);
        }
    }

    // Keep the absolute highest excluded coarse cell so 1D ridges and tight repeats cannot slip past local-max.
    if let Some(h) = highest {
        let already = chosen.iter().any(|c| {
            let dx = h.csx - c.csx;
            let dy = h.csy - c.csy;
            dx * dx + dy * dy < COARSE_MIN_SEPARATION_SQ
        });
        if !already {
            chosen.insert(0, h);
        }
    }
    chosen
}

/// Scans a 5x5 fine window around `(sx0, sy0)` (covering the 4 cm coarse quantisation error)
/// and climbs outward up to `FINE_CLIMB_STEPS` times if the best score lies on the window border.
fn refine_xy(
    known: &Grid,
    rot_now: &Grid,
    sx0: i32,
    sy0: i32,
    limit_cells: i32,
    min_cells: usize,
    exclude: Option<(i32, i32, f32)>,
) -> Option<(i32, i32, Ncc)> {
    let base_dx = rot_now.origin_ix - known.origin_ix;
    let base_dy = rot_now.origin_iy - known.origin_iy;
    let allowed = |sx: i32, sy: i32| -> bool {
        if sx.abs() > limit_cells || sy.abs() > limit_cells {
            return false;
        }
        if let Some((bx, by, excl_sq)) = exclude {
            let ddx = (sx - bx) as f32;
            let ddy = (sy - by) as f32;
            if ddx * ddx + ddy * ddy < excl_sq {
                return false;
            }
        }
        true
    };

    let mut best: Option<(i32, i32, Ncc)> = None;
    for sy in (sy0 - 2).max(-limit_cells)..=(sy0 + 2).min(limit_cells) {
        for sx in (sx0 - 2).max(-limit_cells)..=(sx0 + 2).min(limit_cells) {
            if !allowed(sx, sy) {
                continue;
            }
            if let Some(ncc) = ncc_fine(known, rot_now, base_dx + sx, base_dy + sy, min_cells) {
                if best.map_or(true, |(_, _, prev)| ncc.score > prev.score) {
                    best = Some((sx, sy, ncc));
                }
            }
        }
    }

    let (mut cx, mut cy, mut cn) = match best {
        Some(b) => b,
        None => return None,
    };
    if (cx - sx0).abs() == 2 || (cy - sy0).abs() == 2 {
        for _ in 0..FINE_CLIMB_STEPS {
            let mut improved = false;
            let (ox, oy) = (cx, cy);
            for sy in (oy - 1).max(-limit_cells)..=(oy + 1).min(limit_cells) {
                for sx in (ox - 1).max(-limit_cells)..=(ox + 1).min(limit_cells) {
                    if (sx == ox && sy == oy) || !allowed(sx, sy) {
                        continue;
                    }
                    if let Some(ncc) =
                        ncc_fine(known, rot_now, base_dx + sx, base_dy + sy, min_cells)
                    {
                        if ncc.score > cn.score {
                            cx = sx;
                            cy = sy;
                            cn = ncc;
                            improved = true;
                        }
                    }
                }
            }
            if !improved {
                break;
            }
        }
    }
    Some((cx, cy, cn))
}

fn eval_yaw(
    known: &Grid,
    now: &View,
    rot_fine: &mut Grid,
    cached_yaw: &mut Option<f32>,
    dyaw: f32,
    anchor: (i32, i32),
    anchor_yaw: f32,
    max_search_cells: i32,
    radius: i32,
    cache: &mut Vec<YawEval>,
) -> Option<YawEval> {
    if let Some(&hit) = cache.iter().find(|e| (e.dyaw - dyaw).abs() <= 0.01) {
        return Some(hit);
    }
    prepare_fine(now, rot_fine, cached_yaw, dyaw);
    let moving = if dyaw == 0.0 { &now.fine } else { rot_fine };
    let (ax, ay) = centroid_compensated(
        anchor.0,
        anchor.1,
        anchor_yaw,
        dyaw,
        now.centroid_x,
        now.centroid_y,
    );
    let base_dx = moving.origin_ix - known.origin_ix;
    let base_dy = moving.origin_iy - known.origin_iy;

    let mut best: Option<(i32, i32, Ncc)> = None;
    for sy in (ay - radius).max(-max_search_cells)..=(ay + radius).min(max_search_cells) {
        for sx in (ax - radius).max(-max_search_cells)..=(ax + radius).min(max_search_cells) {
            if let Some(ncc) = ncc_fine(
                known,
                moving,
                base_dx + sx,
                base_dy + sy,
                MIN_OVERLAP_CELLS,
            ) {
                if best.map_or(true, |(_, _, prev)| ncc.score > prev.score) {
                    best = Some((sx, sy, ncc));
                }
            }
        }
    }

    let (bx, by, ncc) = match best {
        Some(b) => b,
        None => return None,
    };
    // Sub-cell vertex height removes integer-shift jitter when fitting the yaw parabola.
    let mut peak_score = ncc.score;
    if bx > -max_search_cells && bx < max_search_cells {
        if let (Some(sm), Some(sp)) = (
            ncc_fine(known, moving, base_dx + bx - 1, base_dy + by, MIN_OVERLAP_CELLS),
            ncc_fine(known, moving, base_dx + bx + 1, base_dy + by, MIN_OVERLAP_CELLS),
        ) {
            peak_score += parabola_peak(sm.score, ncc.score, sp.score) - ncc.score;
        }
    }
    if by > -max_search_cells && by < max_search_cells {
        if let (Some(sm), Some(sp)) = (
            ncc_fine(known, moving, base_dx + bx, base_dy + by - 1, MIN_OVERLAP_CELLS),
            ncc_fine(known, moving, base_dx + bx, base_dy + by + 1, MIN_OVERLAP_CELLS),
        ) {
            peak_score += parabola_peak(sm.score, ncc.score, sp.score) - ncc.score;
        }
    }
    let res = YawEval {
        dyaw,
        bx,
        by,
        ncc,
        peak_score: peak_score.min(1.0),
    };
    cache.push(res);
    Some(res)
}

/// Shifts `(bx, by)` so the valid-cell centroid stays put when the rotation angle changes.
fn centroid_compensated(
    bx: i32,
    by: i32,
    old_yaw_deg: f32,
    new_yaw_deg: f32,
    cx: f32,
    cy: f32,
) -> (i32, i32) {
    let (os, oc) = (old_yaw_deg as f64).to_radians().sin_cos();
    let (ns, nc) = (new_yaw_deg as f64).to_radians().sin_cos();
    let ox = cx as f64 * oc - cy as f64 * os;
    let oy = cx as f64 * os + cy as f64 * oc;
    let nx = cx as f64 * nc - cy as f64 * ns;
    let ny = cx as f64 * ns + cy as f64 * nc;
    let sx = bx + ((ox - nx) / CELL_M as f64).round() as i32;
    let sy = by + ((oy - ny) / CELL_M as f64).round() as i32;
    (sx, sy)
}

/// Estimates the main correlation lobe's half-height radius so broad natural textures do not
/// trigger `second` on their own shoulder, while capping it below repeating tile periods.
fn measure_peak_radius(
    known: &Grid,
    rot_now: &Grid,
    bx: i32,
    by: i32,
    peak_score: f32,
    ext_search_cells: i32,
) -> f32 {
    if peak_score <= 0.1 {
        return MIN_PEAK_SEP_M;
    }
    const DIRS: [(i32, i32); 8] = [
        (1, 0),
        (-1, 0),
        (0, 1),
        (0, -1),
        (1, 1),
        (1, -1),
        (-1, 1),
        (-1, -1),
    ];
    let base_dx = rot_now.origin_ix - known.origin_ix;
    let base_dy = rot_now.origin_iy - known.origin_iy;
    let half = peak_score * PEAK_HALF_HEIGHT;
    let mut radius_m = MIN_PEAK_SEP_M;

    for &(ux, uy) in &DIRS {
        let step_m = (ux as f32).hypot(uy as f32) * CELL_M;
        let mut prev = peak_score;
        let mut k = 1i32;
        loop {
            let r_m = k as f32 * step_m;
            if r_m > MAX_PEAK_RADIUS_M {
                break;
            }
            let tx = bx + ux * k;
            let ty = by + uy * k;
            if tx.abs() > ext_search_cells || ty.abs() > ext_search_cells {
                break;
            }
            let s = match ncc_fine(
                known,
                rot_now,
                base_dx + tx,
                base_dy + ty,
                MIN_SECOND_OVERLAP_CELLS,
            ) {
                Some(ncc) => ncc.score,
                None => break,
            };
            if s <= half {
                radius_m = radius_m.max(r_m + PEAK_MARGIN_M);
                break;
            }
            if s > prev + VALLEY_EPS {
                radius_m = radius_m.max((k - 1) as f32 * step_m + PEAK_MARGIN_M);
                break;
            }
            prev = s;
            radius_m = radius_m.max(r_m + PEAK_MARGIN_M);
            k += 1;
        }
    }
    radius_m.clamp(MIN_PEAK_SEP_M, MAX_PEAK_RADIUS_M)
}

/// Sub-cell offset in `[-0.5, 0.5]` from three equally spaced samples `(s_m, s_0, s_p)`.
fn parabola_offset(s_m: f32, s_0: f32, s_p: f32) -> f32 {
    if s_0 < s_m || s_0 < s_p {
        return 0.0;
    }
    let denom = s_m - 2.0 * s_0 + s_p;
    if denom >= -MIN_PARABOLA_CURVATURE {
        return 0.0;
    }
    (0.5 * (s_m - s_p) / denom).clamp(-0.5, 0.5)
}

fn parabola_peak(s_m: f32, s_0: f32, s_p: f32) -> f32 {
    let off = parabola_offset(s_m, s_0, s_p);
    (s_0 + 0.25 * (s_p - s_m) * off).min(1.0)
}

fn fnv1a32(bytes: &[u8]) -> u32 {
    let mut hash = 0x811c_9dc5u32;
    for &b in bytes {
        hash ^= b as u32;
        hash = hash.wrapping_mul(0x0100_0193);
    }
    hash
}

fn read_u16(bytes: &[u8], pos: &mut usize) -> Option<u16> {
    let end = pos.checked_add(2)?;
    let arr: [u8; 2] = bytes.get(*pos..end)?.try_into().ok()?;
    *pos = end;
    Some(u16::from_le_bytes(arr))
}

fn read_u32(bytes: &[u8], pos: &mut usize) -> Option<u32> {
    let end = pos.checked_add(4)?;
    let arr: [u8; 4] = bytes.get(*pos..end)?.try_into().ok()?;
    *pos = end;
    Some(u32::from_le_bytes(arr))
}

fn read_i32(bytes: &[u8], pos: &mut usize) -> Option<i32> {
    let end = pos.checked_add(4)?;
    let arr: [u8; 4] = bytes.get(*pos..end)?.try_into().ok()?;
    *pos = end;
    Some(i32::from_le_bytes(arr))
}

fn read_f32(bytes: &[u8], pos: &mut usize) -> Option<f32> {
    let end = pos.checked_add(4)?;
    let arr: [u8; 4] = bytes.get(*pos..end)?.try_into().ok()?;
    *pos = end;
    Some(f32::from_le_bytes(arr))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::TAU;

    struct Rng(u64);

    impl Rng {
        fn next_u64(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            z ^ (z >> 31)
        }

        fn next_noise(&mut self, amp: f32) -> f32 {
            let u = (self.next_u64() >> 40) as f32 / (1u32 << 24) as f32;
            (u * 2.0 - 1.0) * amp
        }
    }

    fn lattice_hash(ix: i32, iy: i32, seed: u64) -> f32 {
        let mut z = seed
            ^ (ix as u32 as u64).wrapping_mul(0x9e37_79b1_85eb_ca87)
            ^ (iy as u32 as u64).wrapping_mul(0xc2b2_ae3d_27d4_eb4f);
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^= z >> 31;
        let u = (z >> 40) as f32 / (1u32 << 24) as f32;
        u * 2.0 - 1.0
    }

    fn value_noise(x: f32, y: f32, scale_m: f32, seed: u64) -> f32 {
        let sx = x / scale_m;
        let sy = y / scale_m;
        let ix = sx.floor() as i32;
        let iy = sy.floor() as i32;
        let fx = sx - ix as f32;
        let fy = sy - iy as f32;
        let ux = fx * fx * (3.0 - 2.0 * fx);
        let uy = fy * fy * (3.0 - 2.0 * fy);
        let v00 = lattice_hash(ix, iy, seed);
        let v10 = lattice_hash(ix + 1, iy, seed);
        let v01 = lattice_hash(ix, iy + 1, seed);
        let v11 = lattice_hash(ix + 1, iy + 1, seed);
        let top = v00 + (v10 - v00) * ux;
        let bot = v01 + (v11 - v01) * ux;
        top + (bot - top) * uy
    }

    fn random_floor(x: f32, y: f32, seed: u64) -> f32 {
        let n = 0.50 * value_noise(x, y, 0.03, seed)
            + 0.35 * value_noise(x, y, 0.07, seed.wrapping_add(101))
            + 0.15 * value_noise(x, y, 0.18, seed.wrapping_add(211));
        128.0 + 110.0 * n
    }

    fn tile_grout_floor(x: f32, y: f32) -> f32 {
        let period = 0.20f32;
        let gx = (x - (x / period).round() * period).abs();
        let gy = (y - (y / period).round() * period).abs();
        if gx < 0.015 || gy < 0.015 {
            60.0
        } else {
            185.0
        }
    }

    fn tile_wave_floor(x: f32, y: f32) -> f32 {
        let k = TAU / 0.20;
        128.0 + 60.0 * (x * k).cos() * (y * k).cos()
    }

    fn test_camera() -> Camera {
        let width = 640usize;
        let height = 480usize;
        let fx = (width as f32 * 0.5) / 34.0_f32.to_radians().tan();
        let fy = (height as f32 * 0.5) / 27.0_f32.to_radians().tan();
        Camera {
            width,
            height,
            fx,
            fy,
            height_m: 0.20,
            pitch_deg: 15.0,
            ahead_m: 0.05,
        }
    }

    fn all_free() -> [f32; OBSTACLE_BLOCKS] {
        [10.0; OBSTACLE_BLOCKS]
    }

    fn render_floor<F: Fn(f32, f32) -> f32>(
        cam: &Camera,
        true_pose: Pose,
        gain: f32,
        bias: f32,
        noise_amp: f32,
        seed: u64,
        floor: F,
    ) -> Vec<u8> {
        let mut img = vec![0u8; cam.width * cam.height];
        let mut rng = Rng(seed);
        let cx = cam.width as f32 * 0.5;
        let cy = cam.height as f32 * 0.5;
        let (sin_p, cos_p) = cam.pitch_deg.to_radians().sin_cos();
        let (sin_y, cos_y) = true_pose.yaw_deg.to_radians().sin_cos();
        for row in 0..cam.height {
            let v = (row as f32 - cy) / cam.fy;
            let down = sin_p + v * cos_p;
            if down <= 1e-4 {
                continue;
            }
            let far = cam.height_m / down;
            let ahead = cam.ahead_m + far * (cos_p - v * sin_p);
            if ahead <= 0.0 || far > 20.0 {
                continue;
            }
            let row_off = row * cam.width;
            for col in 0..cam.width {
                let u = (col as f32 - cx) / cam.fx;
                let left = -u * far;
                let wx = true_pose.x + ahead * cos_y - left * sin_y;
                let wy = true_pose.y + ahead * sin_y + left * cos_y;
                let lum = floor(wx, wy) * gain + bias + rng.next_noise(noise_amp);
                img[row_off + col] = lum.round().clamp(0.0, 255.0) as u8;
            }
        }
        img
    }

    fn pose_looking_at(target_x: f32, target_y: f32, dist: f32, yaw_deg: f32) -> Pose {
        let (sy, cy) = yaw_deg.to_radians().sin_cos();
        Pose {
            x: target_x - dist * cy,
            y: target_y - dist * sy,
            yaw_deg,
        }
    }

    #[test]
    fn matches_across_headings_with_exposure_and_noise() {
        let cam = test_camera();
        let free = all_free();
        let known_pose = pose_looking_at(0.90, 0.00, 0.90, 0.0);
        let known_img = render_floor(&cam, known_pose, 1.0, 0.0, 3.0, 1, |x, y| {
            random_floor(x, y, 42)
        });
        let known = View::from_luma(&known_img, &cam, known_pose, &free).unwrap();

        let cases = [
            (0.0f32, 0.11f32, -0.07f32, 3.2f32, 0.72f32, -14.0f32),
            (40.0, -0.14, 0.09, -2.7, 1.15, 10.0),
            (90.0, 0.08, 0.13, 4.1, 0.75, 18.0),
            (180.0, -0.09, -0.12, -3.5, 0.70, -12.0),
        ];

        for (idx, &(heading, true_dx, true_dy, true_dyaw, gain, bias)) in cases.iter().enumerate() {
            let true_pose = pose_looking_at(0.90, 0.00, 0.90, heading);
            let now_img = render_floor(
                &cam,
                true_pose,
                gain,
                bias,
                3.0,
                100 + idx as u64,
                |x, y| random_floor(x, y, 42),
            );
            let odom = Pose {
                x: true_pose.x - true_dx,
                y: true_pose.y - true_dy,
                yaw_deg: true_pose.yaw_deg - true_dyaw,
            };
            let now = View::from_luma(&now_img, &cam, odom, &free).unwrap();
            let m = compare(&known, &now, 0.30, 6.0);
            assert!(
                m.sure,
                "heading {}: expected sure match, got {:?}",
                heading, m
            );
            let pos_err = (m.dx - true_dx).hypot(m.dy - true_dy);
            let yaw_err = (m.dyaw - true_dyaw).abs();
            assert!(
                pos_err <= 0.01,
                "heading {}: pos error {:.4} m > 0.01 m ({:?})",
                heading,
                pos_err,
                m
            );
            assert!(
                yaw_err <= 0.7,
                "heading {}: yaw error {:.3} deg > 0.7 deg ({:?})",
                heading,
                yaw_err,
                m
            );
        }
    }

    #[test]
    fn rejects_periodic_20cm_tiled_floor() {
        let cam = test_camera();
        let free = all_free();
        let pose_a = pose_looking_at(0.90, 0.00, 0.90, 0.0);
        let pose_b = pose_looking_at(0.90, 0.00, 0.90, 40.0);
        let odom_b = Pose {
            x: pose_b.x - 0.05,
            y: pose_b.y + 0.04,
            yaw_deg: pose_b.yaw_deg - 2.0,
        };

        let ka = render_floor(&cam, pose_a, 1.0, 0.0, 3.0, 11, tile_grout_floor);
        let nb = render_floor(&cam, pose_b, 0.85, -10.0, 3.0, 12, tile_grout_floor);
        let va = View::from_luma(&ka, &cam, pose_a, &free).unwrap();
        let vb = View::from_luma(&nb, &cam, odom_b, &free).unwrap();
        let m1 = compare(&va, &vb, 0.30, 6.0);
        assert!(!m1.sure, "grout tiles must not be sure: {:?}", m1);
        // Even a 10 cm search window must catch the 20 cm repeat via the +15 cm extended margin.
        let m2 = compare(&va, &vb, 0.10, 6.0);
        assert!(!m2.sure, "grout tiles (small search) must not be sure: {:?}", m2);

        let wa = render_floor(&cam, pose_a, 1.0, 0.0, 3.0, 13, tile_wave_floor);
        let wb = render_floor(&cam, pose_b, 0.85, -10.0, 3.0, 14, tile_wave_floor);
        let vwa = View::from_luma(&wa, &cam, pose_a, &free).unwrap();
        let vwb = View::from_luma(&wb, &cam, odom_b, &free).unwrap();
        let mw = compare(&vwa, &vwb, 0.30, 6.0);
        assert!(!mw.sure, "wave tiles must not be sure: {:?}", mw);
    }

    #[test]
    fn rejects_plain_floor() {
        let cam = test_camera();
        let free = all_free();
        let pose = pose_looking_at(0.90, 0.00, 0.90, 0.0);

        let a = render_floor(&cam, pose, 1.0, 0.0, 3.0, 21, |_, _| 128.0);
        let b = render_floor(&cam, pose, 1.0, 0.0, 3.0, 22, |_, _| 155.0);
        let va = View::from_luma(&a, &cam, pose, &free).unwrap();
        let vb = View::from_luma(&b, &cam, pose, &free).unwrap();
        let m = compare(&va, &vb, 0.30, 6.0);
        assert!(!m.sure, "plain noisy floor must not be sure: {:?}", m);

        let c = render_floor(&cam, pose, 1.0, 0.0, 0.0, 23, |x, _| 128.0 + 35.0 * x);
        let d = render_floor(&cam, pose, 1.0, 0.0, 0.0, 24, |x, _| 128.0 + 35.0 * x);
        let vc = View::from_luma(&c, &cam, pose, &free).unwrap();
        let vd = View::from_luma(&d, &cam, pose, &free).unwrap();
        let mg = compare(&vc, &vd, 0.30, 6.0);
        assert!(!mg.sure, "slow gradient plain floor must not be sure: {:?}", mg);
    }

    #[test]
    fn rejects_fifty_pairs_of_different_floors() {
        let cam = test_camera();
        let free = all_free();
        let pose_a = pose_looking_at(0.90, 0.00, 0.90, 0.0);
        let pose_b = pose_looking_at(0.90, 0.00, 0.90, 35.0);

        for seed in 0u64..50 {
            let sa = 1000 + seed * 2;
            let sb = sa + 1;
            let ia = render_floor(&cam, pose_a, 1.0, 0.0, 3.0, sa, |x, y| {
                random_floor(x, y, sa)
            });
            let ib = render_floor(&cam, pose_b, 0.80, -8.0, 3.0, sb, |x, y| {
                random_floor(x, y, sb)
            });
            let va = View::from_luma(&ia, &cam, pose_a, &free).unwrap();
            let vb = View::from_luma(&ib, &cam, pose_b, &free).unwrap();
            let m = compare(&va, &vb, 0.30, 6.0);
            assert!(
                !m.sure,
                "seed {}: different floors must not be sure: {:?}",
                seed, m
            );
        }
    }

    #[test]
    fn bytes_round_trip_and_reject_corruption() {
        let cam = test_camera();
        let free = all_free();
        let pose_a = pose_looking_at(0.90, 0.00, 0.90, 0.0);
        let pose_b = pose_looking_at(0.90, 0.00, 0.90, 90.0);
        let odom_b = Pose {
            x: pose_b.x - 0.07,
            y: pose_b.y + 0.06,
            yaw_deg: pose_b.yaw_deg - 2.3,
        };
        let ia = render_floor(&cam, pose_a, 1.0, 0.0, 3.0, 31, |x, y| {
            random_floor(x, y, 777)
        });
        let ib = render_floor(&cam, pose_b, 0.78, -10.0, 3.0, 32, |x, y| {
            random_floor(x, y, 777)
        });
        let va = View::from_luma(&ia, &cam, pose_a, &free).unwrap();
        let vb = View::from_luma(&ib, &cam, odom_b, &free).unwrap();

        let bytes_a = va.to_bytes();
        let bytes_b = vb.to_bytes();
        assert!(
            bytes_a.len() < 40_000,
            "expected compact bytes, got {}",
            bytes_a.len()
        );
        let ra = View::from_bytes(&bytes_a).expect("valid bytes_a");
        let rb = View::from_bytes(&bytes_b).expect("valid bytes_b");

        assert_eq!(ra.width(), va.width());
        assert_eq!(ra.height(), va.height());
        assert_eq!(ra.valid_cells(), va.valid_cells());
        assert_eq!(ra.fine.origin_ix, va.fine.origin_ix);
        assert_eq!(ra.fine.origin_iy, va.fine.origin_iy);
        assert!((ra.noise_luma() - va.noise_luma()).abs() < 1e-6);

        let m = compare(&ra, &rb, 0.30, 6.0);
        assert!(m.sure, "round-tripped views must still match: {:?}", m);
        assert!((m.dx - 0.07).hypot(m.dy + 0.06) <= 0.01);
        assert!((m.dyaw - 2.3).abs() <= 0.7);

        // Truncation, trailing data, version mismatch and bit flips must all fail cleanly.
        assert!(View::from_bytes(&bytes_a[..bytes_a.len() - 1]).is_none());
        let mut extended = bytes_a.clone();
        extended.push(0);
        assert!(View::from_bytes(&extended).is_none());
        let mut bad_ver = bytes_a.clone();
        bad_ver[4] = FORMAT_VERSION + 1;
        let len = bad_ver.len();
        let sum = fnv1a32(&bad_ver[..len - CHECKSUM_LEN]);
        bad_ver[len - CHECKSUM_LEN..].copy_from_slice(&sum.to_le_bytes());
        assert!(View::from_bytes(&bad_ver).is_none());
        let mut flipped = bytes_a.clone();
        flipped[HEADER_LEN] ^= 0x01;
        assert!(View::from_bytes(&flipped).is_none());

        let empty = View::empty(pose_a, 0.0);
        let empty_rt = View::from_bytes(&empty.to_bytes()).expect("empty round trip");
        assert_eq!(empty_rt.valid_cells(), 0);
    }

    #[test]
    fn obstacle_mask_and_edge_rejection_and_negative_pose() {
        let cam = test_camera();
        let mut blocked = [10.0; OBSTACLE_BLOCKS];
        for b in &mut blocked[..8] {
            *b = 0.50;
        }
        let pose = Pose {
            x: -5.20,
            y: -3.70,
            yaw_deg: 130.0,
        };
        let img = render_floor(&cam, pose, 1.0, 0.0, 2.0, 51, |x, y| {
            random_floor(x, y, 99)
        });
        let full = View::from_luma(&img, &cam, pose, &all_free()).unwrap();
        let masked = View::from_luma(&img, &cam, pose, &blocked).unwrap();
        assert!(masked.valid_cells() > 0);
        assert!(masked.valid_cells() < full.valid_cells());

        // True shift beyond the search box must never be reported as sure.
        let odom_far = Pose {
            x: pose.x - 0.36,
            y: pose.y,
            yaw_deg: pose.yaw_deg,
        };
        let img_far = render_floor(&cam, pose, 0.9, 0.0, 2.0, 52, |x, y| {
            random_floor(x, y, 99)
        });
        let far = View::from_luma(&img_far, &cam, odom_far, &all_free()).unwrap();
        let m_far = compare(&full, &far, 0.30, 6.0);
        assert!(!m_far.sure, "edge/out-of-range offset must not be sure: {:?}", m_far);

        // Negative coordinates with an in-range offset must still match accurately.
        let odom_neg = Pose {
            x: pose.x - 0.09,
            y: pose.y + 0.08,
            yaw_deg: pose.yaw_deg - 2.4,
        };
        let img_neg = render_floor(&cam, pose, 0.85, 5.0, 3.0, 53, |x, y| {
            random_floor(x, y, 99)
        });
        let neg = View::from_luma(&img_neg, &cam, odom_neg, &all_free()).unwrap();
        let m_neg = compare(&full, &neg, 0.30, 6.0);
        assert!(m_neg.sure, "negative pose match failed: {:?}", m_neg);
        assert!((m_neg.dx - 0.09).hypot(m_neg.dy + 0.08) <= 0.01);
        assert!((m_neg.dyaw - 2.4).abs() <= 0.7);

        // Bad inputs return None rather than panicking.
        assert!(View::from_luma(&img[..10], &cam, pose, &all_free()).is_none());
        let mut bad_cam = cam;
        bad_cam.fx = 0.0;
        assert!(View::from_luma(&img, &bad_cam, pose, &all_free()).is_none());
    }

    #[test]
    fn projection_inverse_matches_forward_equations() {
        let cam = test_camera();
        let (sin_p, cos_p) = cam.pitch_deg.to_radians().sin_cos();
        let cx = cam.width as f32 * 0.5;
        let cy = cam.height as f32 * 0.5;
        for &(col, row) in &[(320.0f32, 240.0f32), (120.0, 420.0), (580.0, 310.0)] {
            let v = (row - cy) / cam.fy;
            let u = (col - cx) / cam.fx;
            let down = sin_p + v * cos_p;
            let far = cam.height_m / down;
            let ahead = cam.ahead_m + far * (cos_p - v * sin_p);
            let left = -u * far;

            let da = ahead - cam.ahead_m;
            let depth = da * cos_p + cam.height_m * sin_p;
            let inv_v = (cam.height_m * cos_p - da * sin_p) / depth;
            let inv_u = -left / depth;
            let inv_col = inv_u * cam.fx + cx;
            let inv_row = inv_v * cam.fy + cy;
            assert!((inv_col - col).abs() < 1e-3);
            assert!((inv_row - row).abs() < 1e-3);
        }
    }
}
