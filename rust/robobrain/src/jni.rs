//! The functions Kotlin calls for the vision (`NativeVision`), and the way to Java's arrays. Arrays are copied in and out, so nothing here holds on
//! to memory of the app, and wrong sizes or a panic give `null`: Kotlin then does the work itself.

use crate::picture::{average5, clearness, corners, noise, small, Corners, SCALE};
use crate::track::{coarse, track, Picture, Settings, Small};
use std::ffi::c_void;
use std::panic::{catch_unwind, AssertUnwindSafe};

pub type Env = *mut *const [*const c_void; 233];
pub type Object = *mut c_void;

// Places in the function table of the Java Native Interface (JNI specification, chapter 4).
const GET_ARRAY_LENGTH: usize = 171;
const NEW_BYTE_ARRAY: usize = 176;
const NEW_FLOAT_ARRAY: usize = 181;
const NEW_DOUBLE_ARRAY: usize = 182;
const GET_BYTE_ARRAY_REGION: usize = 200;
const GET_INT_ARRAY_REGION: usize = 203;
const GET_LONG_ARRAY_REGION: usize = 204;
const GET_FLOAT_ARRAY_REGION: usize = 205;
const GET_DOUBLE_ARRAY_REGION: usize = 206;
const SET_BYTE_ARRAY_REGION: usize = 208;
const SET_INT_ARRAY_REGION: usize = 211;
const SET_LONG_ARRAY_REGION: usize = 212;
const SET_FLOAT_ARRAY_REGION: usize = 213;
const SET_DOUBLE_ARRAY_REGION: usize = 214;

type Length = unsafe extern "system" fn(Env, Object) -> i32;
type NewArray = unsafe extern "system" fn(Env, i32) -> Object;
type Region = unsafe extern "system" fn(Env, Object, i32, i32, *mut c_void);

pub struct Java(Env);

impl Java {
    /// # Safety
    /// `F` has to be the type of the function at that place.
    unsafe fn function<F: Copy>(&self, place: usize) -> F {
        std::mem::transmute_copy(&(**self.0)[place])
    }

    fn read<T: Copy + Default>(&self, array: Object, place: usize) -> Option<Vec<T>> {
        if array.is_null() {
            return None;
        }
        unsafe {
            let n = self.function::<Length>(GET_ARRAY_LENGTH)(self.0, array);
            let mut out = vec![T::default(); n as usize];
            self.function::<Region>(place)(self.0, array, 0, n, out.as_mut_ptr().cast());
            Some(out)
        }
    }

    pub fn bytes(&self, array: Object) -> Option<Vec<u8>> {
        self.read(array, GET_BYTE_ARRAY_REGION)
    }

    pub fn floats(&self, array: Object) -> Option<Vec<f32>> {
        self.read(array, GET_FLOAT_ARRAY_REGION)
    }

    pub fn doubles(&self, array: Object) -> Option<Vec<f64>> {
        self.read(array, GET_DOUBLE_ARRAY_REGION)
    }

    pub fn ints(&self, array: Object) -> Option<Vec<i32>> {
        self.read(array, GET_INT_ARRAY_REGION)
    }

    pub fn longs(&self, array: Object) -> Option<Vec<i64>> {
        self.read(array, GET_LONG_ARRAY_REGION)
    }

    /// Writes over an array of Kotlin that has this very length.
    fn put<T>(&self, array: Object, values: &[T], region: usize) {
        unsafe { self.function::<Region>(region)(self.0, array, 0, values.len() as i32, values.as_ptr().cast_mut().cast()) }
    }

    pub fn put_bytes(&self, array: Object, values: &[u8]) {
        self.put(array, values, SET_BYTE_ARRAY_REGION);
    }

    pub fn put_ints(&self, array: Object, values: &[i32]) {
        self.put(array, values, SET_INT_ARRAY_REGION);
    }

    pub fn put_longs(&self, array: Object, values: &[i64]) {
        self.put(array, values, SET_LONG_ARRAY_REGION);
    }

    pub fn put_floats(&self, array: Object, values: &[f32]) {
        self.put(array, values, SET_FLOAT_ARRAY_REGION);
    }

    fn write<T>(&self, values: &[T], new: usize, region: usize) -> Object {
        unsafe {
            let array = self.function::<NewArray>(new)(self.0, values.len() as i32);
            if !array.is_null() {
                self.function::<Region>(region)(self.0, array, 0, values.len() as i32, values.as_ptr().cast_mut().cast());
            }
            array
        }
    }

    pub fn new_bytes(&self, values: &[u8]) -> Object {
        self.write(values, NEW_BYTE_ARRAY, SET_BYTE_ARRAY_REGION)
    }

    fn new_floats(&self, values: &[f32]) -> Object {
        self.write(values, NEW_FLOAT_ARRAY, SET_FLOAT_ARRAY_REGION)
    }

    pub fn new_doubles(&self, values: &[f64]) -> Object {
        self.write(values, NEW_DOUBLE_ARRAY, SET_DOUBLE_ARRAY_REGION)
    }
}

pub fn answer(env: Env, work: impl FnOnce(&Java) -> Option<Object>) -> Object {
    let java = Java(env);
    catch_unwind(AssertUnwindSafe(|| work(&java))).ok().flatten().unwrap_or(std::ptr::null_mut())
}

fn picture(java: &Java, luma: Object, w: i32, h: i32) -> Option<Vec<u8>> {
    let luma = java.bytes(luma)?;
    (w > 0 && h > 0 && luma.len() == w as usize * h as usize).then_some(luma)
}

/// x, y, score of each corner.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_vision_NativeVision_corners0(
    env: Env, _this: Object, luma: Object, w: i32, h: i32, max: i32, quality: f32, distance: i32, radius: i32, border: i32, step: i32,
) -> Object {
    answer(env, |java| {
        let luma = picture(java, luma, w, h)?;
        if max < 0 || radius < 0 || border <= radius || step < 1 {
            return None;
        }
        let c = Corners { min_quality: quality, min_distance: distance, patch_radius: radius as usize, border: border as usize, step: step as usize };
        Some(java.new_floats(corners(&luma, w as usize, h as usize, max as usize, &c).as_flattened()))
    })
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_vision_NativeVision_small0(env: Env, _this: Object, luma: Object, w: i32, h: i32) -> Object {
    answer(env, |java| {
        let luma = picture(java, luma, w, h)?;
        Some(java.new_floats(&small(&luma, w as usize, h as usize)))
    })
}

/// Grain of the picture, as one number.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_vision_NativeVision_noise0(env: Env, _this: Object, luma: Object, w: i32, h: i32) -> Object {
    answer(env, |java| {
        let luma = picture(java, luma, w, h)?;
        Some(java.new_floats(&[noise(&luma, w as usize, h as usize)]))
    })
}

/// What the visibility is made of, see `clearness`.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_vision_NativeVision_clearness0(env: Env, _this: Object, luma: Object, w: i32, h: i32) -> Object {
    answer(env, |java| {
        if w < 3 || h < 3 {
            return None;
        }
        let luma = picture(java, luma, w, h)?;
        Some(java.write(&clearness(&luma, w as usize, h as usize).map(|v| v as f64), NEW_DOUBLE_ARRAY, SET_DOUBLE_ARRAY_REGION))
    })
}

#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_vision_NativeVision_average0(env: Env, _this: Object, luma: Object, w: i32, h: i32) -> Object {
    answer(env, |java| {
        let luma = picture(java, luma, w, h)?;
        Some(java.write(&average5(&luma, w as usize, h as usize), NEW_BYTE_ARRAY, SET_BYTE_ARRAY_REGION))
    })
}

/// x, y, confidence, valid of each point; the search starts in the small pictures at the guess.
#[no_mangle]
pub extern "system" fn Java_io_github_invinciblexray_andropi_vision_NativeVision_track0(
    env: Env, _this: Object, prev: Object, now: Object, w: i32, h: i32, small_prev: Object, small_now: Object,
    points: Object, guess: Object, radius: i32, iterations: i32, min_eig: f32, max_error: f32,
) -> Object {
    answer(env, |java| {
        let (prev, now) = (picture(java, prev, w, h)?, picture(java, now, w, h)?);
        let (small_prev, small_now) = (java.floats(small_prev)?, java.floats(small_now)?);
        let (points, mut guess) = (java.floats(points)?, java.floats(guess)?);
        let (width, height) = (w as usize, h as usize);
        let (sw, sh) = (width / SCALE, height / SCALE);
        if points.len() != guess.len() || small_prev.len() != sw * sh || small_now.len() != sw * sh || sw < 2 || sh < 2 || radius < 0 {
            return None;
        }
        let (a, b) = (Small { px: &small_prev, w: sw, h: sh }, Small { px: &small_now, w: sw, h: sh });
        for (p, g) in points.chunks_exact(2).zip(guess.chunks_exact_mut(2)) {
            (g[0], g[1]) = coarse(&a, &b, p[0], p[1], g[0], g[1]);
        }
        let s = Settings { radius, max_iterations: iterations, min_eig, max_error };
        let prev = Picture { luma: &prev, width, height };
        let now = Picture { luma: &now, width, height };
        Some(java.new_floats(&track(&prev, &now, &points, &guess, &s)))
    })
}
