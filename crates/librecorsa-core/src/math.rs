//! Small planar math helpers (the 2D part of what the TypeScript gets from `THREE.MathUtils` and `Vector3`).
//!
//! World frame: the game's Three.js world seen from above. `x` is the world X axis and `y` is the world **Z** axis
//! (Three.js is Y-up; height is carried separately). On a screen with y pointing down this draws the circuit the
//! right way round, and a heading of `0` points along +X with positive angles turning clockwise (to the right).

use serde::{Deserialize, Serialize};
use std::ops::{Add, AddAssign, Mul, Neg, Sub, SubAssign};

pub const DEG2RAD: f64 = std::f64::consts::PI / 180.0;
pub const RAD2DEG: f64 = 180.0 / std::f64::consts::PI;
pub const G: f64 = 9.81;
pub const RADS2RPM: f64 = 30.0 / std::f64::consts::PI;
pub const RPM2RADS: f64 = std::f64::consts::PI / 30.0;
pub const KMH: f64 = 3.6;

#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

impl Vec2 {
    pub const ZERO: Vec2 = Vec2 { x: 0.0, y: 0.0 };
    #[inline]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
    #[inline]
    pub fn from_angle(rad: f64) -> Self {
        Self::new(rad.cos(), rad.sin())
    }
    #[inline]
    pub fn dot(self, o: Vec2) -> f64 {
        self.x * o.x + self.y * o.y
    }
    /// z of the 3D cross product (positive when `o` is clockwise of `self` on a y-down screen)
    #[inline]
    pub fn cross(self, o: Vec2) -> f64 {
        self.x * o.y - self.y * o.x
    }
    #[inline]
    pub fn length(self) -> f64 {
        self.x.hypot(self.y)
    }
    #[inline]
    pub fn length_sq(self) -> f64 {
        self.x * self.x + self.y * self.y
    }
    #[inline]
    pub fn normalized(self) -> Self {
        let l = self.length();
        if l > 1e-12 {
            self * (1.0 / l)
        } else {
            Vec2::new(1.0, 0.0)
        }
    }
    /// The vector turned 90° to the right (clockwise on screen): the "right" of a heading
    #[inline]
    pub fn right(self) -> Self {
        Vec2::new(-self.y, self.x)
    }
    #[inline]
    pub fn rotated(self, rad: f64) -> Self {
        let (s, c) = rad.sin_cos();
        Vec2::new(self.x * c - self.y * s, self.x * s + self.y * c)
    }
    #[inline]
    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }
    #[inline]
    pub fn distance(self, o: Vec2) -> f64 {
        (self - o).length()
    }
    #[inline]
    pub fn lerp(self, o: Vec2, t: f64) -> Self {
        self + (o - self) * t
    }
}

impl Add for Vec2 {
    type Output = Vec2;
    #[inline]
    fn add(self, o: Vec2) -> Vec2 {
        Vec2::new(self.x + o.x, self.y + o.y)
    }
}
impl AddAssign for Vec2 {
    #[inline]
    fn add_assign(&mut self, o: Vec2) {
        self.x += o.x;
        self.y += o.y;
    }
}
impl Sub for Vec2 {
    type Output = Vec2;
    #[inline]
    fn sub(self, o: Vec2) -> Vec2 {
        Vec2::new(self.x - o.x, self.y - o.y)
    }
}
impl SubAssign for Vec2 {
    #[inline]
    fn sub_assign(&mut self, o: Vec2) {
        self.x -= o.x;
        self.y -= o.y;
    }
}
impl Mul<f64> for Vec2 {
    type Output = Vec2;
    #[inline]
    fn mul(self, k: f64) -> Vec2 {
        Vec2::new(self.x * k, self.y * k)
    }
}
impl Neg for Vec2 {
    type Output = Vec2;
    #[inline]
    fn neg(self) -> Vec2 {
        Vec2::new(-self.x, -self.y)
    }
}

#[inline]
pub fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}
#[inline]
pub fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}
/// Hermite smoothstep of `x` between `e0` and `e1` (as `THREE.MathUtils.smoothstep`)
#[inline]
pub fn smoothstep(x: f64, e0: f64, e1: f64) -> f64 {
    if x <= e0 {
        return 0.0;
    }
    if x >= e1 {
        return 1.0;
    }
    let t = (x - e0) / (e1 - e0);
    t * t * (3.0 - 2.0 * t)
}
/// First-order low-pass toward `target` with time constant `tau` over `dt`
#[inline]
pub fn approach(current: f64, target: f64, dt: f64, tau: f64) -> f64 {
    if tau <= 0.0 {
        return target;
    }
    current + (target - current) * (dt / tau).min(1.0)
}
/// Moves `current` toward `target` by at most `max_delta`
#[inline]
pub fn move_toward(current: f64, target: f64, max_delta: f64) -> f64 {
    current + clamp(target - current, -max_delta, max_delta)
}
/// Wraps a distance into `[0, length)`
#[inline]
pub fn wrap_s(s: f64, length: f64) -> f64 {
    let r = s % length;
    if r < 0.0 {
        r + length
    } else {
        r
    }
}
/// Signed shortest difference `b - a` of two lap distances on a loop of `length`
#[inline]
pub fn s_delta(a: f64, b: f64, length: f64) -> f64 {
    let mut d = (b - a) % length;
    if d > length * 0.5 {
        d -= length;
    } else if d < -length * 0.5 {
        d += length;
    }
    d
}
/// Wraps an angle into `(-π, π]`
#[inline]
pub fn wrap_angle(a: f64) -> f64 {
    let mut r = a % std::f64::consts::TAU;
    if r > std::f64::consts::PI {
        r -= std::f64::consts::TAU;
    } else if r <= -std::f64::consts::PI {
        r += std::f64::consts::TAU;
    }
    r
}

/// A small, deterministic PRNG (mulberry32, as the TypeScript's seeded helpers use) so races replay identically
#[derive(Debug, Clone)]
pub struct Rng(u32);
impl Rng {
    pub fn new(seed: u32) -> Self {
        Rng(seed)
    }
    pub fn next_u32(&mut self) -> u32 {
        self.0 = self.0.wrapping_add(0x6D2B79F5);
        let mut t = self.0;
        t = (t ^ (t >> 15)).wrapping_mul(t | 1);
        t ^= t.wrapping_add((t ^ (t >> 7)).wrapping_mul(t | 61));
        t ^ (t >> 14)
    }
    /// Uniform in `[0, 1)`
    pub fn next_f64(&mut self) -> f64 {
        self.next_u32() as f64 / 4294967296.0
    }
    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next_f64()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wraps() {
        assert!((wrap_s(-1.0, 10.0) - 9.0).abs() < 1e-12);
        assert!((s_delta(9.0, 1.0, 10.0) - 2.0).abs() < 1e-12);
        assert!((s_delta(1.0, 9.0, 10.0) + 2.0).abs() < 1e-12);
        assert!((wrap_angle(3.0 * std::f64::consts::PI) - std::f64::consts::PI).abs() < 1e-9);
    }
    #[test]
    fn right_is_clockwise() {
        let r = Vec2::new(1.0, 0.0).right();
        assert_eq!(r, Vec2::new(0.0, 1.0));
    }
}
