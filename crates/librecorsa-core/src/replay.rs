//! Session replay: every car's pose and a few channels at a fixed rate in a ring buffer, for the replay viewer.

use crate::math::Vec2;
use crate::physics::vehicle::Vehicle;
use std::collections::VecDeque;

#[derive(Debug, Clone, Copy)]
pub struct CarFrame {
    pub pos: Vec2,
    pub heading: f64,
    pub speed: f32,
    pub steer: f32,
    pub brake: f32,
    pub throttle: f32,
    pub gear: i8,
}

impl CarFrame {
    pub fn of(v: &Vehicle) -> Self {
        CarFrame {
            pos: v.pos,
            heading: v.heading,
            speed: v.speed() as f32,
            steer: (v.steer_angle / v.spec.max_steer_rad) as f32,
            brake: v.brake_applied as f32,
            throttle: v.throttle_applied as f32,
            gear: v.gear as i8,
        }
    }

    pub fn lerp(&self, o: &CarFrame, t: f64) -> CarFrame {
        CarFrame {
            pos: self.pos.lerp(o.pos, t),
            heading: self.heading + crate::math::wrap_angle(o.heading - self.heading) * t,
            speed: self.speed + (o.speed - self.speed) * t as f32,
            steer: self.steer + (o.steer - self.steer) * t as f32,
            brake: if t < 0.5 { self.brake } else { o.brake },
            throttle: if t < 0.5 { self.throttle } else { o.throttle },
            gear: if t < 0.5 { self.gear } else { o.gear },
        }
    }
}

#[derive(Debug, Clone)]
pub struct Replay {
    interval: f64,
    capacity: usize,
    next_at: f64,
    frames: VecDeque<(f64, Vec<CarFrame>)>,
}

impl Replay {
    pub fn new(interval: f64, capacity: usize) -> Self {
        Replay { interval, capacity, next_at: 0.0, frames: VecDeque::new() }
    }
    pub fn due(&self, t: f64) -> bool {
        t >= self.next_at
    }
    pub fn push(&mut self, t: f64, cars: Vec<CarFrame>) {
        self.next_at = t + self.interval;
        if self.frames.len() >= self.capacity {
            self.frames.pop_front();
        }
        self.frames.push_back((t, cars));
    }
    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }
    pub fn len(&self) -> usize {
        self.frames.len()
    }
    pub fn start(&self) -> f64 {
        self.frames.front().map(|f| f.0).unwrap_or(0.0)
    }
    pub fn end(&self) -> f64 {
        self.frames.back().map(|f| f.0).unwrap_or(0.0)
    }
    /// Every car's interpolated frame at time t
    pub fn at(&self, t: f64) -> Option<Vec<CarFrame>> {
        if self.frames.is_empty() {
            return None;
        }
        let i = self.frames.partition_point(|f| f.0 < t);
        if i == 0 {
            return Some(self.frames[0].1.clone());
        }
        if i >= self.frames.len() {
            return Some(self.frames.back()?.1.clone());
        }
        let (t0, a) = &self.frames[i - 1];
        let (t1, b) = &self.frames[i];
        let f = ((t - t0) / (t1 - t0).max(1e-9)).clamp(0.0, 1.0);
        Some(a.iter().zip(b.iter()).map(|(x, y)| x.lerp(y, f)).collect())
    }
}
