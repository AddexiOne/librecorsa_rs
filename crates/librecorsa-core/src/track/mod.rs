//! Circuits (`src/lib/track-data.ts`, `src/lib/track-json.ts`, `src/lib/sim/track-surfaces.ts`).
//!
//! A circuit is a closed centreline sampled every few metres. Each sample carries the road's width, the kerbs, the
//! painted run-off, gravel and barrier distances on both sides, the racing line, the sector and the turn it belongs to.
//! The physics asks the track where a wheel is (`project` + `surface_at`), the AI asks for its line ahead
//! (`point_at`), and the HUD and renderer read the whole sample list.

pub mod builder;
pub mod json;
pub mod line;
pub mod registry;

use crate::math::{clamp, lerp, s_delta, wrap_s, Vec2};
use serde::{Deserialize, Serialize};

pub use registry::{TrackEntry, TrackRegistry, TrackSource};

/// What a wheel rolls on (`track-surfaces.ts`)
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Surface {
    Road,
    Kerb,
    /// Painted tarmac run-off beyond the white line
    Runoff,
    Grass,
    Gravel,
    PitLane,
}

impl Surface {
    /// Grip multiplier on the tyre's dry grip
    pub fn grip(self, surfaces: &SurfaceGrip) -> f64 {
        match self {
            Surface::Road | Surface::PitLane => surfaces.road,
            Surface::Kerb => surfaces.kerb,
            Surface::Runoff => surfaces.tarmac,
            Surface::Grass => 0.58,
            Surface::Gravel => 0.42,
        }
    }
    /// Rolling drag coefficient: force per newton of load that the surface takes off the car (`surfaceDragN`)
    pub fn drag_per_n(self) -> f64 {
        match self {
            Surface::Road | Surface::PitLane | Surface::Kerb | Surface::Runoff => 0.0,
            Surface::Grass => 0.06,
            Surface::Gravel => 0.32,
        }
    }
    /// Counts as off track for track limits: all four wheels beyond the white lines (kerbs are track)
    pub fn is_off_track(self) -> bool {
        matches!(self, Surface::Runoff | Surface::Grass | Surface::Gravel)
    }
    pub fn label(self) -> &'static str {
        match self {
            Surface::Road => "Road",
            Surface::Kerb => "Kerb",
            Surface::Runoff => "Run-off",
            Surface::Grass => "Grass",
            Surface::Gravel => "Gravel",
            Surface::PitLane => "Pit lane",
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SurfaceGrip {
    pub road: f64,
    pub tarmac: f64,
    pub kerb: f64,
}
impl Default for SurfaceGrip {
    fn default() -> Self {
        SurfaceGrip { road: 1.0, tarmac: 0.78, kerb: 0.96 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Direction {
    Clockwise,
    Anticlockwise,
}

/// Width of a painted kerb beyond the asphalt edge (m)
pub const KERB_WIDTH_M: f64 = 1.4;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TrackSample {
    pub s: f64,
    pub pos: Vec2,
    /// Height above the circuit's base (m, the world Y)
    pub height: f64,
    pub tangent: Vec2,
    /// Unit vector across the road to the right
    pub right: Vec2,
    pub width: f64,
    /// Signed horizontal curvature of the centreline (1/m, + right)
    pub curvature: f64,
    pub bank_rad: f64,
    pub grip: f64,
    /// Racing line, from the centreline (m, + right)
    pub racing_line: f64,
    /// Curvature of the racing line (1/m, + right)
    pub line_curvature: f64,
    /// The circuit file's own target speed on the line (km/h; 0 when not given)
    pub file_target_kmh: f64,
    pub sector: u8,
    pub turn: u32,
    pub kerb_left: bool,
    pub kerb_right: bool,
    pub runoff_left: f64,
    pub runoff_right: f64,
    pub gravel_left: f64,
    pub gravel_right: f64,
    /// Barrier distance from the centreline (m)
    pub wall_left: f64,
    pub wall_right: f64,
    pub drs: bool,
}

/// A point along the lap, interpolated between samples
#[derive(Debug, Clone, Copy)]
pub struct TrackPoint {
    pub s: f64,
    pub pos: Vec2,
    pub tangent: Vec2,
    pub right: Vec2,
    pub width: f64,
    pub curvature: f64,
    pub line_curvature: f64,
    pub racing_line: f64,
    pub grip: f64,
    pub height: f64,
    pub sector: u8,
    pub turn: u32,
    pub wall_left: f64,
    pub wall_right: f64,
    pub drs: bool,
}

impl TrackPoint {
    /// World position at `lateral` metres right of the centreline
    pub fn at_lateral(&self, lateral: f64) -> Vec2 {
        self.pos + self.right * lateral
    }
    /// World position on the racing line
    pub fn line_pos(&self) -> Vec2 {
        self.at_lateral(self.racing_line)
    }
    pub fn heading(&self) -> f64 {
        self.tangent.angle()
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Turn {
    pub number: u32,
    pub name: String,
    pub complex_name: String,
    pub sector: u8,
    pub apex_kmh: f64,
    pub gear: u8,
    pub right_hander: bool,
    pub radius_m: f64,
    pub angle_deg: f64,
    pub s: f64,
    pub description: String,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Sector {
    pub id: u8,
    pub start_s: f64,
    pub end_s: f64,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct DrsZone {
    pub detection_s: f64,
    pub start_s: f64,
    pub end_s: f64,
}

impl DrsZone {
    pub fn contains(&self, s: f64) -> bool {
        in_window(s, self.start_s, self.end_s)
    }
}

/// Is `s` inside the lap window `[start, end)`, which may wrap through the line
pub fn in_window(s: f64, start: f64, end: f64) -> bool {
    if start <= end {
        s >= start && s < end
    } else {
        s >= start || s < end
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct GridSlot {
    pub slot: u32,
    pub s: f64,
    pub lateral: f64,
}

/// A pit lane: a lane beside the road from `entry_s` to `exit_s`, on the `side` (+1 right, −1 left)
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PitLane {
    pub entry_s: f64,
    pub exit_s: f64,
    pub box_s: f64,
    pub side: f64,
    /// Lateral offset of the lane's centre from the road's centreline (m)
    pub offset_m: f64,
    pub limit_kmh: f64,
}

#[derive(Debug, Clone)]
pub struct Track {
    pub id: String,
    pub name: String,
    pub layout: String,
    pub short_name: String,
    pub country: String,
    pub city: String,
    pub description: String,
    pub author: String,
    pub length: f64,
    pub direction: Direction,
    pub spacing: f64,
    pub samples: Vec<TrackSample>,
    pub turns: Vec<Turn>,
    pub sectors: Vec<Sector>,
    pub drs_zones: Vec<DrsZone>,
    pub grid: Vec<GridSlot>,
    pub pit: Option<PitLane>,
    pub surfaces: SurfaceGrip,
    pub bounds_min: Vec2,
    pub bounds_max: Vec2,
}

/// Where a point lies relative to the track
#[derive(Debug, Clone, Copy)]
pub struct Projection {
    pub s: f64,
    /// Metres right of the centreline
    pub lateral: f64,
    pub index: usize,
}

impl Track {
    pub fn sample_count(&self) -> usize {
        self.samples.len()
    }

    /// Index of the sample at or before `s`, and the fraction to the next one
    #[inline]
    pub fn locate(&self, s: f64) -> (usize, usize, f64) {
        let n = self.samples.len();
        let sw = wrap_s(s, self.length);
        let f = sw / self.spacing;
        let i0 = (f.floor() as usize).min(n - 1);
        let i1 = (i0 + 1) % n;
        let s0 = self.samples[i0].s;
        let s1 = if i1 == 0 { self.length } else { self.samples[i1].s };
        let span = (s1 - s0).max(1e-6);
        (i0, i1, clamp((sw - s0) / span, 0.0, 1.0))
    }

    /// The track at lap distance `s`, interpolated
    pub fn point_at(&self, s: f64) -> TrackPoint {
        let (i0, i1, t) = self.locate(s);
        let a = &self.samples[i0];
        let b = &self.samples[i1];
        let tangent = a.tangent.lerp(b.tangent, t).normalized();
        TrackPoint {
            s: wrap_s(s, self.length),
            pos: a.pos.lerp(b.pos, t),
            tangent,
            right: tangent.right(),
            width: lerp(a.width, b.width, t),
            curvature: lerp(a.curvature, b.curvature, t),
            line_curvature: lerp(a.line_curvature, b.line_curvature, t),
            racing_line: lerp(a.racing_line, b.racing_line, t),
            grip: lerp(a.grip, b.grip, t),
            height: lerp(a.height, b.height, t),
            sector: if t < 0.5 { a.sector } else { b.sector },
            turn: if t < 0.5 { a.turn } else { b.turn },
            wall_left: lerp(a.wall_left, b.wall_left, t),
            wall_right: lerp(a.wall_right, b.wall_right, t),
            drs: a.drs,
        }
    }

    /// Projects a world point onto the centreline. With a `hint` (the last known lap distance) only the samples
    /// near it are searched, as the physics does every step; without one, the whole lap.
    pub fn project(&self, p: Vec2, hint: Option<f64>) -> Projection {
        let n = self.samples.len();
        let best = match hint {
            Some(h) => {
                let (c, _, _) = self.locate(h);
                let window = ((40.0 / self.spacing).ceil() as isize).max(6);
                let mut best = (f64::INFINITY, c);
                for k in -window..=window {
                    let i = (c as isize + k).rem_euclid(n as isize) as usize;
                    let d = self.samples[i].pos.distance(p);
                    if d < best.0 {
                        best = (d, i);
                    }
                }
                // A car far off its hint (a reset, a teleport) falls back to the full search
                if best.0 > 80.0 {
                    self.nearest_sample(p)
                } else {
                    best.1
                }
            }
            None => self.nearest_sample(p),
        };
        // Refine on the two segments around the nearest sample
        let mut out = Projection { s: self.samples[best].s, lateral: 0.0, index: best };
        let mut best_d = f64::INFINITY;
        for (ia, ib) in [((best + n - 1) % n, best), (best, (best + 1) % n)] {
            let a = &self.samples[ia];
            let b = &self.samples[ib];
            let ab = b.pos - a.pos;
            let len2 = ab.length_sq().max(1e-9);
            let t = clamp((p - a.pos).dot(ab) / len2, 0.0, 1.0);
            let q = a.pos + ab * t;
            let d = q.distance(p);
            if d < best_d {
                best_d = d;
                let sb = if ib == 0 { self.length } else { b.s };
                let s = wrap_s(lerp(a.s, sb, t), self.length);
                let right = a.tangent.lerp(b.tangent, t).normalized().right();
                out = Projection { s, lateral: (p - q).dot(right), index: if t < 0.5 { ia } else { ib } };
            }
        }
        out
    }

    fn nearest_sample(&self, p: Vec2) -> usize {
        let mut best = (f64::INFINITY, 0);
        for (i, smp) in self.samples.iter().enumerate() {
            let d = smp.pos.distance(p);
            if d < best.0 {
                best = (d, i);
            }
        }
        best.1
    }

    /// The surface `lateral` metres from the centreline at lap distance `s`
    pub fn surface_at(&self, s: f64, lateral: f64) -> Surface {
        let (i0, i1, t) = self.locate(s);
        let a = &self.samples[i0];
        let b = &self.samples[i1];
        let half = 0.5 * lerp(a.width, b.width, t);
        let left = lateral < 0.0;
        let d = lateral.abs();
        if let Some(pit) = &self.pit {
            if in_window(s, pit.entry_s, pit.exit_s) && (lateral * pit.side) > half + 2.0 && (lateral - pit.offset_m).abs() < 4.5 {
                return Surface::PitLane;
            }
        }
        if d <= half {
            return Surface::Road;
        }
        let near = if t < 0.5 { a } else { b };
        let kerb = if left { near.kerb_left } else { near.kerb_right };
        let beyond = d - half;
        if kerb && beyond <= KERB_WIDTH_M {
            return Surface::Kerb;
        }
        let runoff = if left { lerp(a.runoff_left, b.runoff_left, t) } else { lerp(a.runoff_right, b.runoff_right, t) };
        if beyond <= runoff.max(if kerb { KERB_WIDTH_M } else { 0.0 }) {
            return Surface::Runoff;
        }
        let gravel = if left { lerp(a.gravel_left, b.gravel_left, t) } else { lerp(a.gravel_right, b.gravel_right, t) };
        if beyond <= runoff + gravel {
            return Surface::Gravel;
        }
        Surface::Grass
    }

    /// Barrier distance from the centreline on the side of `lateral`
    pub fn wall_at(&self, s: f64, lateral: f64) -> f64 {
        let p = self.point_at(s);
        if lateral < 0.0 {
            p.wall_left
        } else {
            p.wall_right
        }
    }

    pub fn is_drs(&self, s: f64) -> bool {
        self.drs_zones.iter().any(|z| z.contains(wrap_s(s, self.length)))
    }

    /// Sector (1-based) at `s`
    pub fn sector_at(&self, s: f64) -> u8 {
        let sw = wrap_s(s, self.length);
        for sec in &self.sectors {
            if sw >= sec.start_s && sw < sec.end_s {
                return sec.id;
            }
        }
        self.sectors.last().map(|x| x.id).unwrap_or(1)
    }

    /// Forward distance from `a` to `b` along the lap, in `[0, length)`
    pub fn ahead(&self, a: f64, b: f64) -> f64 {
        wrap_s(b - a, self.length)
    }

    pub fn delta(&self, a: f64, b: f64) -> f64 {
        s_delta(a, b, self.length)
    }

    /// The name of the turn at `s`, if any
    pub fn turn_name_at(&self, s: f64) -> Option<&Turn> {
        let p = self.point_at(s);
        if p.turn == 0 {
            return None;
        }
        self.turns.iter().find(|t| t.number == p.turn)
    }

    /// Finishes a track after its samples are in: tangents, curvatures, bounds, DRS flags, sectors and grid
    pub(crate) fn finish(&mut self) {
        let n = self.samples.len();
        assert!(n >= 8, "a circuit needs at least 8 samples");
        if self.length <= 0.0 {
            let mut l = 0.0;
            for i in 0..n {
                l += self.samples[i].pos.distance(self.samples[(i + 1) % n].pos);
            }
            self.length = l;
        }
        self.spacing = self.length / n as f64;
        // Uniform s: the converters sample every few metres already; this keeps `locate` O(1)
        for (i, smp) in self.samples.iter_mut().enumerate() {
            smp.s = i as f64 * self.length / n as f64;
        }
        // Tangents by central differences (the file's own are kept when present and sane)
        for i in 0..n {
            let a = self.samples[(i + n - 1) % n].pos;
            let b = self.samples[(i + 1) % n].pos;
            let t = (b - a).normalized();
            let smp = &mut self.samples[i];
            if smp.tangent.length() < 0.5 || smp.tangent.dot(t) < 0.9 {
                smp.tangent = t;
            } else {
                smp.tangent = smp.tangent.normalized();
            }
            smp.right = smp.tangent.right();
        }
        // Curvature of the centreline: heading change over distance, lightly smoothed
        let mut k = vec![0.0; n];
        for (i, ki) in k.iter_mut().enumerate() {
            let a = self.samples[(i + n - 1) % n].tangent;
            let b = self.samples[(i + 1) % n].tangent;
            let dth = a.cross(b).atan2(a.dot(b));
            *ki = dth / (2.0 * self.spacing);
        }
        let k = smooth_periodic(&k, 2);
        for (i, smp) in self.samples.iter_mut().enumerate() {
            smp.curvature = k[i];
        }
        // Walls never inside the road, kerbs or run-off the file gives
        for smp in self.samples.iter_mut() {
            let half = smp.width * 0.5;
            let min_l = half + smp.runoff_left + smp.gravel_left + 1.0;
            let min_r = half + smp.runoff_right + smp.gravel_right + 1.0;
            if smp.wall_left < half + 1.0 {
                smp.wall_left = min_l.max(half + 6.0);
            }
            if smp.wall_right < half + 1.0 {
                smp.wall_right = min_r.max(half + 6.0);
            }
        }
        self.compute_line_curvature();
        let mut mn = Vec2::new(f64::INFINITY, f64::INFINITY);
        let mut mx = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for smp in &self.samples {
            for p in [smp.pos + smp.right * -smp.wall_left, smp.pos + smp.right * smp.wall_right] {
                mn.x = mn.x.min(p.x);
                mn.y = mn.y.min(p.y);
                mx.x = mx.x.max(p.x);
                mx.y = mx.y.max(p.y);
            }
        }
        self.bounds_min = mn;
        self.bounds_max = mx;
        for i in 0..n {
            let s = self.samples[i].s;
            let drs = self.drs_zones.iter().any(|z| z.contains(s));
            self.samples[i].drs = drs;
        }
        if self.sectors.is_empty() {
            let l = self.length;
            self.sectors = vec![
                Sector { id: 1, start_s: 0.0, end_s: l / 3.0 },
                Sector { id: 2, start_s: l / 3.0, end_s: 2.0 * l / 3.0 },
                Sector { id: 3, start_s: 2.0 * l / 3.0, end_s: l },
            ];
        }
        for i in 0..n {
            let s = self.samples[i].s;
            let sec = self.sector_at(s);
            self.samples[i].sector = sec;
        }
        if self.grid.is_empty() {
            self.grid = default_grid(self.length, 24);
        }
        self.grid.sort_by_key(|g| g.slot);
    }

    /// Recomputes the racing line's curvature from its offsets (after a new line is set)
    pub fn compute_line_curvature(&mut self) {
        let n = self.samples.len();
        let pts: Vec<Vec2> = self.samples.iter().map(|s| s.pos + s.right * s.racing_line).collect();
        let mut k = vec![0.0; n];
        for (i, ki) in k.iter_mut().enumerate() {
            *ki = menger_curvature(pts[(i + n - 2) % n], pts[i], pts[(i + 2) % n]);
        }
        let k = smooth_periodic(&k, 3);
        for (i, smp) in self.samples.iter_mut().enumerate() {
            smp.line_curvature = k[i];
        }
    }
}

/// Signed curvature of the circle through three points (+ right turn on a y-down screen)
pub fn menger_curvature(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    let ab = b - a;
    let bc = c - b;
    let ac = c - a;
    let denom = ab.length() * bc.length() * ac.length();
    if denom < 1e-9 {
        return 0.0;
    }
    2.0 * ab.cross(bc) / denom
}

/// [1, 2, 1] periodic smoothing, `passes` times
pub fn smooth_periodic(v: &[f64], passes: usize) -> Vec<f64> {
    let n = v.len();
    let mut a = v.to_vec();
    let mut b = vec![0.0; n];
    for _ in 0..passes {
        for i in 0..n {
            b[i] = 0.25 * a[(i + n - 1) % n] + 0.5 * a[i] + 0.25 * a[(i + 1) % n];
        }
        std::mem::swap(&mut a, &mut b);
    }
    a
}

/// The game's default grid (`DEFAULT_GRID_SLOTS`, `src/lib/net/grid-slots.ts`): staggered pairs 8 m apart, pole 6 m
/// behind the line, ±2.8 m off the centreline
pub fn default_grid(length: f64, slots: u32) -> Vec<GridSlot> {
    (0..slots)
        .map(|i| GridSlot {
            slot: i + 1,
            s: wrap_s(-(6.0 + 8.0 * i as f64), length),
            lateral: if i % 2 == 0 { 2.8 } else { -2.8 },
        })
        .collect()
}

/// Builds a track from a `track_data.json`
pub fn from_json(id: &str, raw: &json::RawTrackJson) -> Result<Track, String> {
    if raw.samples.len() < 8 {
        return Err(format!("{id}: only {} samples", raw.samples.len()));
    }
    let md = &raw.metadata;
    let samples: Vec<TrackSample> = raw
        .samples
        .iter()
        .map(|r| {
            let p = |v: &Vec<f64>| if v.len() >= 3 { Vec2::new(v[0], v[2]) } else { Vec2::ZERO };
            let h = if r.p.len() >= 3 { r.p[1] } else { 0.0 };
            let w = if r.w > 1.0 { r.w } else { 12.0 };
            TrackSample {
                s: r.s,
                pos: p(&r.p),
                height: h,
                tangent: p(&r.t),
                right: Vec2::ZERO,
                width: w,
                curvature: 0.0,
                bank_rad: r.b,
                grip: r.g.unwrap_or(1.0),
                racing_line: clamp(r.ro, -(w * 0.5 - 0.9), w * 0.5 - 0.9),
                line_curvature: 0.0,
                file_target_kmh: r.v,
                sector: r.sec,
                turn: r.turn,
                kerb_left: r.k_l > 0.5,
                kerb_right: r.k_r > 0.5,
                runoff_left: r.r_l.max(0.0),
                runoff_right: r.r_r.max(0.0),
                gravel_left: r.g_l.max(0.0),
                gravel_right: r.g_r.max(0.0),
                wall_left: r.w_l,
                wall_right: r.w_r,
                drs: false,
            }
        })
        .collect();
    let length = if md.length_meters > 0.0 { md.length_meters } else { 0.0 };
    let frac = |f: f64| wrap_s(f * if length > 0.0 { length } else { 1.0 }, if length > 0.0 { length } else { 1.0 });
    let mut track = Track {
        id: id.to_string(),
        name: if md.name.is_empty() { id.to_string() } else { md.name.clone() },
        layout: String::new(),
        short_name: if md.short_name.is_empty() { md.name.clone() } else { md.short_name.clone() },
        country: md.country.clone(),
        city: md.city.clone(),
        description: md.description.clone(),
        author: md.author.clone(),
        length,
        direction: if md.direction.starts_with("anti") || md.direction.starts_with("counter") {
            Direction::Anticlockwise
        } else {
            Direction::Clockwise
        },
        spacing: 1.0,
        samples,
        turns: raw
            .turns
            .iter()
            .map(|t| Turn {
                number: t.number,
                name: t.name.clone(),
                complex_name: t.complex_name.clone(),
                sector: t.sector,
                apex_kmh: t.apex_speed_kmh,
                gear: t.gear,
                right_hander: t.direction == "right",
                radius_m: t.radius_m,
                angle_deg: t.angle_deg,
                s: t.s_approx,
                description: t.description.clone(),
            })
            .collect(),
        sectors: raw.sectors.iter().map(|s| Sector { id: s.id, start_s: s.start_s, end_s: s.end_s }).collect(),
        drs_zones: raw
            .drs_zones
            .iter()
            .map(|z| DrsZone { detection_s: frac(z.detection), start_s: frac(z.start), end_s: frac(z.end) })
            .collect(),
        grid: raw.spawn_grid.iter().map(|g| GridSlot { slot: g.slot, s: g.s, lateral: g.lateral }).collect(),
        pit: None,
        surfaces: SurfaceGrip { road: md.surfaces.road_grip, tarmac: md.surfaces.tarmac_grip, kerb: md.surfaces.kerb_grip },
        bounds_min: Vec2::ZERO,
        bounds_max: Vec2::ZERO,
    };
    track.finish();
    // A file whose racing line is flat (the Test Pad's is within ±6 cm) gets one solved here
    let max_line = track.samples.iter().map(|s| s.racing_line.abs()).fold(0.0, f64::max);
    if max_line < 0.5 {
        line::optimise_racing_line(&mut track, 1.1);
    }
    Ok(track)
}

pub fn from_json_str(id: &str, text: &str) -> Result<Track, String> {
    let raw: json::RawTrackJson = serde_json::from_str(text).map_err(|e| format!("{id}: {e}"))?;
    from_json(id, &raw)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_pad() -> Track {
        let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../test-content/tracks/test_pad/track_data.json"))
            .expect("test pad json");
        from_json_str("test_pad", &text).unwrap()
    }

    #[test]
    fn loads_test_pad_json() {
        let t = test_pad();
        assert_eq!(t.samples.len(), 360);
        assert!((t.length - 1800.0).abs() < 1e-6);
        assert_eq!(t.sectors.len(), 3);
        assert_eq!(t.turns.len(), 7);
        assert!(t.drs_zones.len() == 1 && t.is_drs(100.0));
        // Clockwise: the curvature sums to +2π
        let total: f64 = t.samples.iter().map(|s| s.curvature * t.spacing).sum();
        assert!((total - std::f64::consts::TAU).abs() < 0.15, "total turning {total}");
        // A solved racing line uses the road
        let max_line = t.samples.iter().map(|s| s.racing_line.abs()).fold(0.0, f64::max);
        assert!(max_line > 3.0, "line {max_line}");
    }

    #[test]
    fn projection_round_trips() {
        let t = test_pad();
        for &s in &[0.0, 123.0, 700.0, 1333.0, 1799.0] {
            for &lat in &[-5.0, 0.0, 4.0] {
                let p = t.point_at(s).at_lateral(lat);
                let pr = t.project(p, Some(s + 3.0));
                assert!(t.delta(s, pr.s).abs() < 0.6, "s {s} -> {}", pr.s);
                assert!((pr.lateral - lat).abs() < 0.3, "lat {lat} -> {}", pr.lateral);
                let pg = t.project(p, None);
                assert!(t.delta(s, pg.s).abs() < 0.6);
            }
        }
    }

    #[test]
    fn surfaces_by_lateral() {
        let t = test_pad();
        assert_eq!(t.surface_at(10.0, 0.0), Surface::Road);
        assert_eq!(t.surface_at(10.0, 6.9), Surface::Road);
        assert_eq!(t.surface_at(10.0, 10.0), Surface::Runoff);
        assert_eq!(t.surface_at(10.0, -30.0), Surface::Grass);
    }
}
