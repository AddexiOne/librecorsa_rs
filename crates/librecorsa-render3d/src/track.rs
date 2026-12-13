//! The circuit in 3D, built from the track samples: the road with its white edge lines and rubbered line, kerbs,
//! run-off, gravel traps, mown grass, concrete barriers with their catch fences, the grid boxes and the start line,
//! the pit lane and its garages, a grandstand on the main straight, braking boards, trees and the hills around.

use crate::digits;
use crate::mesh::{srgb, Builder, Kind, Mat, MeshData};
use glam::{Mat4, Vec2, Vec3};
use librecorsa_core::track::{Track, KERB_WIDTH_M};

/// One cross-section of the circuit, between samples (Catmull-Rom on the centreline)
#[derive(Clone, Copy)]
struct Station {
    s: f32,
    pos: Vec3,
    fwd: Vec3,
    right: Vec3,
    bank: f32,
    half: f32,
    line: f32,
    kerb_l: f32,
    kerb_r: f32,
    run_l: f32,
    run_r: f32,
    grav_l: f32,
    grav_r: f32,
    wall_l: f32,
    wall_r: f32,
    turn: u32,
}

impl Station {
    /// The point `lat` metres right of the centre, `up` above the banked surface
    fn at(&self, lat: f32, up: f32) -> Vec3 {
        let flat = self.right * lat;
        self.pos + flat + Vec3::Y * (lat * self.bank.sin() + up)
    }
    fn normal(&self) -> Vec3 {
        let r = (self.right + Vec3::Y * self.bank.sin()).normalize();
        r.cross(self.fwd).normalize()
    }
}

pub struct TrackScene {
    /// Surfaces that only take shadows (road, verges, the ground)
    pub ground: MeshData,
    /// Things that cast shadows (barriers, buildings, stands, trees, boards)
    pub scenery: MeshData,
    /// The start gantry's five red lights, as one lamp mesh placed five times
    pub lamp: MeshData,
    pub lamps: Vec<Mat4>,
    /// Where the centre of the circuit is, and how far it reaches (for the shadow and the hills)
    pub centre: Vec3,
    pub radius: f32,
}

struct Rng(u32);
impl Rng {
    fn next(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        (self.0 as f64 / u32::MAX as f64) as f32
    }
    fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.next()
    }
}

const SUB: usize = 4;

fn stations(track: &Track) -> Vec<Station> {
    let n = track.samples.len();
    let smp = &track.samples;
    let p3 = |i: usize| {
        let s = &smp[i % n];
        Vec3::new(s.pos.x as f32, s.height as f32, s.pos.y as f32)
    };
    let mut out = Vec::with_capacity(n * SUB + 1);
    for i in 0..n {
        let a = &smp[i];
        let b = &smp[(i + 1) % n];
        // Curvature averaged a little, to keep the inner verges short of the turn's centre (as the 2D view does)
        let k: f64 = (0..7).map(|j| smp[(i + n + j - 3) % n].curvature).sum::<f64>() / 7.0;
        for j in 0..SUB {
            let t = j as f32 / SUB as f32;
            let pts = [p3(i + n - 1), p3(i), p3(i + 1), p3(i + 2)];
            let pos = crate::mesh::catmull_rom(&pts, (1.0 + t) / 3.0);
            let ahead = crate::mesh::catmull_rom(&pts, ((1.0 + t) / 3.0 + 0.02).min(1.0));
            let behind = crate::mesh::catmull_rom(&pts, ((1.0 + t) / 3.0 - 0.02).max(0.0));
            let fwd = (ahead - behind).normalize();
            let flat = Vec3::new(fwd.x, 0.0, fwd.z).normalize();
            // right = forward × up, which with Y up is (-fz, 0, fx): the track's own right
            let right = Vec3::new(-flat.z, 0.0, flat.x);
            let l = |x: f64, y: f64| (x + (y - x) * t as f64) as f32;
            let half = 0.5 * l(a.width, b.width);
            let kl = l(if a.kerb_left { KERB_WIDTH_M } else { 0.0 }, if b.kerb_left { KERB_WIDTH_M } else { 0.0 });
            let kr = l(if a.kerb_right { KERB_WIDTH_M } else { 0.0 }, if b.kerb_right { KERB_WIDTH_M } else { 0.0 });
            let run_l = half + l(a.runoff_left, b.runoff_left).max(kl);
            let run_r = half + l(a.runoff_right, b.runoff_right).max(kr);
            let grav_l = run_l + l(a.gravel_left, b.gravel_left);
            let grav_r = run_r + l(a.gravel_right, b.gravel_right);
            let wall_l = l(a.wall_left, b.wall_left).max(grav_l + 1.0);
            let wall_r = l(a.wall_right, b.wall_right).max(grav_r + 1.0);
            let limit = |d: f32, right_side: bool| -> f32 {
                let inner = (k > 0.0) == right_side && k.abs() > 1e-4;
                if inner {
                    d.min(0.92 / k.abs() as f32)
                } else {
                    d
                }
            };
            out.push(Station {
                s: l(a.s, if i + 1 == n { track.length } else { b.s }),
                pos,
                fwd,
                right,
                bank: l(a.bank_rad, b.bank_rad),
                half,
                line: l(a.racing_line, b.racing_line),
                kerb_l: limit(half + kl, false) - half.min(limit(half, false)),
                kerb_r: limit(half + kr, true) - half.min(limit(half, true)),
                run_l: limit(run_l, false),
                run_r: limit(run_r, true),
                grav_l: limit(grav_l, false),
                grav_r: limit(grav_r, true),
                wall_l: limit(wall_l, false),
                wall_r: limit(wall_r, true),
                turn: a.turn,
            });
        }
    }
    // Close the loop with the first station again, a lap further on (so the stripes run on)
    let mut last = out[0];
    last.s = track.length as f32;
    out.push(last);
    out
}

/// A strip along the circuit between two lateral offsets (each a function of the station), raised `up` m
#[allow(clippy::too_many_arguments)]
fn band(b: &mut Builder, st: &[Station], mat: Mat, lo: impl Fn(&Station) -> f32, hi: impl Fn(&Station) -> f32, up_lo: f32, up_hi: f32, color: impl Fn(&Station) -> Vec3) {
    b.set(mat);
    let base = b.base();
    for s in st {
        let n = s.normal();
        let (a, c) = (lo(s), hi(s));
        let col = color(s);
        b.vert_raw(s.at(a, up_lo), n, Vec2::new(a, s.s), col);
        b.vert_raw(s.at(c, up_hi), n, Vec2::new(c, s.s), col);
    }
    for k in 0..st.len() as u32 - 1 {
        let i = base + k * 2;
        // Skip degenerate stretches (a band of no width)
        let wa = (hi(&st[k as usize]) - lo(&st[k as usize])).abs();
        let wb = (hi(&st[k as usize + 1]) - lo(&st[k as usize + 1])).abs();
        if wa < 0.01 && wb < 0.01 {
            continue;
        }
        b.quad_idx(i, i + 2, i + 3, i + 1);
    }
}

pub fn build(track: &Track) -> TrackScene {
    let st = stations(track);
    let mut ground = Builder::new();
    let mut scen = Builder::new();
    let min_h = track.samples.iter().map(|s| s.height).fold(f64::INFINITY, f64::min) as f32;
    let terrain_y = min_h - 0.35;

    let asphalt = Mat::new(Kind::Asphalt, Vec3::ONE, 0.8, 0.0);
    let grass_band = Mat::new(Kind::Grass, Vec3::ONE, 0.9, 0.0);
    let gravel = Mat::new(Kind::Gravel, Vec3::ONE, 0.95, 0.0);
    let kerb = Mat::new(Kind::Kerb, srgb(0xc8202a), 0.55, 0.0);
    let tarmac = Mat::new(Kind::Tarmac, Vec3::ONE, 0.8, 0.0);

    // Road: colour carries the half width and the racing line for the shader
    band(&mut ground, &st, asphalt, |s| -s.half, |s| s.half, 0.0, 0.0, |s| Vec3::new(s.half, s.line, 0.0));
    // Kerbs, crowned: inner edge flush, the outer 4 cm up
    for side in [-1.0f32, 1.0] {
        let kw = move |s: &Station| if side < 0.0 { s.kerb_l } else { s.kerb_r };
        let kerb_c = srgb(0xc8202a);
        band(&mut ground, &st, kerb, move |s| side * s.half, move |s| side * (s.half + 0.55 * kw(s)), 0.0, 0.035, move |_| kerb_c);
        band(&mut ground, &st, kerb, move |s| side * (s.half + 0.55 * kw(s)), move |s| side * (s.half + kw(s)), 0.035, 0.0, move |_| kerb_c);
        // Run-off tarmac, painted in places
        band(&mut ground, &st, tarmac, move |s| side * (s.half + kw(s)), move |s| side * if side < 0.0 { s.run_l } else { s.run_r }, -0.005, -0.01, |s| {
            if s.turn != 0 && (s.s / 60.0) as i32 % 2 == 0 {
                srgb(0x3f5f7a)
            } else {
                srgb(0x7a7c80)
            }
        });
        band(&mut ground, &st, gravel, move |s| side * if side < 0.0 { s.run_l } else { s.run_r }, move |s| side * if side < 0.0 { s.grav_l } else { s.grav_r }, -0.01, -0.03, |_| Vec3::ONE);
        band(&mut ground, &st, grass_band, move |s| side * if side < 0.0 { s.grav_l } else { s.grav_r }, move |s| side * if side < 0.0 { s.wall_l } else { s.wall_r }, -0.03, -0.05, |_| Vec3::X);
        // Beyond the barrier, the verge falls away to the surrounding ground
        let field = Mat::new(Kind::Grass, Vec3::ONE, 0.9, 0.0);
        ground.set(field);
        let base = ground.base();
        for s in &st {
            let w = if side < 0.0 { s.wall_l } else { s.wall_r };
            let a = s.at(side * w, -0.05);
            let far = s.at(side * (w + 45.0), 0.0);
            let far = Vec3::new(far.x, terrain_y.max(far.y - 1.0).min(far.y), far.z);
            ground.vert_raw(a, Vec3::Y, Vec2::new(0.0, s.s), Vec3::ZERO);
            ground.vert_raw(far, Vec3::Y, Vec2::new(0.0, s.s), Vec3::ZERO);
            ground.vert_raw(Vec3::new(far.x, terrain_y, far.z), Vec3::Y, Vec2::new(0.0, s.s), Vec3::ZERO);
        }
        for k in 0..st.len() as u32 - 1 {
            let i = base + k * 3;
            ground.quad_idx(i, i + 3, i + 4, i + 1);
            ground.quad_idx(i + 1, i + 4, i + 5, i + 2);
        }
    }

    // The surrounding ground
    let c2 = (track.bounds_min + track.bounds_max) * 0.5;
    let half_ext = (track.bounds_max - track.bounds_min) * 0.5;
    let radius = half_ext.x.max(half_ext.y) as f32;
    let centre = Vec3::new(c2.x as f32, terrain_y, c2.y as f32);
    {
        ground.set(Mat::new(Kind::Grass, Vec3::ONE, 0.9, 0.0));
        let r = radius + 3500.0;
        let base = ground.base();
        for (x, z) in [(-r, -r), (r, -r), (r, r), (-r, r)] {
            ground.vert_raw(centre + Vec3::new(x, -0.02, z), Vec3::Y, Vec2::ZERO, Vec3::ZERO);
        }
        ground.quad_idx(base, base + 3, base + 2, base + 1);
    }

    // Start line (chequered) and the grid boxes
    paint_lines(&mut ground, track, &st);
    // Pit lane
    if let Some(pit) = track.pit {
        pit_lane(&mut ground, &mut scen, track, &pit);
    }

    barriers(&mut scen, &st);
    let (lamp, lamps) = gantry(&mut scen, &st);
    grandstand(&mut scen, &st, track);
    boards(&mut scen, track, &st);
    trees(&mut scen, track, &st);
    hills(&mut scen, centre, radius, terrain_y);

    TrackScene { ground: ground.finish(), scenery: scen.finish(), lamp, lamps, centre, radius }
}

/// The station nearest the distance `s`
fn station_at(st: &[Station], s: f32) -> Station {
    let len = st.last().map(|x| x.s).unwrap_or(1.0);
    let s = s.rem_euclid(len);
    let i = st.partition_point(|x| x.s < s).min(st.len() - 1);
    st[i]
}

fn paint_lines(b: &mut Builder, track: &Track, st: &[Station]) {
    let white = Mat::plain(0xe8e8e4, 0.55, 0.0);
    let black = Mat::plain(0x111111, 0.6, 0.0);
    let s0 = station_at(st, 0.0);
    // Chequered start/finish band, 1.2 m deep
    let sq = 0.4;
    let cols = (2.0 * s0.half / sq).floor() as i32;
    for row in 0..3 {
        for c in 0..cols {
            b.set(if (row + c) % 2 == 0 { white } else { black });
            let lat0 = -s0.half + c as f32 * sq;
            let f0 = row as f32 * sq - 0.6;
            let p = |lat: f32, f: f32| s0.at(lat, 0.012) + s0.fwd * f;
            b.quad(p(lat0, f0), p(lat0, f0 + sq), p(lat0 + sq, f0 + sq), p(lat0 + sq, f0));
        }
    }
    // Grid boxes: a line across in front of each slot, with short side legs
    b.set(white);
    for g in &track.grid {
        let s = station_at(st, g.s as f32 + 2.9);
        let lat = g.lateral as f32;
        let p = |l: f32, f: f32| s.at(l, 0.012) + s.fwd * f;
        b.quad(p(lat - 1.0, 0.0), p(lat - 1.0, 0.18), p(lat + 1.0, 0.18), p(lat + 1.0, 0.0));
        for side in [-1.0f32, 1.0] {
            let x = lat + side * 1.0;
            b.quad(p(x - 0.09, -1.1), p(x - 0.09, 0.0), p(x + 0.09, 0.0), p(x + 0.09, -1.1));
        }
    }
    // DRS activation lines
    let green = Mat::plain(0xd8f0d0, 0.55, 0.0);
    b.set(green);
    for z in &track.drs_zones {
        let s = station_at(st, z.start_s as f32);
        let p = |l: f32, f: f32| s.at(l, 0.012) + s.fwd * f;
        b.quad(p(-s.half, 0.0), p(-s.half, 0.25), p(s.half, 0.25), p(s.half, 0.0));
    }
}

fn barriers(b: &mut Builder, st: &[Station]) {
    let concrete = Mat::plain(0xb8b6b0, 0.85, 0.0);
    let post_mat = Mat::plain(0x3a3d42, 0.5, 0.7);
    for side in [-1.0f32, 1.0] {
        let wall = |s: &Station| side * if side < 0.0 { s.wall_l } else { s.wall_r };
        // Inner face (painted in blocks), top, outer face
        let base = b.base();
        b.set(concrete);
        for s in st {
            let w = wall(s);
            let inward = -s.right * side;
            let block = ((s.s / 6.0) as i32) % 2 == 0;
            let paint = if s.turn != 0 {
                if block { srgb(0xd02030) } else { srgb(0xf0f0ee) }
            } else if block {
                srgb(0x2850a0)
            } else {
                srgb(0xe8e8e4)
            };
            let foot = s.at(w, -0.05);
            let top = foot + Vec3::Y * 0.95;
            let back = s.right * side * 0.35;
            b.vert_raw(foot, inward, Vec2::new(0.0, s.s), paint);
            b.vert_raw(top, inward, Vec2::new(1.0, s.s), paint);
            b.vert_raw(top, Vec3::Y, Vec2::new(0.0, s.s), srgb(0xb8b6b0));
            b.vert_raw(top + back, Vec3::Y, Vec2::new(1.0, s.s), srgb(0xb8b6b0));
            b.vert_raw(top + back, -inward, Vec2::new(0.0, s.s), srgb(0x9a9890));
            b.vert_raw(foot + back, -inward, Vec2::new(1.0, s.s), srgb(0x9a9890));
        }
        for k in 0..st.len() as u32 - 1 {
            let i = base + k * 6;
            let j = i + 6;
            b.quad_idx(i, j, j + 1, i + 1);
            b.quad_idx(i + 2, j + 2, j + 3, i + 3);
            b.quad_idx(i + 4, j + 4, j + 5, i + 5);
        }
        // The catch fence: posts every ~10 m and three wires
        b.set(post_mat);
        let mut last = -100.0f32;
        let mut prev_top: Option<Vec3> = None;
        for s in st {
            if s.s - last < 10.0 {
                continue;
            }
            last = s.s;
            let foot = s.at(wall(s), 0.9) + s.right * side * 0.17;
            b.cuboid(foot + Vec3::Y * 1.6, Vec3::new(0.08, 3.2, 0.08));
            let top = foot + Vec3::Y * 3.2;
            if let Some(p) = prev_top {
                for h in [0.0f32, 1.1, 2.2] {
                    let a = p - Vec3::Y * h;
                    let c = top - Vec3::Y * h;
                    let d = c - a;
                    let len = d.length();
                    if len > 0.1 && len < 30.0 {
                        let dir = d / len;
                        let side_v = dir.cross(Vec3::Y).normalize_or_zero() * 0.012;
                        let up_v = Vec3::Y * 0.012;
                        b.quad(a - up_v, c - up_v, c + up_v, a + up_v);
                        b.quad(a - side_v, c - side_v, c + side_v, a + side_v);
                    }
                }
            }
            prev_top = Some(top);
        }
    }
}

/// The start gantry over the line: two pillars, a beam, the light panel facing the grid, and its five lamps
fn gantry(b: &mut Builder, st: &[Station]) -> (MeshData, Vec<Mat4>) {
    let s = station_at(st, 0.0);
    let frame = Mat::plain(0x2a2d33, 0.45, 0.6);
    b.set(frame);
    let h = 7.2;
    let span = s.half + 2.5;
    for side in [-1.0f32, 1.0] {
        let p = s.at(side * span, 0.0);
        b.cuboid(p + Vec3::Y * (h * 0.5), Vec3::new(0.5, h, 0.5));
    }
    // The beam across
    let l = s.at(-span, h);
    let r = s.at(span, h);
    let fwd = s.fwd;
    let up = Vec3::Y * 0.35;
    let depth = fwd * 0.35;
    b.quad(l - up - depth, r - up - depth, r + up - depth, l + up - depth);
    b.quad(r - up + depth, l - up + depth, l + up + depth, r + up + depth);
    b.quad(l + up - depth, r + up - depth, r + up + depth, l + up + depth);
    b.quad(l - up + depth, r - up + depth, r - up - depth, l - up - depth);
    // The panel facing the grid (towards -fwd)
    let centre = s.at(0.0, h - 1.0) - fwd * 0.4;
    let panel = Mat::plain(0x0c0d10, 0.6, 0.2);
    b.set(panel);
    let rt = s.right;
    let face = |x: f32, y: f32| centre + rt * x + Vec3::Y * y;
    b.quad(face(-2.2, -0.75), face(2.2, -0.75), face(2.2, 0.75), face(-2.2, 0.75));
    b.cuboid(centre + fwd * 0.12, Vec3::new(0.2, 1.5, 0.2).max(Vec3::splat(0.2)));

    // One lamp (two red lenses stacked) facing -Z in its own frame; placed five times across the panel
    let mut lb = Builder::new();
    lb.set(Mat::glow(0xff1a10, 9.0));
    for y in [-0.22f32, 0.22] {
        lb.with(Mat4::from_translation(Vec3::new(0.0, y, -0.02)) * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2), |lb| lb.cylinder(0.16, 0.16, 0.04, 16));
    }
    let lamp = lb.finish();
    let yaw = (-fwd.x).atan2(-fwd.z);
    let lamps = (0..5)
        .map(|k| {
            let x = (k as f32 - 2.0) * 0.82;
            let p = face(-x, 0.0) - fwd * 0.03;
            Mat4::from_translation(p) * Mat4::from_rotation_y(yaw + std::f32::consts::PI)
        })
        .collect();
    (lamp, lamps)
}

fn grandstand(b: &mut Builder, st: &[Station], track: &Track) {
    // On the side away from the pits
    let side = match track.pit {
        Some(p) => -p.side.signum() as f32,
        None => -1.0,
    };
    let len = track.length as f32;
    let picks: Vec<Station> = st.iter().filter(|s| {
        let d = (s.s + 140.0).rem_euclid(len);
        d < 300.0
    }).copied().collect();
    if picks.len() < 2 {
        return;
    }
    let rows = 12;
    for w in picks.windows(2) {
        let (a, c) = (w[0], w[1]);
        if (c.s - a.s).abs() > 20.0 {
            continue;
        }
        let wa = side * (if side < 0.0 { a.wall_l } else { a.wall_r }) + side * 6.0;
        let wc = side * (if side < 0.0 { c.wall_l } else { c.wall_r }) + side * 6.0;
        for r in 0..rows {
            let rr = r as f32;
            let step = |s: &Station, w: f32, k: f32| s.at(w + side * (rr + k) * 0.85, 0.0) + Vec3::Y * (1.2 + (rr + k.min(1.0)) * 0.48);
            // Riser (people) and tread
            b.set(Mat::new(Kind::Crowd, Vec3::ONE, 0.9, 0.0));
            let a0 = step(&a, wa, 0.0) - Vec3::Y * 0.48;
            let c0 = step(&c, wc, 0.0) - Vec3::Y * 0.48;
            let a1 = step(&a, wa, 0.0);
            let c1 = step(&c, wc, 0.0);
            b.quad(a0, c0, c1, a1);
            b.set(Mat::plain(0x6a6e76, 0.8, 0.0));
            let a2 = step(&a, wa, 1.0) - Vec3::Y * 0.48 + Vec3::Y * 0.48;
            let c2 = step(&c, wc, 1.0) - Vec3::Y * 0.48 + Vec3::Y * 0.48;
            let a2 = Vec3::new(a2.x, a1.y, a2.z);
            let c2 = Vec3::new(c2.x, c1.y, c2.z);
            b.quad(a1, c1, c2, a2);
        }
        // Back wall and roof
        let top = 1.2 + rows as f32 * 0.48;
        let ba = a.at(wa + side * rows as f32 * 0.85, 0.0);
        let bc = c.at(wc + side * rows as f32 * 0.85, 0.0);
        b.set(Mat::plain(0x8c9098, 0.7, 0.1));
        b.quad(bc, ba, ba + Vec3::Y * (top + 3.5), bc + Vec3::Y * (top + 3.5));
        b.set(Mat::plain(0xe6e8ec, 0.5, 0.3));
        let fa = a.at(wa - side * 0.5, 0.0) + Vec3::Y * (top + 2.8);
        let fc = c.at(wc - side * 0.5, 0.0) + Vec3::Y * (top + 2.8);
        b.quad(fa, fc, bc + Vec3::Y * (top + 3.5), ba + Vec3::Y * (top + 3.5));
        b.quad(ba + Vec3::Y * (top + 3.45), bc + Vec3::Y * (top + 3.45), fc - Vec3::Y * 0.05, fa - Vec3::Y * 0.05);
        // Front base
        b.set(Mat::plain(0x2a2d33, 0.7, 0.0));
        let ga = a.at(wa, 0.0);
        let gc = c.at(wc, 0.0);
        b.quad(ga, gc, gc + Vec3::Y * 0.72, ga + Vec3::Y * 0.72);
    }
    // Roof pillars
    b.set(Mat::plain(0x9aa0a8, 0.4, 0.6));
    let mut last = -100.0;
    for s in &picks {
        if s.s - last < 25.0 && s.s > last {
            continue;
        }
        last = s.s;
        let w = side * (if side < 0.0 { s.wall_l } else { s.wall_r }) + side * 5.6;
        let top = 1.2 + rows as f32 * 0.48 + 2.8;
        let p = s.at(w, 0.0);
        b.cuboid(p + Vec3::Y * (top * 0.5), Vec3::new(0.25, top, 0.25));
    }
}

fn pit_lane(ground: &mut Builder, scen: &mut Builder, track: &Track, pit: &librecorsa_core::track::PitLane) {
    let len = track.ahead(pit.entry_s, pit.exit_s) as f32;
    let steps = (len / 4.0).ceil().max(2.0) as usize;
    let mut pts = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let s = pit.entry_s + len as f64 * k as f64 / steps as f64;
        let p = track.point_at(s);
        let f = k as f32 / steps as f32;
        let ramp = (f / 0.12).min(1.0).min((1.0 - f) / 0.12).clamp(0.0, 1.0);
        let half = 0.5 * p.width as f32;
        let c = ((half + 4.0) * pit.side.signum() as f32) + (pit.offset_m as f32 - (half + 4.0) * pit.side.signum() as f32) * ramp;
        let right = Vec3::new(p.right.x as f32, 0.0, p.right.y as f32);
        let base = Vec3::new(p.pos.x as f32, p.height as f32, p.pos.y as f32);
        pts.push((base, right, c, ramp, s as f32));
    }
    ground.set(Mat::new(Kind::Tarmac, srgb(0x6c6e72), 0.8, 0.0));
    let bi = ground.base();
    for &(base, right, c, _, s) in &pts {
        ground.vert_raw(base + right * (c - 4.0) + Vec3::Y * 0.012, Vec3::Y, Vec2::new(c - 4.0, s), srgb(0x6c6e72));
        ground.vert_raw(base + right * (c + 4.0) + Vec3::Y * 0.012, Vec3::Y, Vec2::new(c + 4.0, s), srgb(0x6c6e72));
    }
    for k in 0..steps as u32 {
        let i = bi + k * 2;
        ground.quad_idx(i, i + 2, i + 3, i + 1);
    }
    // Garages behind the lane where it runs at its full offset
    let sd = pit.side.signum() as f32;
    let garage_wall = Mat::plain(0xd8dade, 0.6, 0.1);
    for w in pts.windows(2) {
        let (a, c) = (w[0], w[1]);
        if a.3 < 0.99 || c.3 < 0.99 {
            continue;
        }
        let back_a = a.0 + a.1 * (a.2 + sd * 6.0);
        let back_c = c.0 + c.1 * (c.2 + sd * 6.0);
        let far_a = back_a + a.1 * sd * 14.0;
        let far_c = back_c + c.1 * sd * 14.0;
        let h = 9.0;
        // Front: a dark opening band under a white fascia
        scen.set(Mat::plain(0x15171b, 0.4, 0.2));
        scen.quad(back_a, back_c, back_c + Vec3::Y * 4.2, back_a + Vec3::Y * 4.2);
        scen.set(garage_wall);
        scen.quad(back_a + Vec3::Y * 4.2, back_c + Vec3::Y * 4.2, back_c + Vec3::Y * h, back_a + Vec3::Y * h);
        scen.set(Mat::new(Kind::Glass, Vec3::ZERO, 0.05, 0.0));
        scen.quad(back_a + Vec3::Y * 5.4 - a.1 * sd * 0.02, back_c + Vec3::Y * 5.4 - c.1 * sd * 0.02, back_c + Vec3::Y * 7.8 - c.1 * sd * 0.02, back_a + Vec3::Y * 7.8 - a.1 * sd * 0.02);
        scen.set(garage_wall);
        scen.quad(back_a + Vec3::Y * h, back_c + Vec3::Y * h, far_c + Vec3::Y * h, far_a + Vec3::Y * h);
        scen.quad(far_c, far_a, far_a + Vec3::Y * h, far_c + Vec3::Y * h);
        // The pit wall between the road and the lane
        let wall_a = a.0 + a.1 * (a.2 - sd * 4.6);
        let wall_c = c.0 + c.1 * (c.2 - sd * 4.6);
        scen.set(Mat::plain(0xc8c8c4, 0.8, 0.0));
        scen.quad(wall_a, wall_c, wall_c + Vec3::Y * 1.1, wall_a + Vec3::Y * 1.1);
        scen.quad(wall_c + Vec3::Y * 1.1, wall_a + Vec3::Y * 1.1, wall_a + Vec3::Y * 1.1 + a.1 * sd * 0.4, wall_c + Vec3::Y * 1.1 + c.1 * sd * 0.4);
    }
}

/// Braking boards (300, 200, 100 m) on the outside before the bigger turns
fn boards(b: &mut Builder, track: &Track, st: &[Station]) {
    for turn in &track.turns {
        if turn.apex_kmh > 210.0 || turn.apex_kmh <= 0.0 {
            continue;
        }
        // Outside of the turn: left of a right-hander
        let side = if turn.right_hander { -1.0f32 } else { 1.0 };
        let entry = turn.s as f32 - (turn.radius_m as f32 * (turn.angle_deg.abs() as f32).to_radians() * 0.5).min(80.0);
        for (k, dist) in [(3, 300.0f32), (2, 200.0), (1, 100.0)] {
            let s = station_at(st, entry - dist);
            let w = side * (if side < 0.0 { s.wall_l } else { s.wall_r }) - side * 0.6;
            let foot = s.at(w, 0.0);
            b.set(Mat::plain(0x30333a, 0.5, 0.5));
            b.cuboid(foot + Vec3::Y * 0.9, Vec3::new(0.1, 1.8, 0.1));
            // The board faces the oncoming cars (-fwd)
            let rt = s.right;
            let c = foot + Vec3::Y * 2.3 - s.fwd * 0.06;
            b.set(Mat::plain(0xf2f2f0, 0.6, 0.0));
            let p = |x: f32, y: f32| c + rt * x + Vec3::Y * y;
            b.quad(p(-0.55, -0.75), p(0.55, -0.75), p(0.55, 0.75), p(-0.55, 0.75));
            b.quad(p(0.55, -0.75) + s.fwd * 0.05, p(-0.55, -0.75) + s.fwd * 0.05, p(-0.55, 0.75) + s.fwd * 0.05, p(0.55, 0.75) + s.fwd * 0.05);
            b.set(Mat::plain(0x101010, 0.6, 0.0));
            let face = c - s.fwd * 0.005;
            // Seen from the road, the board's right is the track's right
            digits::draw_number(b, &k.to_string(), face, rt, Vec3::Y, 0.95, 0.09);
        }
    }
}

fn trees(b: &mut Builder, track: &Track, st: &[Station]) {
    // A coarse grid of the centreline, to keep trees off the circuit wherever it runs
    let cell = 40.0f32;
    let mut grid: std::collections::HashMap<(i32, i32), Vec<(Vec2, f32)>> = std::collections::HashMap::new();
    for s in st.iter().step_by(2) {
        let p = Vec2::new(s.pos.x, s.pos.z);
        let reach = s.wall_l.max(s.wall_r);
        grid.entry(((p.x / cell).floor() as i32, (p.y / cell).floor() as i32)).or_default().push((p, reach));
    }
    let clear = |p: Vec2, margin: f32| -> bool {
        let cx = (p.x / cell).floor() as i32;
        let cy = (p.y / cell).floor() as i32;
        for dx in -3..=3 {
            for dy in -3..=3 {
                if let Some(v) = grid.get(&(cx + dx, cy + dy)) {
                    for (q, reach) in v {
                        if q.distance(p) < reach + margin {
                            return false;
                        }
                    }
                }
            }
        }
        true
    };
    let mut rng = Rng(0x9e3779b9 ^ track.length as u32);
    let greens = [0x2f4a22u32, 0x3a5528, 0x29401f, 0x445e2c, 0x35502a];
    let mut count = 0;
    for s in st.iter().step_by(6) {
        for side in [-1.0f32, 1.0] {
            if rng.next() < 0.35 {
                continue;
            }
            let w = if side < 0.0 { s.wall_l } else { s.wall_r };
            for _ in 0..2 {
                let off = w + rng.range(12.0, 90.0);
                let along = rng.range(-12.0, 12.0);
                let p = s.at(side * off, 0.0) + s.fwd * along;
                let p2 = Vec2::new(p.x, p.z);
                if !clear(p2, 9.0) {
                    continue;
                }
                let h = rng.range(7.0, 15.0);
                let foot = Vec3::new(p.x, p.y - 0.6, p.z);
                b.set(Mat::plain(0x4a3626, 0.9, 0.0));
                b.with(Mat4::from_translation(foot + Vec3::Y * (h * 0.2)), |b| b.cylinder(0.28, 0.2, h * 0.4, 6));
                let leaf = Mat::new(Kind::Leaves, srgb(greens[(rng.next() * 5.0) as usize % 5]), 0.8, 0.0);
                b.set(leaf);
                if rng.next() < 0.5 {
                    // A conifer: stacked cones
                    for k in 0..3 {
                        let kk = k as f32;
                        let r = h * (0.28 - 0.06 * kk);
                        let y = h * (0.35 + 0.2 * kk);
                        b.with(Mat4::from_translation(foot + Vec3::Y * y), |b| b.cylinder(r, 0.05, h * 0.42, 7));
                    }
                } else {
                    // A broadleaf: a few blobs
                    for _ in 0..3 {
                        let o = Vec3::new(rng.range(-1.5, 1.5), h * rng.range(0.55, 0.8), rng.range(-1.5, 1.5));
                        let r = h * rng.range(0.18, 0.26);
                        b.ellipsoid(foot + o, Vec3::new(r, r * 0.85, r), 7, 5);
                    }
                }
                count += 1;
            }
        }
        if count > 1400 {
            break;
        }
    }
}

/// A ring of low hills far around the circuit, so the horizon is not a flat line
fn hills(b: &mut Builder, centre: Vec3, radius: f32, ground_y: f32) {
    let segs = 96;
    let r0 = radius + 1400.0;
    let r1 = radius + 2600.0;
    let mut rng = Rng(12345);
    let heights: Vec<f32> = (0..segs).map(|_| rng.range(40.0, 170.0)).collect();
    // Smooth the heights round the ring
    let h: Vec<f32> = (0..segs).map(|i| (heights[(i + segs - 1) % segs] + 2.0 * heights[i] + heights[(i + 1) % segs]) * 0.25).collect();
    b.set(Mat::new(Kind::Leaves, srgb(0x2a3a26), 0.9, 0.0));
    let base = b.base();
    for i in 0..=segs {
        let a = i as f32 / segs as f32 * std::f32::consts::TAU;
        let d = Vec3::new(a.cos(), 0.0, a.sin());
        let hh = h[i % segs];
        let n = (Vec3::Y * 2.0 - d).normalize();
        b.vert_raw(centre + d * r0 + Vec3::Y * (ground_y - centre.y), n, Vec2::ZERO, srgb(0x2a3a26));
        b.vert_raw(centre + d * (r0 + (r1 - r0) * 0.55) + Vec3::Y * (ground_y - centre.y + hh), n, Vec2::ZERO, srgb(0x2e3f2a));
        b.vert_raw(centre + d * r1 + Vec3::Y * (ground_y - centre.y + hh * 0.6), Vec3::Y, Vec2::ZERO, srgb(0x34452e));
    }
    for i in 0..segs as u32 {
        let k = base + i * 3;
        b.quad_idx(k, k + 1, k + 4, k + 3);
        b.quad_idx(k + 1, k + 2, k + 5, k + 4);
    }
}
