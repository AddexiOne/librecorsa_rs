//! The top-down world view: the circuit's surfaces built once into world-space bands, then culled, projected and
//! painted every frame with the cars, the ghost, skid marks and on-track labels. Also the minimap and the circuit
//! thumbnails used by the menus.

use crate::theme::*;
use gpui::*;
use librecorsa_core::math::Vec2;
use librecorsa_core::track::{Track, KERB_WIDTH_M};
use std::f64::consts::FRAC_PI_2;

const CHUNK: usize = 8;

// Surface colours (dark, desaturated, so the cars and the HUD carry the colour)
const GRASS: u32 = 0x0D1611;
const GRASS_LINE: u32 = 0x132018;
const GRAVEL: u32 = 0x2B2721;
const RUNOFF: u32 = 0x1A1D24;
const ROAD: u32 = 0x2A2E37;
const PIT: u32 = 0x20232B;

/// One sample's band edges in world space
#[derive(Clone, Copy, Default)]
struct Edges {
    road_l: Vec2,
    road_r: Vec2,
    kerb_l: Vec2,
    kerb_r: Vec2,
    run_l: Vec2,
    run_r: Vec2,
    grav_l: Vec2,
    grav_r: Vec2,
    wall_l: Vec2,
    wall_r: Vec2,
    line: Vec2,
    centre: Vec2,
}

/// A circuit prepared for drawing
pub struct TrackGeo {
    edges: Vec<Edges>,
    kerb_l: Vec<bool>,
    kerb_r: Vec<bool>,
    drs: Vec<bool>,
    s: Vec<f64>,
    chunk_min: Vec<Vec2>,
    chunk_max: Vec<Vec2>,
    /// Sector start distances (for the boundary marks)
    sector_s: Vec<f64>,
    pit: Option<(Vec<Vec2>, Vec<Vec2>)>,
    pub bounds_min: Vec2,
    pub bounds_max: Vec2,
    pub start: (Vec2, Vec2, Vec2),
    /// Sector of every sample, for the minimap colouring
    sector: Vec<u8>,
}

impl TrackGeo {
    pub fn new(track: &Track) -> Self {
        let n = track.samples.len();
        let mut edges = Vec::with_capacity(n);
        for (i, smp) in track.samples.iter().enumerate() {
            // Average the curvature a little: the inner band edges are clamped short of the centre of the turn so they
            // never fold over themselves in hairpins
            let k: f64 = (0..7).map(|j| track.samples[(i + n + j - 3) % n].curvature).sum::<f64>() / 7.0;
            let limit = |d: f64, right_side: bool| -> f64 {
                let inner = (k > 0.0) == right_side && k.abs() > 1e-4;
                if inner {
                    d.min(0.92 / k.abs())
                } else {
                    d
                }
            };
            let half = 0.5 * smp.width;
            let at = |lat: f64| smp.pos + smp.right * lat;
            let kl = if smp.kerb_left { KERB_WIDTH_M } else { 0.0 };
            let kr = if smp.kerb_right { KERB_WIDTH_M } else { 0.0 };
            let run_l = half + smp.runoff_left.max(kl);
            let run_r = half + smp.runoff_right.max(kr);
            let grav_l = run_l + smp.gravel_left;
            let grav_r = run_r + smp.gravel_right;
            edges.push(Edges {
                road_l: at(-limit(half, false)),
                road_r: at(limit(half, true)),
                kerb_l: at(-limit(half + KERB_WIDTH_M, false)),
                kerb_r: at(limit(half + KERB_WIDTH_M, true)),
                run_l: at(-limit(run_l, false)),
                run_r: at(limit(run_r, true)),
                grav_l: at(-limit(grav_l, false)),
                grav_r: at(limit(grav_r, true)),
                wall_l: at(-limit(smp.wall_left, false)),
                wall_r: at(limit(smp.wall_right, true)),
                line: at(smp.racing_line),
                centre: smp.pos,
            });
        }
        let chunks = n.div_ceil(CHUNK);
        let mut chunk_min = vec![Vec2::new(f64::INFINITY, f64::INFINITY); chunks];
        let mut chunk_max = vec![Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY); chunks];
        for c in 0..chunks {
            for i in c * CHUNK..=((c + 1) * CHUNK).min(n) {
                let e = &edges[i % n];
                for p in [e.grav_l, e.grav_r, e.wall_l, e.wall_r] {
                    chunk_min[c] = Vec2::new(chunk_min[c].x.min(p.x), chunk_min[c].y.min(p.y));
                    chunk_max[c] = Vec2::new(chunk_max[c].x.max(p.x), chunk_max[c].y.max(p.y));
                }
            }
        }
        let pit = track.pit.as_ref().map(|pit| {
            let mut a = Vec::new();
            let mut b = Vec::new();
            let mut s = pit.entry_s;
            let len = track.ahead(pit.entry_s, pit.exit_s);
            let steps = (len / 4.0).ceil().max(2.0) as usize;
            for k in 0..=steps {
                let p = track.point_at(s);
                // Ease in and out of the pit lane's offset
                let f = (k as f64 / steps as f64).min(1.0);
                let ramp = (f / 0.12).min(1.0).min((1.0 - f) / 0.12).clamp(0.0, 1.0);
                let half = 0.5 * p.width;
                let centre = lerp_f((half + 4.0) * pit.side.signum(), pit.offset_m, ramp);
                a.push(p.at_lateral(centre - 4.0));
                b.push(p.at_lateral(centre + 4.0));
                s += len / steps as f64;
            }
            (a, b)
        });
        let s0 = &track.samples[0];
        let start = (s0.pos + s0.right * (-0.5 * s0.width), s0.pos + s0.right * (0.5 * s0.width), s0.tangent);
        TrackGeo {
            kerb_l: track.samples.iter().map(|s| s.kerb_left).collect(),
            kerb_r: track.samples.iter().map(|s| s.kerb_right).collect(),
            drs: track.samples.iter().map(|s| s.drs).collect(),
            s: track.samples.iter().map(|s| s.s).collect(),
            sector: track.samples.iter().map(|s| s.sector).collect(),
            sector_s: track.sectors.iter().skip(1).map(|s| s.start_s).collect(),
            edges,
            chunk_min,
            chunk_max,
            pit,
            bounds_min: track.bounds_min,
            bounds_max: track.bounds_max,
            start,
        }
    }

    fn n(&self) -> usize {
        self.edges.len()
    }

    /// Index of the sample nearest `s`
    fn index_at(&self, s: f64) -> usize {
        let i = self.s.partition_point(|&x| x < s);
        i.min(self.n() - 1)
    }
}

fn lerp_f(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

/// A view onto the world: screen-up is the `up` heading, `scale` pixels per metre
#[derive(Clone, Copy)]
pub struct Cam {
    pub center: Vec2,
    pub up: f64,
    pub scale: f64,
    pub origin: Point<Pixels>,
}

impl Cam {
    /// North-up (world +y down the screen)
    pub fn fixed(center: Vec2, scale: f64, origin: Point<Pixels>) -> Self {
        Cam { center, up: -FRAC_PI_2, scale, origin }
    }

    pub fn to_screen(self, p: Vec2) -> Point<Pixels> {
        let d = p - self.center;
        let f = Vec2::from_angle(self.up);
        let r = f.right();
        point(self.origin.x + px((d.dot(r) * self.scale) as f32), self.origin.y - px((d.dot(f) * self.scale) as f32))
    }

    fn view_box(&self, bounds: Bounds<Pixels>) -> (Vec2, Vec2) {
        let w = f64::from(f32::from(bounds.size.width));
        let h = f64::from(f32::from(bounds.size.height));
        let r = 0.5 * w.hypot(h) / self.scale + 10.0;
        (self.center - Vec2::new(r, r), self.center + Vec2::new(r, r))
    }
}

/// A car to draw
#[derive(Clone)]
pub struct CarDraw {
    pub pos: Vec2,
    pub heading: f64,
    pub length: f64,
    pub width: f64,
    pub wheelbase: f64,
    pub front_weight: f64,
    pub open_wheel: bool,
    pub body: u32,
    pub accent: u32,
    pub detail: u32,
    pub steer: f64,
    pub brake: f64,
    pub code: String,
    pub is_player: bool,
    pub label: bool,
    pub overtake: bool,
}

/// Everything the world painter needs for one frame
pub struct Scene {
    pub cam: Cam,
    pub cars: Vec<CarDraw>,
    pub ghost: Option<CarDraw>,
    pub skids: Vec<(Vec2, Vec2)>,
    pub racing_line: bool,
    pub grid: bool,
}

fn fill_path(points: &mut PathBuilder, poly: &[Point<Pixels>]) {
    if poly.len() < 3 {
        return;
    }
    points.move_to(poly[0]);
    for p in &poly[1..] {
        points.line_to(*p);
    }
    points.close();
}

fn non_zero() -> PathBuilder {
    PathBuilder::fill().with_style(PathStyle::Fill(FillOptions { fill_rule: FillRule::NonZero }))
}

fn stroke(width: f32) -> PathBuilder {
    PathBuilder::stroke(px(width)).with_style(PathStyle::Stroke(StrokeOptions {
        line_width: width,
        line_join: LineJoin::Round,
        line_cap: LineCap::Round,
        ..Default::default()
    }))
}

fn paint(window: &mut Window, b: PathBuilder, color: impl Into<Background>) {
    if let Ok(path) = b.build() {
        window.paint_path(path, color);
    }
}

/// Paints the circuit and everything on it
pub fn paint_world(bounds: Bounds<Pixels>, geo: &TrackGeo, scene: &Scene, window: &mut Window, cx: &mut App) {
    let cam = scene.cam;
    window.paint_quad(fill(bounds, hex(GRASS)));
    let (vmin, vmax) = cam.view_box(bounds);
    let n = geo.n();

    // Mown-grass stripes: a faint world grid so speed reads off the background as well as the road
    if scene.grid {
        let step = 25.0;
        let mut g = stroke(1.0);
        let x0 = (vmin.x / step).floor() as i64;
        let x1 = (vmax.x / step).ceil() as i64;
        let y0 = (vmin.y / step).floor() as i64;
        let y1 = (vmax.y / step).ceil() as i64;
        if (x1 - x0) < 400 && (y1 - y0) < 400 {
            for x in x0..=x1 {
                g.move_to(cam.to_screen(Vec2::new(x as f64 * step, vmin.y)));
                g.line_to(cam.to_screen(Vec2::new(x as f64 * step, vmax.y)));
            }
            for y in y0..=y1 {
                g.move_to(cam.to_screen(Vec2::new(vmin.x, y as f64 * step)));
                g.line_to(cam.to_screen(Vec2::new(vmax.x, y as f64 * step)));
            }
            paint(window, g, hex(GRASS_LINE));
        }
    }

    let visible: Vec<usize> = (0..geo.chunk_min.len())
        .filter(|&c| {
            let a = geo.chunk_min[c];
            let b = geo.chunk_max[c];
            a.x <= vmax.x && b.x >= vmin.x && a.y <= vmax.y && b.y >= vmin.y
        })
        .collect();
    let range = |c: usize| (c * CHUNK)..=((c + 1) * CHUNK).min(n);

    // A band between two edges, as one polygon per chunk
    let band = |pick: &dyn Fn(&Edges) -> (Vec2, Vec2)| -> PathBuilder {
        let mut b = non_zero();
        let mut poly = Vec::with_capacity(2 * CHUNK + 2);
        for &c in &visible {
            poly.clear();
            for i in range(c) {
                poly.push(cam.to_screen(pick(&geo.edges[i % n]).0));
            }
            for i in range(c).rev() {
                poly.push(cam.to_screen(pick(&geo.edges[i % n]).1));
            }
            fill_path(&mut b, &poly);
        }
        b
    };
    paint(window, band(&|e| (e.grav_l, e.grav_r)), hex(GRAVEL));
    paint(window, band(&|e| (e.run_l, e.run_r)), hex(RUNOFF));

    // Pit lane
    if let Some((a, b)) = &geo.pit {
        let mut p = non_zero();
        let mut poly: Vec<Point<Pixels>> = a.iter().map(|q| cam.to_screen(*q)).collect();
        poly.extend(b.iter().rev().map(|q| cam.to_screen(*q)));
        fill_path(&mut p, &poly);
        paint(window, p, hex(PIT));
        let mut l = stroke((0.25 * cam.scale).max(1.0) as f32).dash_array(&[px((2.0 * cam.scale) as f32), px((2.0 * cam.scale) as f32)]);
        for (k, q) in a.iter().enumerate() {
            let s = cam.to_screen(*q);
            if k == 0 {
                l.move_to(s)
            } else {
                l.line_to(s)
            }
        }
        paint(window, l, hexa(AMBER, 0.55));
    }

    // Kerbs: alternating crimson and chalk stripes
    let mut red = non_zero();
    let mut white_k = non_zero();
    for &c in &visible {
        for i in (c * CHUNK)..((c + 1) * CHUNK).min(n) {
            let j = (i + 1) % n;
            let (a, b) = (&geo.edges[i], &geo.edges[j]);
            if !geo.kerb_l[i] && !geo.kerb_r[i] {
                continue;
            }
            // Stripes of about 2 m whatever the sample spacing
            let len = a.centre.distance(b.centre);
            let parts = (len / 2.0).round().max(1.0) as usize;
            for k in 0..parts {
                let (f0, f1) = (k as f64 / parts as f64, (k + 1) as f64 / parts as f64);
                let stripe = ((geo.s[i] / 2.0).round() as i64 + k as i64) % 2 == 0;
                let target = if stripe { &mut red } else { &mut white_k };
                if geo.kerb_l[i] {
                    fill_path(target, &[cam.to_screen(a.road_l.lerp(b.road_l, f0)), cam.to_screen(a.road_l.lerp(b.road_l, f1)), cam.to_screen(a.kerb_l.lerp(b.kerb_l, f1)), cam.to_screen(a.kerb_l.lerp(b.kerb_l, f0))]);
                }
                if geo.kerb_r[i] {
                    fill_path(target, &[cam.to_screen(a.road_r.lerp(b.road_r, f0)), cam.to_screen(a.road_r.lerp(b.road_r, f1)), cam.to_screen(a.kerb_r.lerp(b.kerb_r, f1)), cam.to_screen(a.kerb_r.lerp(b.kerb_r, f0))]);
                }
            }
        }
    }
    paint(window, red, hex(0xC8222F));
    paint(window, white_k, hex(0xD9DCE3));

    paint(window, band(&|e| (e.road_l, e.road_r)), hex(ROAD));

    // Edge lines, and the DRS / overtake zones as cyan dashes just inside the left edge
    let lw = (0.15 * cam.scale).max(1.0) as f32;
    let mut edge = stroke(lw);
    let mut drs = stroke((0.3 * cam.scale).max(1.5) as f32);
    for &c in &visible {
        let r = range(c);
        let (s, e) = (*r.start(), *r.end());
        for side in 0..2 {
            for i in s..=e {
                let ed = &geo.edges[i % n];
                let p = cam.to_screen(if side == 0 { ed.road_l } else { ed.road_r });
                if i == s {
                    edge.move_to(p)
                } else {
                    edge.line_to(p)
                }
            }
        }
        for i in s..e {
            if geo.drs[i % n] && (i / 2) % 2 == 0 {
                let a = &geo.edges[i % n];
                let b = &geo.edges[(i + 1) % n];
                drs.move_to(cam.to_screen(a.road_l.lerp(a.road_r, 0.06)));
                drs.line_to(cam.to_screen(b.road_l.lerp(b.road_r, 0.06)));
            }
        }
    }
    paint(window, edge, whitea(0.72));
    paint(window, drs, hexa(CYAN, 0.75));

    // Racing line
    if scene.racing_line {
        let mut line = stroke((0.35 * cam.scale).max(1.5) as f32);
        for &c in &visible {
            let r = range(c);
            for i in r.clone() {
                let p = cam.to_screen(geo.edges[i % n].line);
                if i == *r.start() {
                    line.move_to(p)
                } else {
                    line.line_to(p)
                }
            }
        }
        paint(window, line, hexa(VOLT, 0.38));
    }

    // Start / finish chequers and sector marks
    {
        let (l, r, t) = geo.start;
        let cells = 10;
        let depth = 1.0;
        let mut dark = non_zero();
        let mut light = non_zero();
        for row in 0..2 {
            for k in 0..cells {
                let a = l.lerp(r, k as f64 / cells as f64) + t * (row as f64 * depth);
                let b = l.lerp(r, (k + 1) as f64 / cells as f64) + t * (row as f64 * depth);
                let poly = [cam.to_screen(a), cam.to_screen(b), cam.to_screen(b + t * depth), cam.to_screen(a + t * depth)];
                if (k + row) % 2 == 0 {
                    fill_path(&mut dark, &poly)
                } else {
                    fill_path(&mut light, &poly)
                }
            }
        }
        paint(window, dark, hex(0x0A0B0F));
        paint(window, light, hex(CHALK));
        let mut sec = stroke((0.4 * cam.scale).max(1.5) as f32);
        for &s in &geo.sector_s {
            let e = &geo.edges[geo.index_at(s)];
            sec.move_to(cam.to_screen(e.road_l));
            sec.line_to(cam.to_screen(e.road_r));
        }
        paint(window, sec, hexa(PURPLE, 0.7));
    }

    // Skid marks
    if !scene.skids.is_empty() {
        let mut sk = stroke((0.32 * cam.scale).max(1.0) as f32);
        for (a, b) in &scene.skids {
            if a.x < vmin.x || a.x > vmax.x || a.y < vmin.y || a.y > vmax.y {
                continue;
            }
            sk.move_to(cam.to_screen(*a));
            sk.line_to(cam.to_screen(*b));
        }
        paint(window, sk, hexa(0x050505, 0.55));
    }

    // Barriers
    let mut wall = stroke((0.5 * cam.scale).max(1.5) as f32);
    for &c in &visible {
        let r = range(c);
        for side in 0..2 {
            for i in r.clone() {
                let ed = &geo.edges[i % n];
                let p = cam.to_screen(if side == 0 { ed.wall_l } else { ed.wall_r });
                if i == *r.start() {
                    wall.move_to(p)
                } else {
                    wall.line_to(p)
                }
            }
        }
    }
    paint(window, wall, hex(0x5E667A));

    if let Some(g) = &scene.ghost {
        paint_car(g, &cam, true, window);
    }
    for car in &scene.cars {
        if car.pos.x < vmin.x || car.pos.x > vmax.x || car.pos.y < vmin.y || car.pos.y > vmax.y {
            continue;
        }
        paint_car(car, &cam, false, window);
    }
    for car in &scene.cars {
        if car.label && car.pos.x > vmin.x && car.pos.x < vmax.x && car.pos.y > vmin.y && car.pos.y < vmax.y {
            let p = cam.to_screen(car.pos);
            let off = (car.length * 0.5 * cam.scale) as f32 + 10.0;
            let col = if car.is_player { VOLT } else { car.body };
            text(window, cx, &car.code, point(p.x + px(off * 0.6), p.y - px(off)), 10.0, hexa(col, 0.95), FontWeight::BOLD, MONO);
        }
    }
}

/// Draws one car in its livery (open-wheelers with exposed wheels and wings, closed cars as a body with glass)
fn paint_car(car: &CarDraw, cam: &Cam, ghost: bool, window: &mut Window) {
    let f = Vec2::from_angle(car.heading);
    let r = f.right();
    let w = |x: f64, y: f64| cam.to_screen(car.pos + f * x + r * y);
    let poly = |pts: &[(f64, f64)]| -> Vec<Point<Pixels>> { pts.iter().map(|&(x, y)| w(x, y)).collect() };
    let l = car.length * 0.5;
    let hw = car.width * 0.5;
    let a = car.wheelbase * (1.0 - car.front_weight);
    let b = car.wheelbase * car.front_weight;

    if ghost {
        let mut p = stroke(1.5);
        let pts = poly(&[(l, -hw * 0.8), (l, hw * 0.8), (-l, hw), (-l, -hw)]);
        p.move_to(pts[0]);
        for q in &pts[1..] {
            p.line_to(*q);
        }
        p.close();
        paint(window, p, hexa(PURPLE, 0.85));
        let mut fl = non_zero();
        fill_path(&mut fl, &pts);
        paint(window, fl, hexa(PURPLE, 0.18));
        return;
    }

    // Shadow
    let mut sh = non_zero();
    fill_path(&mut sh, &poly(&[(l + 0.15, -hw - 0.1), (l + 0.15, hw + 0.25), (-l - 0.1, hw + 0.25), (-l - 0.1, -hw - 0.1)]));
    paint(window, sh, hexa(0, 0.35));

    let tyre = hex(0x0B0C10);
    let wheel = |x: f64, y: f64, steer: f64, tw: f64, tl: f64| -> Vec<Point<Pixels>> {
        let (s, c) = steer.sin_cos();
        [(tl, -tw), (tl, tw), (-tl, tw), (-tl, -tw)]
            .iter()
            .map(|&(dx, dy)| w(x + dx * c - dy * s, y + dx * s + dy * c))
            .collect()
    };
    if car.open_wheel {
        let mut wh = non_zero();
        let wy = hw - 0.2;
        for (x, steer) in [(a, car.steer), (-b, 0.0)] {
            for side in [-1.0, 1.0] {
                fill_path(&mut wh, &wheel(x, side * wy, steer, 0.2, 0.36));
            }
        }
        paint(window, wh, tyre);
        // Floor and sidepods
        let mut body = non_zero();
        fill_path(
            &mut body,
            &poly(&[
                (l - 0.05, 0.0),
                (l - 0.35, 0.13),
                (a - 0.3, 0.24),
                (0.6, 0.32),
                (0.25, hw - 0.3),
                (-1.4, hw - 0.36),
                (-b + 0.35, 0.42),
                (-l + 0.45, 0.32),
                (-l + 0.45, -0.32),
                (-b + 0.35, -0.42),
                (-1.4, -hw + 0.36),
                (0.25, -hw + 0.3),
                (0.6, -0.32),
                (a - 0.3, -0.24),
                (l - 0.35, -0.13),
            ]),
        );
        paint(window, body, hex(car.body));
        // Front and rear wings in the accent colour
        let mut wings = non_zero();
        fill_path(&mut wings, &poly(&[(l, -hw * 0.95), (l, hw * 0.95), (l - 0.32, hw * 0.95), (l - 0.32, -hw * 0.95)]));
        fill_path(&mut wings, &poly(&[(-l + 0.42, -hw * 0.5), (-l + 0.42, hw * 0.5), (-l, hw * 0.5), (-l, -hw * 0.5)]));
        paint(window, wings, hex(car.accent));
        // Cockpit and helmet
        let mut cockpit = non_zero();
        fill_path(&mut cockpit, &poly(&[(0.35, -0.2), (0.35, 0.2), (-0.55, 0.22), (-0.55, -0.22)]));
        paint(window, cockpit, hex(0x050608));
        let c = w(-0.15, 0.0);
        let hr = (0.15 * cam.scale) as f32;
        window.paint_quad(fill(Bounds::new(point(c.x - px(hr), c.y - px(hr)), size(px(2.0 * hr), px(2.0 * hr))), hex(car.detail)).corner_radii(px(hr)));
        if car.overtake {
            let mut o = non_zero();
            fill_path(&mut o, &poly(&[(-l + 0.05, -hw * 0.5), (-l + 0.05, hw * 0.5), (-l - 0.1, hw * 0.5), (-l - 0.1, -hw * 0.5)]));
            paint(window, o, hex(CYAN));
        }
    } else {
        let mut wh = non_zero();
        let wy = hw - 0.18;
        for (x, steer) in [(a, car.steer), (-b, 0.0)] {
            for side in [-1.0, 1.0] {
                fill_path(&mut wh, &wheel(x, side * wy, steer, 0.17, 0.34));
            }
        }
        paint(window, wh, tyre);
        let ch = 0.35;
        let mut body = non_zero();
        fill_path(
            &mut body,
            &poly(&[
                (l, -hw + ch),
                (l, hw - ch),
                (l - ch, hw - 0.02),
                (-l + ch * 0.6, hw),
                (-l, hw - ch * 0.6),
                (-l, -hw + ch * 0.6),
                (-l + ch * 0.6, -hw),
                (l - ch, -hw + 0.02),
            ]),
        );
        paint(window, body, hex(car.body));
        // Racing stripes
        let mut stripe = non_zero();
        fill_path(&mut stripe, &poly(&[(l, -0.28), (l, -0.1), (-l, -0.1), (-l, -0.28)]));
        fill_path(&mut stripe, &poly(&[(l, 0.1), (l, 0.28), (-l, 0.28), (-l, 0.1)]));
        paint(window, stripe, hex(car.accent));
        // Glass
        let mut glass = non_zero();
        fill_path(&mut glass, &poly(&[(l * 0.42, -hw + 0.28), (l * 0.42, hw - 0.28), (l * 0.12, hw - 0.18), (l * 0.12, -hw + 0.18)]));
        fill_path(&mut glass, &poly(&[(-l * 0.45, -hw + 0.3), (-l * 0.45, hw - 0.3), (-l * 0.62, hw - 0.35), (-l * 0.62, -hw + 0.35)]));
        paint(window, glass, hexa(0x0A1018, 0.92));
        let mut roof = non_zero();
        fill_path(&mut roof, &poly(&[(l * 0.12, -hw + 0.25), (l * 0.12, hw - 0.25), (-l * 0.45, hw - 0.28), (-l * 0.45, -hw + 0.28)]));
        paint(window, roof, hex(car.detail));
    }
    // Brake lights
    if car.brake > 0.05 {
        let mut bl = non_zero();
        let y = if car.open_wheel { 0.1 } else { hw - 0.3 };
        let sz = if car.open_wheel { 0.08 } else { 0.22 };
        fill_path(&mut bl, &poly(&[(-l + 0.06, -y - sz), (-l + 0.06, -y + sz), (-l - 0.04, -y + sz), (-l - 0.04, -y - sz)]));
        if !car.open_wheel {
            fill_path(&mut bl, &poly(&[(-l + 0.06, y - sz), (-l + 0.06, y + sz), (-l - 0.04, y + sz), (-l - 0.04, y - sz)]));
        }
        paint(window, bl, hexa(CRIMSON, (0.5 + 0.5 * car.brake) as f32));
    }
    if car.is_player {
        let mut o = stroke(1.5);
        let pts = poly(&[(l + 0.3, 0.0), (l - 0.4, hw + 0.35), (-l - 0.3, hw + 0.35), (-l - 0.3, -hw - 0.35), (l - 0.4, -hw - 0.35)]);
        o.move_to(pts[0]);
        for q in &pts[1..] {
            o.line_to(*q);
        }
        o.close();
        paint(window, o, hexa(VOLT, 0.8));
    }
}

/// Paints a line of text on a canvas
#[allow(clippy::too_many_arguments)]
pub fn text(window: &mut Window, cx: &mut App, s: &str, at: Point<Pixels>, size_px: f32, color: Hsla, weight: FontWeight, family: &'static str) {
    if s.is_empty() {
        return;
    }
    let run = TextRun {
        len: s.len(),
        font: Font { weight, ..font(family) },
        color,
        background_color: None,
        underline: None,
        strikethrough: None,
    };
    let line = window.text_system().shape_line(SharedString::from(s.to_string()), px(size_px), &[run], None);
    let _ = line.paint(at, px(size_px * 1.25), TextAlign::Left, None, window, cx);
}

/// A dot on the minimap
#[derive(Clone, Copy)]
pub struct MapDot {
    pub pos: Vec2,
    pub color: u32,
    pub player: bool,
}

/// The whole circuit fitted into `bounds`, north up, sectors tinted, with car dots
pub fn paint_map(bounds: Bounds<Pixels>, geo: &TrackGeo, dots: &[MapDot], sectors: bool, line_px: f32, window: &mut Window) {
    let w = f64::from(f32::from(bounds.size.width));
    let h = f64::from(f32::from(bounds.size.height));
    let span = geo.bounds_max - geo.bounds_min;
    let pad = 10.0;
    let scale = ((w - 2.0 * pad) / span.x.max(1.0)).min((h - 2.0 * pad) / span.y.max(1.0));
    let mid = geo.bounds_min.lerp(geo.bounds_max, 0.5);
    let cam = Cam::fixed(mid, scale, point(bounds.origin.x + bounds.size.width * 0.5, bounds.origin.y + bounds.size.height * 0.5));
    let n = geo.n();
    let step = (n / 600).max(1);
    let mut under = stroke(line_px + 3.0);
    for i in (0..=n).step_by(step) {
        let p = cam.to_screen(geo.edges[i % n].centre);
        if i == 0 {
            under.move_to(p)
        } else {
            under.line_to(p)
        }
    }
    under.close();
    paint(window, under, hexa(0x000000, 0.6));
    if sectors {
        let cols = [CHALK, FOG, SLATE];
        for sec in 0..3u8 {
            let mut p = stroke(line_px);
            let mut started = false;
            for i in (0..=n).step_by(step) {
                let j = i % n;
                if geo.sector[j] % 3 == sec {
                    let q = cam.to_screen(geo.edges[j].centre);
                    if started {
                        p.line_to(q)
                    } else {
                        p.move_to(q);
                        started = true;
                    }
                } else {
                    started = false;
                }
            }
            paint(window, p, hexa(cols[sec as usize], 0.85));
        }
    } else {
        let mut p = stroke(line_px);
        for i in (0..=n).step_by(step) {
            let q = cam.to_screen(geo.edges[i % n].centre);
            if i == 0 {
                p.move_to(q)
            } else {
                p.line_to(q)
            }
        }
        p.close();
        paint(window, p, hexa(FOG, 0.9));
    }
    // Start line tick
    let (l, r, _) = geo.start;
    let c = l.lerp(r, 0.5);
    let d = (r - l).normalized() * (6.0 / scale);
    let mut st = stroke(2.5);
    st.move_to(cam.to_screen(c - d));
    st.line_to(cam.to_screen(c + d));
    paint(window, st, hex(VOLT));
    for d in dots.iter().filter(|d| !d.player).chain(dots.iter().filter(|d| d.player)) {
        let p = cam.to_screen(d.pos);
        let rad = if d.player { 5.5 } else { 3.8 };
        if d.player {
            let rr = rad + 2.0;
            window.paint_quad(fill(Bounds::new(point(p.x - px(rr), p.y - px(rr)), size(px(2.0 * rr), px(2.0 * rr))), hex(VOID)).corner_radii(px(rr)));
        }
        window.paint_quad(fill(Bounds::new(point(p.x - px(rad), p.y - px(rad)), size(px(2.0 * rad), px(2.0 * rad))), hex(d.color)).corner_radii(px(rad)));
    }
}
