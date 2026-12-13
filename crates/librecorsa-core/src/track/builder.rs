//! Circuits built from code (`scripts/tracks/build-test-pad.ts`).
//!
//! A blueprint is a list of straights and constant-radius turns with cosine-bell curvature ramps at entry and exit, so
//! heading and curvature are C1-continuous. It is integrated with RK4 in 0.1 m steps. Two straights of different
//! headings are left open and solved exactly so the loop closes on itself (the Test Pad solves its main and west
//! straights the same way), then the whole lap is scaled to its target length and resampled every 5 m from the
//! start/finish line. Kerbs, run-off, gravel, barriers, sectors, the grid, a DRS zone, a pit lane and the racing line
//! follow from the geometry.
//!
//! The Test Pad is the game's own CC0 dev circuit, generated exactly as its script does. The other three layouts are
//! original to this port.

use super::{line, DrsZone, GridSlot, PitLane, Sector, Track, TrackSample, Turn};
use crate::math::{wrap_s, Vec2, DEG2RAD};

#[derive(Debug, Clone)]
pub enum Segment {
    Straight { len: f64, label: &'static str, solve: bool },
    Turn { number: u32, name: &'static str, complex: &'static str, radius: f64, angle_deg: f64, ramp: f64, sector: u8 },
}

fn st(len: f64, label: &'static str) -> Segment {
    Segment::Straight { len, label, solve: false }
}
fn solve(label: &'static str) -> Segment {
    Segment::Straight { len: 0.0, label, solve: true }
}
fn turn(number: u32, name: &'static str, complex: &'static str, radius: f64, angle_deg: f64, ramp: f64, sector: u8) -> Segment {
    Segment::Turn { number, name, complex, radius, angle_deg, ramp, sector }
}

/// A circuit described in code
#[derive(Debug, Clone)]
pub struct Blueprint {
    pub id: &'static str,
    pub name: &'static str,
    pub layout: &'static str,
    pub country: &'static str,
    pub city: &'static str,
    pub description: &'static str,
    pub target_length: f64,
    pub width: f64,
    /// Where s = 0 sits, metres after the blueprint's start (the start of its first straight)
    pub start_offset: f64,
    /// Sector boundaries: a straight with this label starts sector 2 / sector 3
    pub sector2_label: &'static str,
    pub sector3_label: &'static str,
    pub segments: Vec<Segment>,
}

/// The ids of the built-in circuits, in menu order
pub const BUILT_IN: &[&str] = &["test_pad", "kidogo_lakeside", "volt_club", "highland_sprint"];

pub fn blueprint(id: &str) -> Option<Blueprint> {
    Some(match id {
        "test_pad" => Blueprint {
            id: "test_pad",
            name: "Test Pad",
            layout: "Proving ground",
            country: "LibreCorsa",
            city: "Proving Ground",
            description: "Flat 1.80 km synthetic circuit generated from code: 502 m main straight, medium sweeper, hairpin, S-chicane and fast kink.",
            target_length: 1800.0,
            width: 14.0,
            start_offset: 225.0,
            sector2_label: "back_approach",
            sector3_label: "west_straight",
            segments: vec![
                solve("main_straight"),
                turn(1, "Turn 1 - East Sweeper", "East Sweeper", 75.0, 90.0, 22.0, 1),
                st(215.0, "east_link"),
                turn(2, "Turn 2 - South Hairpin", "South Hairpin", 22.0, 145.0, 14.0, 1),
                st(70.0, "hairpin_exit"),
                turn(3, "Turn 3 - Chicane Entry", "Infield Chicane", 36.0, -65.0, 12.0, 2),
                st(18.0, "chicane_link"),
                turn(4, "Turn 4 - Chicane Exit", "Infield Chicane", 36.0, 35.0, 10.0, 2),
                st(75.0, "back_approach"),
                turn(5, "Turn 5 - Fast Kink", "Fast Kink", 165.0, -25.0, 24.0, 2),
                st(215.0, "back_straight"),
                turn(6, "Turn 6 - West Sweeper", "West Sweeper", 56.0, 90.0, 20.0, 3),
                solve("west_straight"),
                turn(7, "Turn 7 - Final Corner", "Final Corner", 44.0, 90.0, 18.0, 3),
            ],
        },
        "kidogo_lakeside" => Blueprint {
            id: "kidogo_lakeside",
            name: "Kidogo Lakeside",
            layout: "Full circuit",
            country: "LibreCorsa",
            city: "Lakeside",
            description: "Anticlockwise 4.3 km parkland circuit: a long pit straight into a tight left, a lakeside hairpin and a fast sweeping final sector.",
            target_length: 4300.0,
            width: 13.0,
            start_offset: 260.0,
            sector2_label: "lake_straight",
            sector3_label: "park_straight",
            segments: vec![
                solve("main_straight"),
                turn(1, "Turn 1 - Lagoon", "Lagoon", 55.0, -95.0, 16.0, 1),
                st(140.0, "lagoon_exit"),
                turn(2, "Turn 2 - Reed Kink", "Reed Kink", 140.0, 35.0, 22.0, 1),
                st(120.0, "reed_link"),
                turn(3, "Turn 3 - Lakeside Hairpin", "Lakeside Hairpin", 35.0, -120.0, 14.0, 1),
                st(300.0, "lake_straight"),
                turn(4, "Turn 4 - Boathouse", "Boathouse", 80.0, 60.0, 20.0, 2),
                st(150.0, "boathouse_exit"),
                turn(5, "Turn 5 - Fisher's Left", "Fisher's", 50.0, -90.0, 16.0, 2),
                turn(6, "Turn 6 - Long Bend", "Long Bend", 200.0, -30.0, 24.0, 2),
                solve("park_straight"),
                turn(7, "Turn 7 - Acacia", "Acacia", 60.0, -60.0, 18.0, 3),
                st(90.0, "acacia_link"),
                turn(8, "Turn 8 - Pit Bend", "Pit Bend", 70.0, -60.0, 18.0, 3),
            ],
        },
        "volt_club" => Blueprint {
            id: "volt_club",
            name: "Volt Club Ring",
            layout: "Club circuit",
            country: "LibreCorsa",
            city: "Volt Park",
            description: "Clockwise 2.6 km club circuit: a short sprint into a 90 degree right, an esses, a slow hairpin and a flowing final complex.",
            target_length: 2600.0,
            width: 12.0,
            start_offset: 215.0,
            sector2_label: "hairpin_approach",
            sector3_label: "back_straight",
            segments: vec![
                solve("main_straight"),
                turn(1, "Turn 1 - Volt", "Volt", 40.0, 90.0, 12.0, 1),
                st(120.0, "volt_exit"),
                turn(2, "Turn 2 - Esses Left", "Esses", 90.0, -45.0, 16.0, 1),
                turn(3, "Turn 3 - Esses Right", "Esses", 90.0, 45.0, 16.0, 1),
                solve("hairpin_approach"),
                turn(4, "Turn 4 - Club Hairpin", "Club Hairpin", 50.0, 180.0, 16.0, 2),
                st(200.0, "back_straight"),
                turn(5, "Turn 5 - Kink", "Kink", 70.0, -90.0, 18.0, 3),
                st(200.0, "kink_exit"),
                turn(6, "Turn 6 - Carousel", "Carousel", 55.0, 135.0, 18.0, 3),
                st(80.0, "carousel_exit"),
                turn(7, "Turn 7 - Last", "Last", 60.0, 45.0, 16.0, 3),
            ],
        },
        "highland_sprint" => Blueprint {
            id: "highland_sprint",
            name: "Highland Sprint",
            layout: "Grand Prix",
            country: "LibreCorsa",
            city: "Highlands",
            description: "Clockwise 5.2 km fast circuit: sweeping high-speed bends, a long back straight, a slow chicane and a quick final pair.",
            target_length: 5200.0,
            width: 14.0,
            start_offset: 300.0,
            sector2_label: "ridge_straight",
            sector3_label: "valley_straight",
            segments: vec![
                solve("main_straight"),
                turn(1, "Turn 1 - Summit", "Summit", 70.0, 80.0, 20.0, 1),
                st(250.0, "summit_exit"),
                turn(2, "Turn 2 - Heather", "Heather", 180.0, -40.0, 26.0, 1),
                turn(3, "Turn 3 - Cairn", "Cairn", 120.0, 60.0, 24.0, 1),
                st(400.0, "ridge_straight"),
                turn(4, "Turn 4 - Glen", "Glen", 45.0, 110.0, 16.0, 2),
                st(160.0, "glen_exit"),
                turn(5, "Turn 5 - Bothy Chicane", "Bothy Chicane", 35.0, -70.0, 12.0, 2),
                turn(6, "Turn 6 - Bothy Exit", "Bothy Chicane", 35.0, 70.0, 12.0, 2),
                solve("valley_straight"),
                turn(7, "Turn 7 - Loch", "Loch", 250.0, 30.0, 30.0, 3),
                turn(8, "Turn 8 - Stag", "Stag", 60.0, 75.0, 18.0, 3),
                st(200.0, "stag_exit"),
                turn(9, "Turn 9 - Home", "Home", 90.0, 45.0, 20.0, 3),
            ],
        },
        _ => return None,
    })
}

#[derive(Debug, Clone, Copy)]
struct TracePoint {
    s: f64,
    p: Vec2,
    theta: f64,
    k: f64,
    turn: u32,
    sector: u8,
}

struct TurnSpan {
    number: u32,
    name: &'static str,
    complex: &'static str,
    radius: f64,
    angle_deg: f64,
    sector: u8,
    start_s: f64,
    end_s: f64,
}

struct Integrated {
    pts: Vec<TracePoint>,
    turns: Vec<TurnSpan>,
    total: f64,
    end: Vec2,
    straights: Vec<(f64, f64, &'static str)>,
}

/// Integrates a blueprint (the Test Pad script's `integrateBlueprint`), with `solved` lengths for the open straights
fn integrate(bp: &Blueprint, solved: [f64; 2]) -> Result<Integrated, String> {
    let step_target = 0.1;
    let mut s = 0.0;
    let mut p = Vec2::ZERO;
    let mut theta: f64 = 0.0;
    let mut sector = 1u8;
    let mut pts = vec![TracePoint { s: 0.0, p, theta, k: 0.0, turn: 0, sector }];
    let mut turns = vec![];
    let mut straights = vec![];
    let mut solve_i = 0;
    for seg in &bp.segments {
        match seg {
            Segment::Straight { len, label, solve } => {
                let len = if *solve {
                    let l = solved[solve_i];
                    solve_i += 1;
                    l
                } else {
                    *len
                };
                if *label == bp.sector2_label {
                    sector = 2;
                }
                if *label == bp.sector3_label {
                    sector = 3;
                }
                straights.push((s, len, *label));
                if len <= 0.0 {
                    continue;
                }
                let n = ((len / step_target).round() as usize).max(1);
                let ds = len / n as f64;
                let d = Vec2::from_angle(theta);
                for _ in 0..n {
                    s += ds;
                    p += d * ds;
                    pts.push(TracePoint { s, p, theta, k: 0.0, turn: 0, sector });
                }
            }
            Segment::Turn { number, name, complex, radius, angle_deg, ramp, sector: tsec } => {
                sector = sector.max(*tsec).min(3);
                let sign = angle_deg.signum();
                let total_angle = angle_deg.abs() * DEG2RAD;
                let k_max = 1.0 / radius;
                let core = total_angle / k_max - ramp;
                if core < 0.0 {
                    return Err(format!("{}: turn {number} ramp exceeds its arc", bp.id));
                }
                let seg_len = core + 2.0 * ramp;
                let start_s = s;
                let n = ((seg_len / step_target).round() as usize).max(4);
                let ds = seg_len / n as f64;
                let k_at = |u: f64| -> f64 {
                    if u <= 0.0 || u >= seg_len {
                        0.0
                    } else if u < *ramp {
                        sign * k_max * 0.5 * (1.0 - (std::f64::consts::PI * u / ramp).cos())
                    } else if u > seg_len - ramp {
                        sign * k_max * 0.5 * (1.0 - (std::f64::consts::PI * (seg_len - u) / ramp).cos())
                    } else {
                        sign * k_max
                    }
                };
                let theta0 = theta;
                for i in 0..n {
                    let u0 = i as f64 * ds;
                    let k0 = k_at(u0);
                    let km = k_at(u0 + 0.5 * ds);
                    let k1 = k_at(u0 + ds);
                    // RK4 on (x', z', θ') = (cos θ, sin θ, k(u))
                    let th1 = theta;
                    let th2 = theta + 0.5 * ds * k0;
                    let th3 = theta + 0.5 * ds * km;
                    let th4 = theta + ds * km;
                    p.x += ds / 6.0 * (th1.cos() + 2.0 * th2.cos() + 2.0 * th3.cos() + th4.cos());
                    p.y += ds / 6.0 * (th1.sin() + 2.0 * th2.sin() + 2.0 * th3.sin() + th4.sin());
                    theta += ds / 6.0 * (k0 + 4.0 * km + k1);
                    s += ds;
                    pts.push(TracePoint { s, p, theta, k: k1, turn: *number, sector: *tsec });
                }
                // Lock the exact heading after the turn so integration drift cannot accumulate
                theta = theta0 + sign * total_angle;
                turns.push(TurnSpan {
                    number: *number,
                    name,
                    complex,
                    radius: *radius,
                    angle_deg: *angle_deg,
                    sector: *tsec,
                    start_s,
                    end_s: s,
                });
            }
        }
    }
    Ok(Integrated { pts, turns, total: s, end: p, straights })
}

/// Headings of the two open straights
fn solve_headings(bp: &Blueprint) -> Result<[f64; 2], String> {
    let mut theta = 0.0;
    let mut out = vec![];
    for seg in &bp.segments {
        match seg {
            Segment::Straight { solve: true, .. } => out.push(theta),
            Segment::Turn { angle_deg, .. } => theta += angle_deg * DEG2RAD,
            _ => {}
        }
    }
    if out.len() != 2 {
        return Err(format!("{}: a blueprint needs exactly two open straights", bp.id));
    }
    if ((theta.abs() - std::f64::consts::TAU).abs()) > 1e-6 {
        return Err(format!("{}: turns sum to {:.1} deg, not ±360", bp.id, theta / DEG2RAD));
    }
    Ok([out[0], out[1]])
}

/// Builds a circuit from its blueprint id
pub fn build(id: &str) -> Result<Track, String> {
    let bp = blueprint(id).ok_or_else(|| format!("no built-in circuit '{id}'"))?;
    build_blueprint(&bp)
}

pub fn build_blueprint(bp: &Blueprint) -> Result<Track, String> {
    const SPACING: f64 = 5.0;
    // Solve the two open straights for exact closure: L1·d1 + L2·d2 = −end
    let [h1, h2] = solve_headings(bp)?;
    let probe = integrate(bp, [0.0, 0.0])?;
    let d1 = Vec2::from_angle(h1);
    let d2 = Vec2::from_angle(h2);
    let det = d1.cross(d2);
    if det.abs() < 1e-6 {
        return Err(format!("{}: the open straights are parallel", bp.id));
    }
    let rhs = -probe.end;
    let l1 = rhs.cross(d2) / det;
    let l2 = d1.cross(rhs) / det;
    if l1 < 120.0 || l2 < 30.0 {
        return Err(format!("{}: invalid solved straights {l1:.1} / {l2:.1}", bp.id));
    }
    let closed = integrate(bp, [l1, l2])?;
    let err = closed.end.length();
    if err > 1e-3 {
        return Err(format!("{}: loop did not close ({err} m)", bp.id));
    }
    let scale = bp.target_length / closed.total;
    let length = bp.target_length;
    let n = (length / SPACING).round() as usize;
    let spacing = length / n as f64;

    let sample_raw = |raw_s: f64| -> TracePoint {
        let w = wrap_s(raw_s, closed.total);
        let pts = &closed.pts;
        let (mut lo, mut hi) = (0usize, pts.len() - 1);
        while hi - lo > 1 {
            let mid = (lo + hi) >> 1;
            if pts[mid].s <= w {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let a = pts[lo];
        let b = pts[hi];
        let t = ((w - a.s) / (b.s - a.s).max(1e-9)).clamp(0.0, 1.0);
        TracePoint {
            s: w,
            p: a.p.lerp(b.p, t),
            theta: a.theta + (b.theta - a.theta) * t,
            k: a.k + (b.k - a.k) * t,
            turn: if t < 0.5 { a.turn } else { b.turn },
            sector: if t < 0.5 { a.sector } else { b.sector },
        }
    };

    let start_raw = bp.start_offset / scale;
    let origin = sample_raw(start_raw).p;
    let half = bp.width * 0.5;
    let mut samples = Vec::with_capacity(n);
    for i in 0..n {
        let sm = i as f64 * spacing;
        let pt = sample_raw(start_raw + sm / scale);
        let tangent = Vec2::from_angle(pt.theta);
        let k = pt.k / scale;
        let kabs = k.abs();
        let right_turn = k > 0.0;
        // Kerbs where the corner is tighter than 220 m, both sides; gravel on the outside of anything under 130 m
        let kerb = kabs > 1.0 / 220.0;
        let gravel_out = if kabs > 1.0 / 130.0 { 14.0 } else { 0.0 };
        let (runoff_l, runoff_r, gravel_l, gravel_r) = if gravel_out > 0.0 {
            if right_turn {
                (4.0, 8.0, gravel_out, 0.0)
            } else {
                (8.0, 4.0, 0.0, gravel_out)
            }
        } else {
            (10.0, 10.0, 0.0, 0.0)
        };
        samples.push(TrackSample {
            s: sm,
            pos: (pt.p - origin) * scale,
            height: 0.0,
            tangent,
            right: tangent.right(),
            width: bp.width,
            curvature: k,
            bank_rad: 0.0,
            grip: 1.0,
            racing_line: 0.0,
            line_curvature: 0.0,
            file_target_kmh: 0.0,
            sector: pt.sector,
            turn: pt.turn,
            kerb_left: kerb,
            kerb_right: kerb,
            runoff_left: runoff_l,
            runoff_right: runoff_r,
            gravel_left: gravel_l,
            gravel_right: gravel_r,
            wall_left: half + runoff_l + gravel_l + 4.0,
            wall_right: half + runoff_r + gravel_r + 4.0,
            drs: false,
        });
    }
    // Smooth the barrier lines so they do not step where gravel starts
    for side in 0..2 {
        let w: Vec<f64> = samples.iter().map(|s| if side == 0 { s.wall_left } else { s.wall_right }).collect();
        let mut out = w.clone();
        for i in 0..n {
            let mut m: f64 = 0.0;
            for k in 0..9 {
                m = m.max(w[(i + n + k - 4) % n]);
            }
            out[i] = m;
        }
        let out = super::smooth_periodic(&out, 6);
        for (i, smp) in samples.iter_mut().enumerate() {
            if side == 0 {
                smp.wall_left = out[i];
            } else {
                smp.wall_right = out[i];
            }
        }
    }

    let wrap_scaled = |raw: f64| wrap_s(raw * scale - bp.start_offset, length);
    let turns: Vec<Turn> = closed
        .turns
        .iter()
        .map(|t| {
            let apex = wrap_scaled(0.5 * (t.start_s + t.end_s));
            Turn {
                number: t.number,
                name: t.name.to_string(),
                complex_name: t.complex.to_string(),
                sector: t.sector,
                apex_kmh: 0.0,
                gear: 0,
                right_hander: t.angle_deg > 0.0,
                radius_m: t.radius * scale,
                angle_deg: t.angle_deg,
                s: apex,
                description: format!(
                    "{}-hander, {:.0} deg at R={:.0} m.",
                    if t.angle_deg > 0.0 { "Right" } else { "Left" },
                    t.angle_deg.abs(),
                    t.radius * scale
                ),
            }
        })
        .collect();

    // Sectors from the labelled straights
    let find = |label: &str| closed.straights.iter().find(|x| x.2 == label).map(|x| wrap_scaled(x.0));
    let s2 = find(bp.sector2_label).unwrap_or(length / 3.0);
    let s3 = find(bp.sector3_label).unwrap_or(2.0 * length / 3.0);
    let sectors = vec![
        Sector { id: 1, start_s: 0.0, end_s: s2 },
        Sector { id: 2, start_s: s2, end_s: s3 },
        Sector { id: 3, start_s: s3, end_s: length },
    ];

    // DRS: the main straight, from 60 m past its start to 110 m before its end; detection 260 m before activation
    let main = closed.straights[0];
    let main_start = wrap_scaled(main.0);
    let main_end = wrap_scaled(main.0 + main.1);
    let drs_start = wrap_s(main_start + 60.0, length);
    let drs_end = wrap_s(main_end - 110.0, length);
    let drs_zones = vec![DrsZone { detection_s: wrap_s(drs_start - 260.0, length), start_s: drs_start, end_s: drs_end }];

    // Pit lane on the outside of the loop along the main straight
    let clockwise = closed.turns.iter().map(|t| t.angle_deg).sum::<f64>() > 0.0;
    let side = if clockwise { -1.0 } else { 1.0 };
    let pit = PitLane {
        entry_s: wrap_s(main_start + 40.0, length),
        exit_s: wrap_s(main_end - 120.0, length),
        box_s: wrap_s(70.0, length),
        side,
        offset_m: side * (half + 12.0),
        limit_kmh: 80.0,
    };
    for smp in samples.iter_mut() {
        if super::in_window(smp.s, pit.entry_s, pit.exit_s) {
            let need = half + 18.0;
            if side < 0.0 {
                smp.wall_left = smp.wall_left.max(need);
                smp.runoff_left = smp.runoff_left.max(8.0);
            } else {
                smp.wall_right = smp.wall_right.max(need);
                smp.runoff_right = smp.runoff_right.max(8.0);
            }
        }
    }

    let grid: Vec<GridSlot> = super::default_grid(length, 24);
    let mut track = Track {
        id: bp.id.to_string(),
        name: bp.name.to_string(),
        layout: bp.layout.to_string(),
        short_name: bp.name.to_string(),
        country: bp.country.to_string(),
        city: bp.city.to_string(),
        description: bp.description.to_string(),
        author: "LibreCorsa (generated from code)".to_string(),
        length,
        direction: if clockwise { super::Direction::Clockwise } else { super::Direction::Anticlockwise },
        spacing,
        samples,
        turns,
        sectors,
        drs_zones,
        grid,
        pit: Some(pit),
        surfaces: super::SurfaceGrip::default(),
        bounds_min: Vec2::ZERO,
        bounds_max: Vec2::ZERO,
    };
    track.finish();
    line::optimise_racing_line(&mut track, 1.15);
    Ok(track)
}

/// Smallest distance between stretches of the lap at least `min_apart_m` apart along it (a layout check)
pub fn min_clearance(track: &Track, min_apart_m: f64) -> f64 {
    let n = track.samples.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        for j in (i + 1)..n {
            let along = ((j - i) as f64 * track.spacing).min(track.length - (j - i) as f64 * track.spacing);
            if along < min_apart_m {
                continue;
            }
            best = best.min(track.samples[i].pos.distance(track.samples[j].pos));
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_builtin_closes_and_clears_itself() {
        for id in BUILT_IN {
            let t = build(id).unwrap_or_else(|e| panic!("{e}"));
            assert!((t.length - blueprint(id).unwrap().target_length).abs() < 1e-6);
            let total: f64 = t.samples.iter().map(|s| s.curvature * t.spacing).sum();
            assert!((total.abs() - std::f64::consts::TAU).abs() < 0.1, "{id}: turning {total}");
            // No two stretches of road (or their barriers) overlap
            let gap = min_clearance(&t, 150.0);
            let need = t.samples.iter().map(|s| s.wall_left.max(s.wall_right)).fold(0.0, f64::max);
            assert!(gap > need * 1.3, "{id}: stretches {gap:.1} m apart, barriers need {need:.1}");
            assert_eq!(t.turns.len(), blueprint(id).unwrap().segments.iter().filter(|s| matches!(s, Segment::Turn { .. })).count());
            assert!(t.sectors[0].end_s > 0.0 && t.sectors[1].end_s > t.sectors[1].start_s);
        }
    }

    #[test]
    fn test_pad_matches_its_json() {
        let built = build("test_pad").unwrap();
        let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../test-content/tracks/test_pad/track_data.json")).unwrap();
        let json = super::super::from_json_str("test_pad", &text).unwrap();
        assert_eq!(built.samples.len(), json.samples.len());
        for i in (0..built.samples.len()).step_by(7) {
            let d = built.samples[i].pos.distance(json.samples[i].pos);
            assert!(d < 0.05, "sample {i} off by {d} m");
        }
    }
}
