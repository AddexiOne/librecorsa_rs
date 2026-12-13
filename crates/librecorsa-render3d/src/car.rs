//! Procedural car models, after the web game's car-builder-2026.ts for the open-wheeler (its lofted monocoque and
//! sidepods, halo, 2026 wings, steering wheel with its screen and shift lights, rounded tyres) and parametric bodies
//! for the closed cars (GT3, prototype, classic, road).
//!
//! Chassis axes as the game's: +X left, +Y up, +Z forward, tyres on y = 0; the origin is the car's centre of mass
//! on the ground.

use crate::digits;
use crate::mesh::{euler, srgb, Builder, Kind, Mat, MeshData};
use glam::{Mat4, Vec2, Vec3};

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Style {
    OpenWheel,
    Gt,
    Prototype,
    Classic,
    Road,
}

/// What a car looks like: everything its meshes are built from
#[derive(Clone, Debug, PartialEq)]
pub struct CarLook {
    pub style: Style,
    pub length: f32,
    pub width: f32,
    pub wheelbase: f32,
    pub front_weight: f32,
    pub livery: [u32; 3],
    pub number: u32,
    pub front_radius: f32,
    pub rear_radius: f32,
    pub front_tyre_width: f32,
    pub rear_tyre_width: f32,
    /// The tyre compound's colour, for the sidewall band
    pub compound: u32,
}

impl CarLook {
    pub fn key(&self) -> String {
        format!(
            "{:?}|{:.3}|{:.3}|{:.3}|{:.3}|{:?}|{}|{:.3}|{:.3}|{:x}",
            self.style, self.length, self.width, self.wheelbase, self.front_weight, self.livery, self.number, self.front_radius, self.rear_radius, self.compound
        )
    }
    /// Distance from the centre of mass forward to the front axle
    pub fn a(&self) -> f32 {
        self.wheelbase * (1.0 - self.front_weight)
    }
}

/// A camera fixed to the car
#[derive(Clone, Copy, Debug)]
pub struct Mount {
    pub pos: Vec3,
    pub pitch_deg: f32,
    pub fov_deg: f32,
}

pub struct CarModel {
    pub body: MeshData,
    /// The windows, left out when the camera is inside
    pub glass: MeshData,
    pub driver: MeshData,
    pub wheel_front: MeshData,
    pub wheel_rear: MeshData,
    pub steering: MeshData,
    /// The steering wheel's pivot and tilt, in chassis space; it turns about its own Z
    pub steering_pivot: Mat4,
    /// Its screen centre and size in the wheel's frame, and the shift lights' row
    pub screen: (Vec3, Vec2),
    pub leds: (Vec3, f32, usize),
    /// Brake / rain lights, drawn brighter under braking
    pub brake_lights: MeshData,
    /// The rear wing's flap and its hinge (opens with DRS / X-mode)
    pub flap: MeshData,
    pub flap_pivot: Mat4,
    pub cockpit: Mount,
    pub tcam: Mount,
    pub chase_height: f32,
    /// The driver's shoulders (for the arms) and the grips' positions in the wheel's frame
    pub shoulders: [Vec3; 2],
    pub grips: [Vec3; 2],
    pub suit: u32,
}

pub fn build(look: &CarLook) -> CarModel {
    match look.style {
        Style::OpenWheel => open_wheeler(look),
        _ => closed(look),
    }
}

/// The game's procedural-car transform: its F1 model is built for a 2.9 m wheelbase, 1.42 m from the origin to
/// the front axle; stretch it to this car's
fn f1_fit(look: &CarLook) -> Mat4 {
    let sz = look.wheelbase / 2.9;
    let sx = (look.width / 1.98).clamp(0.85, 1.15);
    Mat4::from_translation(Vec3::new(0.0, 0.0, look.a())) * Mat4::from_scale(Vec3::new(sx, 1.0, sz)) * Mat4::from_translation(Vec3::new(0.0, 0.0, -1.42))
}

struct Slice {
    z: f32,
    bot: f32,
    mid: f32,
    top: f32,
    y_bot: f32,
    y_mid: f32,
    y_top: f32,
}

const F1_BODY: [Slice; 10] = [
    Slice { z: 2.42, bot: 0.058, mid: 0.068, top: 0.052, y_bot: 0.175, y_mid: 0.215, y_top: 0.255 },
    Slice { z: 1.75, bot: 0.105, mid: 0.118, top: 0.092, y_bot: 0.19, y_mid: 0.285, y_top: 0.365 },
    Slice { z: 1.05, bot: 0.21, mid: 0.25, top: 0.21, y_bot: 0.18, y_mid: 0.38, y_top: 0.53 },
    Slice { z: 0.72, bot: 0.26, mid: 0.31, top: 0.25, y_bot: 0.12, y_mid: 0.4, y_top: 0.55 },
    Slice { z: 0.58, bot: 0.27, mid: 0.32, top: 0.27, y_bot: 0.11, y_mid: 0.36, y_top: 0.47 },
    Slice { z: 0.16, bot: 0.3, mid: 0.34, top: 0.29, y_bot: 0.1, y_mid: 0.35, y_top: 0.44 },
    Slice { z: -0.09, bot: 0.31, mid: 0.34, top: 0.22, y_bot: 0.1, y_mid: 0.38, y_top: 0.54 },
    Slice { z: -0.28, bot: 0.32, mid: 0.34, top: 0.17, y_bot: 0.1, y_mid: 0.45, y_top: 0.79 },
    Slice { z: -0.95, bot: 0.24, mid: 0.26, top: 0.09, y_bot: 0.1, y_mid: 0.42, y_top: 0.69 },
    Slice { z: -1.78, bot: 0.12, mid: 0.14, top: 0.06, y_bot: 0.14, y_mid: 0.34, y_top: 0.5 },
];

/// The game's 8-point ring: top centre, top shoulders, mid flanks, bottom chines, bottom centre
fn f1_ring(s: &Slice) -> Vec<Vec3> {
    let sh = s.y_top * 0.96 + s.y_mid * 0.04;
    vec![
        Vec3::new(0.0, s.y_top, s.z),
        Vec3::new(s.top, sh, s.z),
        Vec3::new(s.mid, s.y_mid, s.z),
        Vec3::new(s.bot, s.y_bot, s.z),
        Vec3::new(0.0, s.y_bot - 0.01, s.z),
        Vec3::new(-s.bot, s.y_bot, s.z),
        Vec3::new(-s.mid, s.y_mid, s.z),
        Vec3::new(-s.top, sh, s.z),
    ]
}

/// Refines a loft: each ring's points doubled with midpoints pushed out a little (a rounder section), and rings
/// interpolated along the body with a Catmull-Rom curve
fn refine(rings: &[Vec<Vec3>], along: usize, bulge: f32) -> Vec<Vec<Vec3>> {
    let n = rings[0].len();
    let round: Vec<Vec<Vec3>> = rings
        .iter()
        .map(|r| {
            let c: Vec3 = r.iter().copied().sum::<Vec3>() / n as f32;
            let mut out = Vec::with_capacity(n * 2);
            for j in 0..n {
                let a = r[j];
                let b = r[(j + 1) % n];
                out.push(a);
                let m = (a + b) * 0.5;
                let d = Vec3::new(m.x - c.x, m.y - c.y, 0.0);
                out.push(m + d * bulge);
            }
            out
        })
        .collect();
    let m = round[0].len();
    let mut out = Vec::new();
    let steps = (round.len() - 1) * along;
    for k in 0..=steps {
        let t = k as f32 / steps as f32;
        let ring: Vec<Vec3> = (0..m)
            .map(|j| {
                let col: Vec<Vec3> = round.iter().map(|r| r[j]).collect();
                crate::mesh::catmull_rom(&col, t)
            })
            .collect();
        out.push(ring);
    }
    out
}

/// Colours the vertices from `start` on: the upper body in the primary colour, the lower in the secondary
fn two_tone(b: &mut Builder, start: u32, split_y: impl Fn(f32) -> f32, upper: Vec3, lower: Vec3, xf_inv: Mat4) {
    for v in &mut b.data.verts[start as usize..] {
        let local = xf_inv.transform_point3(Vec3::from(v.pos));
        let c = if local.y < split_y(local.z) { lower } else { upper };
        v.color = c.to_array();
    }
}

fn tyre(b: &mut Builder, radius: f32, width: f32, rim_r: f32, compound: u32, open_wheel: bool) {
    let hw = width * 0.5;
    let sh = width * 0.14;
    let rr = if open_wheel { 0.038 } else { 0.05 };
    let prof = [
        (rim_r, -hw * 0.92),
        (radius - rr, -hw),
        (radius - rr, -hw),
        (radius - 0.012, -(hw - sh * 0.5)),
        (radius, -(hw - sh)),
        (radius, hw - sh),
        (radius - 0.012, hw - sh * 0.5),
        (radius - rr, hw),
        (radius - rr, hw),
        (rim_r, hw * 0.92),
    ];
    // The lathe runs about Y; the axle is X
    b.with(Mat4::from_rotation_z(std::f32::consts::FRAC_PI_2), |b| {
        b.set(Mat::new(Kind::Rubber, srgb(0x1a1a1c), 0.9, 0.0));
        b.lathe(&prof, 40);
        // The compound's band on both sidewalls
        b.set(Mat::plain(compound, 0.6, 0.0));
        for (y, up) in [(hw * 1.001, true), (-hw * 1.001, false)] {
            b.ring(y, radius * 0.74, radius * 0.8, 40, up);
        }
    });
}

fn wheel(radius: f32, width: f32, livery: [u32; 3], compound: u32, open_wheel: bool) -> MeshData {
    let mut b = Builder::new();
    let rim_r = if open_wheel { 0.228 } else { radius * 0.66 };
    tyre(&mut b, radius, width, rim_r, compound, open_wheel);
    b.with(Mat4::from_rotation_z(std::f32::consts::FRAC_PI_2), |b| {
        // Rim drum and face
        b.set(Mat::plain(if open_wheel { 0x1c1e22 } else { 0xb8bcc4 }, 0.35, 0.85));
        b.cylinder(rim_r, rim_r, width * 0.9, 28);
        if open_wheel {
            // The 2026 wheel cover with the livery's accent ring
            b.set(Mat::paint(livery[1]));
            for y in [width * 0.452, -width * 0.452] {
                b.with(Mat4::from_translation(Vec3::new(0.0, y, 0.0)), |b| b.cylinder(0.215, 0.215, 0.006, 28));
            }
            b.set(Mat::plain(0xf0c020, 0.5, 0.2));
            for (y, up) in [(width * 0.457, true), (-width * 0.457, false)] {
                b.ring(y, radius * 0.42, radius * 0.5, 28, up);
            }
        } else {
            // Five spokes and a hub, on the outer face
            for side in [1.0f32, -1.0] {
                let y = side * width * 0.44;
                for k in 0..5 {
                    let a = k as f32 / 5.0 * std::f32::consts::TAU;
                    b.with(Mat4::from_translation(Vec3::new(0.0, y, 0.0)) * Mat4::from_rotation_y(a), |b| {
                        b.cuboid(Vec3::new(rim_r * 0.5, 0.0, 0.0), Vec3::new(rim_r * 0.95, 0.025, 0.055));
                    });
                }
                b.with(Mat4::from_translation(Vec3::new(0.0, y, 0.0)), |b| b.cylinder(0.07, 0.07, 0.04, 16));
            }
            // Brake disc behind the spokes
            b.set(Mat::plain(0x55585e, 0.45, 0.9));
            b.cylinder(rim_r * 0.82, rim_r * 0.82, 0.03, 24);
        }
    });
    b.finish()
}

fn open_wheeler(look: &CarLook) -> CarModel {
    let fit = f1_fit(look);
    let inv = fit.inverse();
    let [primary, secondary, detail] = look.livery;
    let mut b = Builder::new();
    b.xf = fit;

    // Monocoque, nose and engine cover
    let rings: Vec<Vec<Vec3>> = F1_BODY.iter().map(f1_ring).collect();
    let start = b.base();
    b.set(Mat::paint(primary));
    b.loft(&refine(&rings, 4, 0.18), true);
    two_tone(&mut b, start, |z| if z > 1.0 { 0.24 } else { 0.27 }, srgb(primary), srgb(secondary), inv);

    // Sidepods: the downwash ramps, either side
    for side in [-1.0f32, 1.0] {
        let st: [(f32, f32, f32, f32, f32, f32); 5] = [
            (0.58, 0.28, 0.72, 0.14, 0.34, 0.51),
            (0.15, 0.28, 0.75, 0.12, 0.35, 0.5),
            (-0.48, 0.24, 0.66, 0.1, 0.3, 0.43),
            (-1.12, 0.18, 0.44, 0.1, 0.25, 0.35),
            (-1.68, 0.11, 0.19, 0.12, 0.22, 0.29),
        ];
        let rings: Vec<Vec<Vec3>> = st
            .iter()
            .map(|&(z, xi, xo, yb, ym, yt)| {
                let (xi, xo) = (side * xi, side * xo);
                let mut r = vec![
                    Vec3::new(xi, yt, z),
                    Vec3::new(xo * 0.92, yt, z),
                    Vec3::new(xo, ym, z),
                    Vec3::new(xo * 0.78, yb, z),
                    Vec3::new(xi, yb, z),
                    Vec3::new(xi, ym, z),
                ];
                if side < 0.0 {
                    r.reverse();
                }
                r
            })
            .collect();
        let start = b.base();
        b.set(Mat::paint(primary));
        b.loft(&refine(&rings, 3, 0.12), true);
        two_tone(&mut b, start, |_| 0.3, srgb(primary), srgb(secondary), inv);
        // The inlet's dark mouth
        b.set(Mat::plain(0x050506, 0.6, 0.0));
        b.quad(Vec3::new(side * 0.3, 0.2, 0.585), Vec3::new(side * 0.68, 0.24, 0.585), Vec3::new(side * 0.66, 0.48, 0.585), Vec3::new(side * 0.3, 0.48, 0.585));
    }

    // Floor, plank and edge wings
    b.set(Mat::carbon());
    b.cuboid(Vec3::new(0.0, 0.055, -0.35), Vec3::new(1.42, 0.025, 2.5));
    b.cuboid(Vec3::new(0.0, 0.07, 0.95), Vec3::new(0.62, 0.02, 0.9));
    for side in [-1.0f32, 1.0] {
        b.cuboid_rot(Vec3::new(side * 0.71, 0.09, -0.4), Vec3::new(0.02, 0.07, 1.9), Vec3::new(0.0, 0.0, side * 0.2));
    }

    // Cockpit opening, headrest and seat
    b.set(Mat::plain(0x08090b, 0.7, 0.0));
    b.quad(Vec3::new(0.25, 0.472, -0.06), Vec3::new(-0.25, 0.472, -0.06), Vec3::new(-0.2, 0.482, 0.6), Vec3::new(0.2, 0.482, 0.6));
    b.set(Mat::plain(0x1b2230, 0.8, 0.0));
    for side in [-1.0f32, 1.0] {
        b.cuboid_rot(Vec3::new(side * 0.2, 0.53, -0.02), Vec3::new(0.09, 0.14, 0.3), Vec3::new(0.0, 0.0, side * 0.2));
    }

    // Front wing: low spoon mainplane, painted second element, flaps, endplates, pylons
    let fw = Mat4::from_translation(Vec3::new(0.0, 0.088, 2.28));
    b.with(fw, |b| {
        b.set(Mat::carbon());
        b.cuboid(Vec3::ZERO, Vec3::new(1.64, 0.022, 0.24));
        b.set(Mat::paint(primary));
        b.cuboid_rot(Vec3::new(0.0, 0.02, -0.05), Vec3::new(1.6, 0.018, 0.15), Vec3::new(0.12, 0.0, 0.0));
        b.set(Mat::paint(detail));
        for side in [-1.0f32, 1.0] {
            b.cuboid_rot(Vec3::new(side * 0.43, 0.038, -0.11), Vec3::new(0.66, 0.016, 0.13), Vec3::new(0.24, 0.0, 0.0));
        }
        for side in [-1.0f32, 1.0] {
            b.set(Mat::carbon());
            b.cuboid(Vec3::new(side * 0.072, 0.075, -0.02), Vec3::new(0.022, 0.14, 0.18));
            b.set(Mat::paint(primary));
            let ep = Mat4::from_translation(Vec3::new(side * 0.8, 0.13, 0.06)) * euler(Vec3::new(0.0, side * -0.06, side * 0.16));
            b.with(ep, |b| {
                b.cuboid(Vec3::ZERO, Vec3::new(0.022, 0.28, 0.38));
                b.set(Mat::carbon());
                b.cuboid_rot(Vec3::new(side * 0.028, 0.02, 0.02), Vec3::new(0.055, 0.014, 0.22), Vec3::new(0.22, 0.0, 0.0));
            });
        }
    });

    // Rear: pylons, beam wing, mainplane, endplates, diffuser, gearbox, exhaust
    b.set(Mat::carbon());
    for side in [-1.0f32, 1.0] {
        b.cuboid_rot(Vec3::new(side * 0.065, 0.56, -1.78), Vec3::new(0.022, 0.48, 0.2), Vec3::new(0.16, 0.0, 0.0));
    }
    b.cuboid_rot(Vec3::new(0.0, 0.36, -1.88), Vec3::new(0.96, 0.026, 0.22), Vec3::new(0.24, 0.0, 0.0));
    b.set(Mat::paint(secondary));
    b.cuboid_rot(Vec3::new(0.0, 0.73, -1.86), Vec3::new(1.04, 0.034, 0.26), Vec3::new(0.1, 0.0, 0.0));
    for side in [-1.0f32, 1.0] {
        b.set(Mat::paint(primary));
        b.cuboid(Vec3::new(side * 0.52, 0.61, -1.87), Vec3::new(0.028, 0.56, 0.42));
        b.set(Mat::paint(detail));
        b.cuboid(Vec3::new(side * 0.52, 0.84, -1.87), Vec3::new(0.032, 0.08, 0.43));
    }
    b.set(Mat::carbon());
    b.cuboid(Vec3::new(0.0, 0.27, -1.62), Vec3::new(0.28, 0.22, 0.52));
    b.cuboid_rot(Vec3::new(0.0, 0.24, -1.9), Vec3::new(1.12, 0.04, 0.46), Vec3::new(0.2, 0.0, 0.0));
    for sx in [-0.54f32, -0.34, -0.16, 0.16, 0.34, 0.54] {
        b.cuboid(Vec3::new(sx, 0.14, -1.9), Vec3::new(0.022, 0.2, 0.44));
    }
    b.cuboid(Vec3::new(0.0, 0.23, -1.98), Vec3::new(0.09, 0.14, 0.28));
    b.set(Mat::plain(0x6a5a50, 0.35, 0.9));
    b.with(Mat4::from_translation(Vec3::new(0.0, 0.39, -1.92)) * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2), |b| b.cylinder(0.06, 0.054, 0.24, 18));
    b.set(Mat::plain(0x050505, 0.8, 0.0));
    b.with(Mat4::from_translation(Vec3::new(0.0, 0.39, -2.042)) * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2), |b| b.disc(0.0, 0.046, 16, false));

    // Halo: one continuous titanium hoop, the centre strut and its mounts
    let halo = [
        Vec3::new(0.252, 0.525, 0.01),
        Vec3::new(0.292, 0.685, 0.26),
        Vec3::new(0.258, 0.788, 0.52),
        Vec3::new(0.132, 0.835, 0.69),
        Vec3::new(0.0, 0.842, 0.752),
        Vec3::new(-0.132, 0.835, 0.69),
        Vec3::new(-0.258, 0.788, 0.52),
        Vec3::new(-0.292, 0.685, 0.26),
        Vec3::new(-0.252, 0.525, 0.01),
    ];
    b.set(Mat::paint(secondary));
    b.tube(&halo, 0.024, 64, 12);
    b.tube(&[Vec3::new(0.0, 0.842, 0.752), Vec3::new(0.0, 0.72, 0.8), Vec3::new(0.0, 0.6, 0.84), Vec3::new(0.0, 0.53, 0.86)], 0.017, 12, 10);
    // Its painted upper fairing
    b.set(Mat::paint(primary));
    b.tube(&halo[2..7], 0.0245, 32, 10);

    // Airbox intake and the T-cam pod on the roll hoop
    b.set(Mat::plain(0x050506, 0.7, 0.0));
    b.with(Mat4::from_translation(Vec3::new(0.0, 0.72, -0.2)) * Mat4::from_scale(Vec3::new(1.0, 0.8, 1.0)) * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2), |b| b.cylinder(0.085, 0.085, 0.02, 18));
    b.set(Mat::paint(detail));
    b.cuboid(Vec3::new(0.0, 0.815, -0.33), Vec3::new(0.07, 0.05, 0.14));

    // Mirrors on stalks, glass facing back
    for side in [-1.0f32, 1.0] {
        b.set(Mat::carbon());
        b.tube(&[Vec3::new(side * 0.3, 0.5, 0.52), Vec3::new(side * 0.4, 0.58, 0.5), Vec3::new(side * 0.47, 0.6, 0.49)], 0.008, 6, 6);
        b.set(Mat::paint(primary));
        b.cuboid(Vec3::new(side * 0.5, 0.61, 0.49), Vec3::new(0.16, 0.065, 0.06));
        b.set(Mat::new(Kind::Glass, Vec3::ZERO, 0.03, 0.0));
        b.quad(Vec3::new(side * 0.43, 0.585, 0.458), Vec3::new(side * 0.57, 0.585, 0.458), Vec3::new(side * 0.57, 0.637, 0.458), Vec3::new(side * 0.43, 0.637, 0.458));
    }

    // Suspension wishbones (carbon), front and rear: upper and lower V arms and the push rod
    b.set(Mat::carbon());
    for (z, yu, yl, xin, xout) in [(1.42f32, 0.43f32, 0.24f32, 0.2f32, 0.66f32), (-1.48, 0.38, 0.22, 0.12, 0.62)] {
        for side in [-1.0f32, 1.0] {
            let hub_u = Vec3::new(side * xout, yu - 0.02, z);
            let hub_l = Vec3::new(side * xout, yl - 0.08, z);
            for dz in [0.2f32, -0.2] {
                b.tube(&[Vec3::new(side * xin, yu, z + dz), hub_u], 0.011, 1, 6);
                b.tube(&[Vec3::new(side * xin, yl, z + dz), hub_l], 0.011, 1, 6);
            }
            b.tube(&[Vec3::new(side * (xin + 0.04), yu + 0.04, z - 0.05), hub_l], 0.009, 1, 6);
        }
    }

    // The car's number on the nose
    b.set(Mat::plain(0xf4f4f2, 0.5, 0.0));
    {
        let c = Vec3::new(0.0, 0.47, 1.32);
        digits::draw_number(&mut b, &look.number.to_string(), c, Vec3::new(-1.0, 0.0, 0.0), Vec3::new(0.0, 0.25, 0.97).normalize(), 0.13, 0.02);
    }
    let body = b.finish();

    // Rain light and endplate LEDs (bright under braking)
    let mut lb = Builder::new();
    lb.xf = fit;
    lb.set(Mat::glow(0xff2010, 6.0));
    lb.cuboid(Vec3::new(0.0, 0.23, -2.13), Vec3::new(0.055, 0.12, 0.03));
    for side in [-1.0f32, 1.0] {
        lb.cuboid(Vec3::new(side * 0.52, 0.56, -2.085), Vec3::new(0.018, 0.28, 0.02));
    }
    let brake_lights = lb.finish();

    // The rear flap about its leading edge
    let flap_pivot = fit * Mat4::from_translation(Vec3::new(0.0, 0.8, -1.82));
    let mut fb = Builder::new();
    fb.set(Mat::paint(primary));
    fb.cuboid_rot(Vec3::new(0.0, 0.0, -0.11), Vec3::new(1.02, 0.028, 0.22), Vec3::ZERO);
    let flap = fb.finish();

    // Driver: helmet, visor, HANS and shoulders
    let mut db = Builder::new();
    db.xf = fit;
    db.set(Mat::paint(detail));
    db.ellipsoid(Vec3::new(0.0, 0.72, 0.06), Vec3::new(0.125, 0.135, 0.15), 18, 12);
    db.set(Mat::paint(primary));
    db.ellipsoid(Vec3::new(0.0, 0.79, 0.04), Vec3::new(0.09, 0.07, 0.1), 14, 8);
    db.set(Mat::new(Kind::Glass, Vec3::ZERO, 0.04, 0.0));
    db.ellipsoid(Vec3::new(0.0, 0.73, 0.125), Vec3::new(0.108, 0.038, 0.09), 16, 8);
    db.set(Mat::plain(0x1a1a1e, 0.8, 0.0));
    db.ellipsoid(Vec3::new(0.0, 0.55, 0.0), Vec3::new(0.22, 0.09, 0.15), 14, 8);
    let driver = db.finish();

    // Steering wheel, in its own frame (turning about Z, the driver at -Z)
    let mut sb = Builder::new();
    let outline: Vec<Vec2> = [
        (-0.072, 0.068),
        (0.072, 0.068),
        (0.112, 0.064),
        (0.128, 0.038),
        (0.132, -0.044),
        (0.12, -0.07),
        (0.086, -0.068),
        (0.052, -0.058),
        (0.0, -0.066),
        (-0.052, -0.058),
        (-0.086, -0.068),
        (-0.12, -0.07),
        (-0.132, -0.044),
        (-0.128, 0.038),
        (-0.112, 0.064),
    ]
    .iter()
    .map(|&(x, y)| Vec2::new(x, y))
    .collect();
    sb.set(Mat::carbon());
    sb.extrude(&outline, 0.018);
    // Suede grips
    sb.set(Mat::plain(0x2a2c30, 0.95, 0.0));
    for side in [-1.0f32, 1.0] {
        sb.cuboid(Vec3::new(side * 0.118, -0.012, 0.0), Vec3::new(0.036, 0.1, 0.042));
    }
    // Screen bezel and the dark screen
    sb.set(Mat::plain(0x0a0b0d, 0.4, 0.2));
    sb.cuboid(Vec3::new(0.0, 0.014, -0.0095), Vec3::new(0.09, 0.054, 0.004));
    sb.set(Mat::glow(0x0b1a26, 1.0));
    sb.quad(Vec3::new(0.039, -0.006, -0.0118), Vec3::new(-0.039, -0.006, -0.0118), Vec3::new(-0.039, 0.034, -0.0118), Vec3::new(0.039, 0.034, -0.0118));
    // Buttons and rotaries
    let btn = [(0.062, 0.032, 0xff2a3c), (-0.062, 0.032, 0x4da6ff), (0.062, -0.002, 0xffd21a), (-0.062, -0.002, 0x00d084), (0.03, -0.042, 0xf5f7fa), (-0.03, -0.042, 0xf5f7fa)];
    for &(x, y, c) in &btn {
        sb.set(Mat::glow(c, 0.35));
        sb.with(Mat4::from_translation(Vec3::new(x, y, -0.011)) * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2), |b| b.cylinder(0.0075, 0.0075, 0.006, 10));
    }
    sb.set(Mat::plain(0x8a8e96, 0.35, 0.9));
    {
        sb.with(Mat4::from_translation(Vec3::new(0.0, -0.05, -0.012)) * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2), |b| b.cylinder(0.011, 0.011, 0.01, 12));
    }
    // Shift-light housings along the brow
    sb.set(Mat::plain(0x050506, 0.5, 0.0));
    sb.cuboid(Vec3::new(0.0, 0.058, -0.0095), Vec3::new(0.13, 0.012, 0.004));
    // Paddles
    sb.set(Mat::carbon());
    for side in [-1.0f32, 1.0] {
        sb.cuboid_rot(Vec3::new(side * 0.075, 0.01, 0.028), Vec3::new(0.06, 0.08, 0.004), Vec3::new(0.0, side * 0.2, 0.0));
    }
    // Gloves on the grips
    sb.set(Mat::plain(look.livery[1], 0.85, 0.0));
    for side in [-1.0f32, 1.0] {
        sb.ellipsoid(Vec3::new(side * 0.124, -0.008, -0.012), Vec3::new(0.038, 0.058, 0.045), 10, 8);
    }
    let steering = sb.finish();
    let steering_pivot = fit * Mat4::from_translation(Vec3::new(0.0, 0.616, 0.565)) * Mat4::from_rotation_x(0.16);

    let sz = look.wheelbase / 2.9;
    let eye_z = look.a() + (0.06 - 1.42) * sz;
    CarModel {
        body,
        glass: MeshData::default(),
        driver,
        wheel_front: wheel(look.front_radius, look.front_tyre_width, look.livery, look.compound, true),
        wheel_rear: wheel(look.rear_radius, look.rear_tyre_width, look.livery, look.compound, true),
        steering,
        steering_pivot,
        screen: (Vec3::new(0.0, 0.014, -0.0125), Vec2::new(0.078, 0.04)),
        leds: (Vec3::new(0.0, 0.058, -0.012), 0.12, 15),
        brake_lights,
        flap,
        flap_pivot,
        // The game's fallback onboard view: a little ahead of and below the driver's eye
        cockpit: Mount { pos: Vec3::new(0.0, 0.79, eye_z - 0.03 * sz), pitch_deg: -5.5, fov_deg: 58.0 },
        tcam: Mount { pos: Vec3::new(0.0, 0.99, look.a() + (-0.33 - 1.42) * sz), pitch_deg: -6.0, fov_deg: 60.0 },
        chase_height: 1.0,
        shoulders: [fit.transform_point3(Vec3::new(0.19, 0.57, 0.03)), fit.transform_point3(Vec3::new(-0.19, 0.57, 0.03))],
        grips: [Vec3::new(0.124, -0.01, -0.02), Vec3::new(-0.124, -0.01, -0.02)],
        suit: look.livery[1],
    }
}

/// Body proportions for the closed cars: (roof, belt line, ride height, bonnet rake)
fn proportions(style: Style) -> (f32, f32, f32, f32) {
    match style {
        Style::Gt => (1.24, 0.78, 0.07, 0.62),
        Style::Prototype => (1.07, 0.74, 0.06, 0.5),
        Style::Classic => (1.14, 0.8, 0.1, 0.6),
        Style::Road => (1.45, 0.96, 0.13, 0.78),
        Style::OpenWheel => (1.0, 0.6, 0.05, 0.5),
    }
}

fn closed(look: &CarLook) -> CarModel {
    let [primary, secondary, detail] = look.livery;
    let (roof, belt, ride, bonnet) = proportions(look.style);
    let l = look.length;
    let w = look.width;
    let a = look.a();
    let bb = look.wheelbase - a;
    let over = (l - look.wheelbase).max(0.6);
    let front_over = over * if look.style == Style::Road { 0.5 } else { 0.47 };
    let z_front = a + front_over;
    let z_rear = -(bb + (over - front_over));
    let hw = 0.5 * w;
    let fr = look.front_radius;
    let rr = look.rear_radius;
    let arch_top = fr.max(rr) * 2.0 + 0.05;
    let inset = hw - look.front_tyre_width.max(look.rear_tyre_width) * 0.85;

    // Cabin along the car: the windscreen's foot to the rear screen's
    let (ws_base, roof_front, roof_rear, rw_base) = match look.style {
        Style::Road => (a - 0.25, a - 0.95, -bb + 0.1, z_rear + 0.25),
        Style::Prototype => (a - 0.1, a - 0.75, -0.55, -bb + 0.15),
        Style::Classic => (a - 0.2, a - 0.85, -0.45, -bb + 0.2),
        _ => (a - 0.3, a - 1.0, -0.5, -bb + 0.1),
    };

    // The lower body: rings along the car
    let mut zs: Vec<f32> = Vec::new();
    let n = 22;
    for k in 0..=n {
        zs.push(z_front + (z_rear - z_front) * k as f32 / n as f32);
    }
    let top_at = |z: f32| -> f32 {
        // Bonnet rising to the belt at the windscreen, the deck behind the cabin
        if z > ws_base {
            let t = ((z - ws_base) / (z_front - ws_base)).clamp(0.0, 1.0);
            belt - (belt - bonnet) * t.powf(1.6)
        } else if z < rw_base {
            let t = ((rw_base - z) / (rw_base - z_rear)).clamp(0.0, 1.0);
            let deck = if look.style == Style::Road { belt * 0.98 } else { belt * 0.97 };
            deck - (deck - belt * 0.72) * t.powf(2.2)
        } else {
            belt
        }
    };
    let width_at = |z: f32| -> f32 {
        let tf = ((z_front - z) / 0.55).clamp(0.0, 1.0);
        let tr = ((z - z_rear) / 0.45).clamp(0.0, 1.0);
        hw * (0.8 + 0.2 * (tf * std::f32::consts::FRAC_PI_2).sin()) * (0.88 + 0.12 * (tr * std::f32::consts::FRAC_PI_2).sin())
    };
    let rings: Vec<Vec<Vec3>> = zs
        .iter()
        .map(|&z| {
            let wz = width_at(z);
            let top = top_at(z);
            let end_f = ((z_front - z) / 0.25).clamp(0.0, 1.0);
            let end_r = ((z - z_rear) / 0.2).clamp(0.0, 1.0);
            let lowz = ride + 0.12 * (1.0 - end_f.min(end_r));
            let shoulder = (top - 0.05).max(arch_top.min(top - 0.02));
            vec![
                Vec3::new(0.0, top, z),
                Vec3::new(wz * 0.82, top - 0.025, z),
                Vec3::new(wz, shoulder, z),
                Vec3::new(wz * 0.99, arch_top.min(shoulder - 0.01), z),
                Vec3::new(inset.min(wz * 0.97), (lowz + 0.1).max(0.18), z),
                Vec3::new(inset.min(wz * 0.95) * 0.95, lowz, z),
                Vec3::new(0.0, lowz, z),
                Vec3::new(-inset.min(wz * 0.95) * 0.95, lowz, z),
                Vec3::new(-inset.min(wz * 0.97), (lowz + 0.1).max(0.18), z),
                Vec3::new(-wz * 0.99, arch_top.min(shoulder - 0.01), z),
                Vec3::new(-wz, shoulder, z),
                Vec3::new(-wz * 0.82, top - 0.025, z),
            ]
        })
        .collect();
    let mut b = Builder::new();
    let start = b.base();
    b.set(Mat::paint(primary));
    b.loft(&rings, true);
    two_tone(&mut b, start, |_| arch_top * 0.62, srgb(primary), srgb(secondary), Mat4::IDENTITY);

    // Side skirts between the wheels hide the recessed flank there
    b.set(Mat::paint(secondary));
    for side in [-1.0f32, 1.0] {
        let zf = a - fr * 1.1;
        let zr = -bb + rr * 1.1;
        if zf > zr {
            let x = side * (hw * 0.97);
            b.cuboid(Vec3::new(x - side * 0.04, ride + 0.16, (zf + zr) * 0.5), Vec3::new(0.09, 0.26, zf - zr));
        }
        for (zc, r) in [(a, fr), (-bb, rr)] {
            // Wheel-arch liner: dark, so the well reads as a hole
            b.set(Mat::plain(0x08090a, 0.9, 0.0));
            b.cuboid(Vec3::new(side * (inset - 0.02), r + 0.02, zc), Vec3::new(0.02, r * 2.0, r * 2.3));
            // The flared arch over the tyre, in the body colour: slabs round a half circle
            b.set(Mat::paint(primary));
            let ar = r + 0.07;
            let width = hw - inset + 0.04;
            let segs = 9;
            for k in 0..segs {
                let t0 = 0.12 + (std::f32::consts::PI - 0.24) * k as f32 / segs as f32;
                let t1 = 0.12 + (std::f32::consts::PI - 0.24) * (k + 1) as f32 / segs as f32;
                let tm = 0.5 * (t0 + t1);
                let c = Vec3::new(side * (inset + width * 0.5 - 0.02), r + ar * tm.sin(), zc + ar * tm.cos());
                let len = ar * (t1 - t0) * 1.08;
                b.cuboid_rot(c, Vec3::new(width, 0.035, len), Vec3::new(-(tm - std::f32::consts::FRAC_PI_2), 0.0, 0.0));
            }
        }
        b.set(Mat::paint(secondary));
    }

    // Greenhouse: glass, with the roof panel and pillars over it
    let gh_w_belt = |z: f32| width_at(z) * 0.86;
    let roof_w = hw * if look.style == Style::Prototype { 0.55 } else { 0.68 };
    let gh = [
        (ws_base, belt, gh_w_belt(ws_base), gh_w_belt(ws_base)),
        (roof_front, roof, gh_w_belt(roof_front), roof_w),
        ((roof_front + roof_rear) * 0.5, roof + 0.012, gh_w_belt((roof_front + roof_rear) * 0.5), roof_w),
        (roof_rear, roof - 0.02, gh_w_belt(roof_rear), roof_w),
        (rw_base, top_at(rw_base) + 0.01, gh_w_belt(rw_base) * 0.95, gh_w_belt(rw_base) * 0.85),
    ];
    let gh_rings: Vec<Vec<Vec3>> = gh
        .iter()
        .map(|&(z, y, wb, wr)| {
            let y = y.max(belt + 0.005);
            vec![
                Vec3::new(0.0, y + 0.015, z),
                Vec3::new(wr, y, z),
                Vec3::new(wb, belt, z),
                Vec3::new(0.0, belt - 0.02, z),
                Vec3::new(-wb, belt, z),
                Vec3::new(-wr, y, z),
            ]
        })
        .collect();
    let mut gb = Builder::new();
    gb.set(Mat::new(Kind::Glass, Vec3::ZERO, 0.04, 0.0));
    gb.loft(&gh_rings, false);
    let glass = gb.finish();
    // Roof panel (and its headliner underneath, seen from the cockpit)
    let roof_rings: Vec<Vec<Vec3>> = gh[1..4]
        .iter()
        .map(|&(z, y, _, wr)| {
            vec![
                Vec3::new(0.0, y + 0.025, z),
                Vec3::new(wr * 0.97, y + 0.008, z),
                Vec3::new(wr * 0.97, y - 0.01, z),
                Vec3::new(-wr * 0.97, y - 0.01, z),
                Vec3::new(-wr * 0.97, y + 0.008, z),
            ]
        })
        .collect();
    b.set(Mat::paint(if look.style == Style::Gt || look.style == Style::Prototype { secondary } else { primary }));
    b.loft(&roof_rings, true);
    // Pillars along the glass edges
    b.set(Mat::paint(secondary));
    for side in [-1.0f32, 1.0] {
        let pts: Vec<Vec3> = gh.iter().map(|&(z, y, wb, wr)| {
            let _ = wb;
            Vec3::new(side * wr, y.max(belt + 0.005), z)
        }).collect();
        b.tube(&[Vec3::new(side * gh[0].2, belt, gh[0].0), pts[1]], 0.026, 1, 6);
        b.tube(&[pts[3], Vec3::new(side * gh[4].2 * 0.95, gh[4].1.max(belt + 0.005), gh[4].0)], 0.05, 1, 6);
        b.tube(&[Vec3::new(side * gh_w_belt(ws_base), belt + 0.01, ws_base), Vec3::new(side * gh_w_belt(rw_base), belt + 0.01, rw_base)], 0.02, 1, 6);
    }

    // Interior: dashboard, centre console, seat, round steering wheel (built below)
    b.set(Mat::plain(0x1c1d21, 0.8, 0.0));
    let dash_z = ws_base - 0.22;
    b.cuboid(Vec3::new(0.0, belt - 0.07, dash_z + 0.1), Vec3::new(hw * 1.6, 0.12, 0.5));
    b.cuboid(Vec3::new(0.0, belt - 0.25, dash_z - 0.5), Vec3::new(0.22, 0.25, 0.7));
    let eye_x = hw * 0.36;
    let eye_y = (roof - 0.14).min(belt + 0.32);
    let eye_z = roof_front - 0.42;
    b.set(Mat::plain(0x2a2c32, 0.9, 0.0));
    b.cuboid(Vec3::new(eye_x, belt - 0.32, eye_z - 0.15), Vec3::new(0.48, 0.12, 0.5));
    b.cuboid_rot(Vec3::new(eye_x, belt - 0.02, eye_z - 0.42), Vec3::new(0.48, 0.6, 0.1), Vec3::new(-0.2, 0.0, 0.0));
    // Instrument binnacle: an emissive panel facing the driver
    b.set(Mat::glow(0x102030, 0.8));
    b.quad(
        Vec3::new(eye_x + 0.12, belt + 0.0, dash_z - 0.17),
        Vec3::new(eye_x - 0.12, belt + 0.0, dash_z - 0.17),
        Vec3::new(eye_x - 0.12, belt + 0.07, dash_z - 0.15),
        Vec3::new(eye_x + 0.12, belt + 0.07, dash_z - 0.15),
    );

    // Lamps
    b.set(Mat::glow(0xfff4e0, 2.5));
    for side in [-1.0f32, 1.0] {
        let zl = z_front - 0.12;
        b.cuboid(Vec3::new(side * width_at(zl) * 0.62, top_at(zl) - 0.06, zl), Vec3::new(0.28, 0.06, 0.08));
    }

    // Aero by class: splitter and diffuser; GT3's swan-neck wing, the prototype's fin and wide low wing
    b.set(Mat::carbon());
    b.cuboid(Vec3::new(0.0, ride + 0.02, z_front - 0.15), Vec3::new(w * 0.92, 0.02, 0.35));
    b.cuboid_rot(Vec3::new(0.0, ride + 0.1, z_rear + 0.25), Vec3::new(w * 0.7, 0.03, 0.5), Vec3::new(-0.25, 0.0, 0.0));
    let mut flap = MeshData::default();
    let mut flap_pivot = Mat4::IDENTITY;
    match look.style {
        Style::Gt | Style::Prototype => {
            let wing_y = if look.style == Style::Gt { roof + 0.04 } else { belt + 0.32 };
            let wing_z = z_rear + 0.28;
            let span = if look.style == Style::Gt { w * 0.86 } else { w * 0.92 };
            for side in [-1.0f32, 1.0] {
                // Swan necks from the deck up over the wing
                let deck = top_at(wing_z + 0.3);
                b.set(Mat::carbon());
                b.cuboid_rot(Vec3::new(side * span * 0.28, (deck + wing_y) * 0.5 + 0.03, wing_z + 0.12), Vec3::new(0.02, wing_y - deck + 0.1, 0.18), Vec3::new(-0.15, 0.0, 0.0));
                b.set(Mat::paint(primary));
                b.cuboid(Vec3::new(side * span * 0.5, wing_y, wing_z), Vec3::new(0.012, 0.24, 0.4));
            }
            b.set(Mat::carbon());
            b.cuboid_rot(Vec3::new(0.0, wing_y - 0.02, wing_z), Vec3::new(span, 0.025, 0.28), Vec3::new(0.12, 0.0, 0.0));
            flap_pivot = Mat4::from_translation(Vec3::new(0.0, wing_y + 0.03, wing_z - 0.1));
            let mut fb = Builder::new();
            fb.set(Mat::paint(detail));
            fb.cuboid(Vec3::new(0.0, 0.0, -0.07), Vec3::new(span, 0.018, 0.15));
            flap = fb.finish();
            if look.style == Style::Prototype {
                b.set(Mat::paint(primary));
                b.quad(Vec3::new(0.0, roof, roof_rear), Vec3::new(0.0, roof - 0.02, roof_rear - 0.2), Vec3::new(0.0, belt + 0.3, z_rear + 0.35), Vec3::new(0.0, top_at(z_rear + 0.4), z_rear + 0.4));
            }
        }
        Style::Classic => {
            b.set(Mat::paint(secondary));
            b.cuboid_rot(Vec3::new(0.0, top_at(z_rear + 0.1) + 0.06, z_rear + 0.1), Vec3::new(w * 0.8, 0.02, 0.2), Vec3::new(0.3, 0.0, 0.0));
        }
        _ => {}
    }

    // Number on the doors
    b.set(Mat::plain(0xf4f4f2, 0.5, 0.0));
    for side in [-1.0f32, 1.0] {
        let x = side * (width_at(0.0) + 0.004);
        let c = Vec3::new(x, (arch_top + belt) * 0.5, -0.05);
        // Seen from that side, the reader's right is towards the tail on the left flank, the nose on the right
        let right = Vec3::new(0.0, 0.0, -side);
        digits::draw_number(&mut b, &look.number.to_string(), c, right, Vec3::Y, 0.24, 0.035);
    }
    let body = b.finish();

    let mut lb = Builder::new();
    lb.set(Mat::glow(0xff1a12, 5.0));
    for side in [-1.0f32, 1.0] {
        let zl = z_rear + 0.03;
        lb.cuboid(Vec3::new(side * width_at(zl) * 0.68, top_at(zl) - 0.08, zl), Vec3::new(0.3, 0.06, 0.05));
    }
    let brake_lights = lb.finish();

    // Round steering wheel: rim, spokes, hub; the GT3's has a screen
    let mut sb = Builder::new();
    sb.set(Mat::plain(0x1e1f22, 0.9, 0.0));
    let rim: Vec<Vec3> = (0..=24).map(|k| {
        let t = k as f32 / 24.0 * std::f32::consts::TAU;
        Vec3::new(0.17 * t.cos(), 0.17 * t.sin(), 0.0)
    }).collect();
    sb.tube(&rim, 0.016, 48, 8);
    sb.set(Mat::carbon());
    for ang in [0.0f32, std::f32::consts::PI, -std::f32::consts::FRAC_PI_2] {
        sb.with(Mat4::from_rotation_z(ang), |b| b.cuboid(Vec3::new(0.085, 0.0, 0.0), Vec3::new(0.17, 0.035, 0.015)));
    }
    sb.set(Mat::plain(0x0a0b0d, 0.4, 0.2));
    sb.cuboid(Vec3::new(0.0, 0.0, -0.01), Vec3::new(0.11, 0.07, 0.02));
    sb.set(Mat::glow(0x0b1a26, 1.0));
    sb.quad(Vec3::new(0.045, -0.025, -0.021), Vec3::new(-0.045, -0.025, -0.021), Vec3::new(-0.045, 0.025, -0.021), Vec3::new(0.045, 0.025, -0.021));
    sb.set(Mat::plain(0x111216, 0.85, 0.0));
    for side in [-1.0f32, 1.0] {
        sb.ellipsoid(Vec3::new(side * 0.165, 0.02, -0.012), Vec3::new(0.035, 0.05, 0.04), 10, 8);
    }
    let steering = sb.finish();
    let wheel_z = eye_z + 0.52;
    let steering_pivot = Mat4::from_translation(Vec3::new(eye_x, eye_y - 0.2, wheel_z)) * Mat4::from_rotation_x(-0.3);

    // Driver's helmet, seen through the glass
    let mut db = Builder::new();
    db.set(Mat::paint(detail));
    db.ellipsoid(Vec3::new(eye_x, eye_y + 0.02, eye_z - 0.04), Vec3::new(0.125, 0.135, 0.15), 14, 10);
    db.set(Mat::new(Kind::Glass, Vec3::ZERO, 0.04, 0.0));
    db.ellipsoid(Vec3::new(eye_x, eye_y + 0.01, eye_z + 0.03), Vec3::new(0.105, 0.04, 0.09), 12, 6);
    let driver = db.finish();

    CarModel {
        body,
        glass,
        driver,
        wheel_front: wheel(fr, look.front_tyre_width, look.livery, look.compound, false),
        wheel_rear: wheel(rr, look.rear_tyre_width, look.livery, look.compound, false),
        steering,
        steering_pivot,
        screen: (Vec3::new(0.0, 0.0, -0.022), Vec2::new(0.09, 0.05)),
        leds: (Vec3::new(0.0, 0.05, -0.021), 0.1, 11),
        brake_lights,
        flap,
        flap_pivot,
        cockpit: Mount { pos: Vec3::new(eye_x, eye_y, eye_z + 0.05), pitch_deg: -4.0, fov_deg: 58.0 },
        tcam: Mount { pos: Vec3::new(0.0, roof + 0.12, roof_front - 0.2), pitch_deg: -6.0, fov_deg: 60.0 },
        chase_height: roof,
        shoulders: [Vec3::new(eye_x + 0.2, eye_y - 0.3, eye_z - 0.05), Vec3::new(eye_x - 0.2, eye_y - 0.3, eye_z - 0.05)],
        grips: [Vec3::new(0.165, 0.02, -0.02), Vec3::new(-0.165, 0.02, -0.02)],
        suit: secondary,
    }
}
