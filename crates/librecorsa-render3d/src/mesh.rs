//! Mesh building: the vertex format every pass shares, and the primitives the circuit and the cars are made from
//! (boxes, cylinders, lathes, lofts, tubes along Catmull-Rom curves, extruded outlines), as three.js' geometries are.

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec2, Vec3};

/// What a surface is drawn as (the shader's `kind`)
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u32)]
pub enum Kind {
    /// Lit with the vertex colour, roughness and metalness
    Plain = 0,
    /// Road asphalt: grain, rubbered line, white edge lines (uv = lateral m, distance m; colour = half width, racing line)
    Asphalt = 1,
    Gravel = 2,
    Grass = 3,
    /// Red (vertex colour) and white kerb stripes along uv.y
    Kerb = 4,
    /// Run-off tarmac, tinted by the vertex colour
    Tarmac = 5,
    /// Car paint: clear coat over the colour
    Paint = 6,
    /// Self-lit (lamps, LEDs, screens): colour times the emissive strength
    Emissive = 7,
    /// Tyre rubber, with the sidewall lettering band
    Rubber = 8,
    /// Glass and visors: dark, glossy
    Glass = 9,
    /// Carbon weave
    Carbon = 10,
    /// The crowd in the stands: a dense field of colours
    Crowd = 11,
    /// Foliage, with a little translucency against the sun
    Leaves = 12,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Debug)]
pub struct Vertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub uv: [f32; 2],
    pub color: [f32; 3],
    /// kind, roughness, metalness, emissive
    pub mat: [f32; 4],
}

impl Vertex {
    pub const ATTRIBS: [wgpu::VertexAttribute; 5] =
        wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Float32x3, 4 => Float32x4];
}

/// A material: how the next primitives are drawn
#[derive(Clone, Copy, Debug)]
pub struct Mat {
    pub kind: Kind,
    pub color: Vec3,
    pub rough: f32,
    pub metal: f32,
    pub emissive: f32,
}

impl Mat {
    pub fn new(kind: Kind, color: Vec3, rough: f32, metal: f32) -> Self {
        Mat { kind, color, rough, metal, emissive: 0.0 }
    }
    pub fn plain(hex: u32, rough: f32, metal: f32) -> Self {
        Mat::new(Kind::Plain, srgb(hex), rough, metal)
    }
    pub fn paint(hex: u32) -> Self {
        Mat::new(Kind::Paint, srgb(hex), 0.32, 0.05)
    }
    pub fn carbon() -> Self {
        Mat::new(Kind::Carbon, srgb(0x16181c), 0.38, 0.1)
    }
    pub fn glow(hex: u32, strength: f32) -> Self {
        Mat { kind: Kind::Emissive, color: srgb(hex), rough: 0.4, metal: 0.0, emissive: strength }
    }
    pub fn with_color(mut self, c: Vec3) -> Self {
        self.color = c;
        self
    }
}

/// An sRGB colour (0xRRGGBB) to linear
pub fn srgb(hex: u32) -> Vec3 {
    let f = |c: u32| {
        let c = c as f32 / 255.0;
        if c <= 0.04045 {
            c / 12.92
        } else {
            ((c + 0.055) / 1.055).powf(2.4)
        }
    };
    Vec3::new(f((hex >> 16) & 255), f((hex >> 8) & 255), f(hex & 255))
}

#[derive(Default, Clone)]
pub struct MeshData {
    pub verts: Vec<Vertex>,
    pub idx: Vec<u32>,
}

/// Builds one mesh; every primitive goes through `xf`, the current transform
pub struct Builder {
    pub data: MeshData,
    pub mat: Mat,
    pub xf: Mat4,
}

impl Default for Builder {
    fn default() -> Self {
        Self::new()
    }
}

impl Builder {
    pub fn new() -> Self {
        Builder { data: MeshData::default(), mat: Mat::plain(0xffffff, 0.5, 0.0), xf: Mat4::IDENTITY }
    }

    pub fn finish(self) -> MeshData {
        self.data
    }

    pub fn set(&mut self, m: Mat) -> &mut Self {
        self.mat = m;
        self
    }

    /// Runs `f` with `t` applied on top of the current transform
    pub fn with<R>(&mut self, t: Mat4, f: impl FnOnce(&mut Self) -> R) -> R {
        let saved = self.xf;
        self.xf = saved * t;
        let r = f(self);
        self.xf = saved;
        r
    }

    pub fn base(&self) -> u32 {
        self.data.verts.len() as u32
    }

    /// Adds a vertex in the builder's local frame (transformed by `xf`)
    pub fn vert(&mut self, p: Vec3, n: Vec3, uv: Vec2) -> u32 {
        let wp = self.xf.transform_point3(p);
        let wn = self.xf.transform_vector3(n).normalize_or_zero();
        self.vert_raw(wp, wn, uv, self.mat.color)
    }

    /// Adds a vertex already in mesh space, with its own colour
    pub fn vert_raw(&mut self, p: Vec3, n: Vec3, uv: Vec2, color: Vec3) -> u32 {
        let m = self.mat;
        self.data.verts.push(Vertex {
            pos: p.to_array(),
            normal: n.to_array(),
            uv: uv.to_array(),
            color: color.to_array(),
            mat: [m.kind as u32 as f32, m.rough, m.metal, m.emissive],
        });
        self.data.verts.len() as u32 - 1
    }

    pub fn tri(&mut self, a: u32, b: u32, c: u32) {
        self.data.idx.extend_from_slice(&[a, b, c]);
    }

    pub fn quad_idx(&mut self, a: u32, b: u32, c: u32, d: u32) {
        self.data.idx.extend_from_slice(&[a, b, c, a, c, d]);
    }

    /// A flat quad, counter-clockwise seen from its front
    pub fn quad(&mut self, a: Vec3, b: Vec3, c: Vec3, d: Vec3) {
        let n = (b - a).cross(d - a).normalize_or_zero();
        let n = if n == Vec3::ZERO { (c - b).cross(a - b).normalize_or_zero() } else { n };
        let i = self.vert(a, n, Vec2::new(0.0, 0.0));
        let j = self.vert(b, n, Vec2::new(1.0, 0.0));
        let k = self.vert(c, n, Vec2::new(1.0, 1.0));
        let l = self.vert(d, n, Vec2::new(0.0, 1.0));
        self.quad_idx(i, j, k, l);
    }

    /// A box centred on `c` with full size `s`, flat faces
    pub fn cuboid(&mut self, c: Vec3, s: Vec3) {
        let h = s * 0.5;
        let p = |x: f32, y: f32, z: f32| c + Vec3::new(x * h.x, y * h.y, z * h.z);
        // +X, -X, +Y, -Y, +Z, -Z
        self.quad(p(1., -1., 1.), p(1., -1., -1.), p(1., 1., -1.), p(1., 1., 1.));
        self.quad(p(-1., -1., -1.), p(-1., -1., 1.), p(-1., 1., 1.), p(-1., 1., -1.));
        self.quad(p(-1., 1., 1.), p(1., 1., 1.), p(1., 1., -1.), p(-1., 1., -1.));
        self.quad(p(-1., -1., -1.), p(1., -1., -1.), p(1., -1., 1.), p(-1., -1., 1.));
        self.quad(p(-1., -1., 1.), p(1., -1., 1.), p(1., 1., 1.), p(-1., 1., 1.));
        self.quad(p(1., -1., -1.), p(-1., -1., -1.), p(-1., 1., -1.), p(1., 1., -1.));
    }

    /// A box with rotations (radians, applied X then Y then Z as three.js' Euler XYZ)
    pub fn cuboid_rot(&mut self, c: Vec3, s: Vec3, rot: Vec3) {
        let t = Mat4::from_translation(c) * euler(rot);
        self.with(t, |b| b.cuboid(Vec3::ZERO, s));
    }

    /// A surface of revolution about +Y: `profile` holds (radius, y) from bottom to top, smooth
    pub fn lathe(&mut self, profile: &[(f32, f32)], segs: usize) {
        let base = self.base();
        let ring = profile.len() as u32;
        // Profile normals, by central differences in the (r, y) plane
        let pn: Vec<Vec2> = (0..profile.len())
            .map(|i| {
                let a = profile[i.saturating_sub(1)];
                let b = profile[(i + 1).min(profile.len() - 1)];
                let d = Vec2::new(b.0 - a.0, b.1 - a.1);
                Vec2::new(d.y, -d.x).normalize_or_zero()
            })
            .collect();
        for s in 0..=segs {
            let a = s as f32 / segs as f32 * std::f32::consts::TAU;
            let (sn, cs) = a.sin_cos();
            for (i, &(r, y)) in profile.iter().enumerate() {
                let n = Vec3::new(pn[i].x * cs, pn[i].y, pn[i].x * sn);
                self.vert(Vec3::new(r * cs, y, r * sn), n, Vec2::new(s as f32 / segs as f32, i as f32 / (ring - 1) as f32));
            }
        }
        for s in 0..segs as u32 {
            for i in 0..ring - 1 {
                let a = base + s * ring + i;
                let b = base + (s + 1) * ring + i;
                self.quad_idx(a, a + 1, b + 1, b);
            }
        }
    }

    /// A cylinder (or cone) along +Y from y = -h/2 to h/2, with caps
    pub fn cylinder(&mut self, r_bottom: f32, r_top: f32, h: f32, segs: usize) {
        let y0 = -0.5 * h;
        let y1 = 0.5 * h;
        let base = self.base();
        let slope = (r_bottom - r_top) / h;
        for s in 0..=segs {
            let a = s as f32 / segs as f32 * std::f32::consts::TAU;
            let (sn, cs) = a.sin_cos();
            let n = Vec3::new(cs, slope, sn).normalize();
            let u = s as f32 / segs as f32;
            self.vert(Vec3::new(r_bottom * cs, y0, r_bottom * sn), n, Vec2::new(u, 0.0));
            self.vert(Vec3::new(r_top * cs, y1, r_top * sn), n, Vec2::new(u, 1.0));
        }
        for s in 0..segs as u32 {
            let a = base + s * 2;
            self.quad_idx(a, a + 1, a + 3, a + 2);
        }
        self.disc(y1, r_top, segs, true);
        self.disc(y0, r_bottom, segs, false);
    }

    /// A flat disc at height `y`, facing +Y (`up`) or -Y
    pub fn disc(&mut self, y: f32, r: f32, segs: usize, up: bool) {
        if r <= 0.0 {
            return;
        }
        let n = if up { Vec3::Y } else { Vec3::NEG_Y };
        let c = self.vert(Vec3::new(0.0, y, 0.0), n, Vec2::splat(0.5));
        let first = self.base();
        for s in 0..=segs {
            let a = s as f32 / segs as f32 * std::f32::consts::TAU;
            let (sn, cs) = a.sin_cos();
            self.vert(Vec3::new(r * cs, y, r * sn), n, Vec2::new(0.5 + 0.5 * cs, 0.5 + 0.5 * sn));
        }
        for s in 0..segs as u32 {
            if up {
                self.tri(c, first + s + 1, first + s);
            } else {
                self.tri(c, first + s, first + s + 1);
            }
        }
    }

    /// A flat ring (annulus) at height `y` facing +Y
    pub fn ring(&mut self, y: f32, r0: f32, r1: f32, segs: usize, up: bool) {
        let n = if up { Vec3::Y } else { Vec3::NEG_Y };
        let base = self.base();
        for s in 0..=segs {
            let a = s as f32 / segs as f32 * std::f32::consts::TAU;
            let (sn, cs) = a.sin_cos();
            self.vert(Vec3::new(r0 * cs, y, r0 * sn), n, Vec2::new(s as f32 / segs as f32, 0.0));
            self.vert(Vec3::new(r1 * cs, y, r1 * sn), n, Vec2::new(s as f32 / segs as f32, 1.0));
        }
        for s in 0..segs as u32 {
            let a = base + s * 2;
            if up {
                self.quad_idx(a, a + 2, a + 3, a + 1);
            } else {
                self.quad_idx(a, a + 1, a + 3, a + 2);
            }
        }
    }

    /// A UV sphere, or an ellipsoid with radii `r`
    pub fn ellipsoid(&mut self, c: Vec3, r: Vec3, segs: usize, rings: usize) {
        let base = self.base();
        for j in 0..=rings {
            let v = j as f32 / rings as f32;
            let phi = v * std::f32::consts::PI;
            for i in 0..=segs {
                let u = i as f32 / segs as f32;
                let th = u * std::f32::consts::TAU;
                let d = Vec3::new(phi.sin() * th.cos(), phi.cos(), phi.sin() * th.sin());
                let n = (d / r).normalize();
                self.vert(c + d * r, n, Vec2::new(u, v));
            }
        }
        let w = segs as u32 + 1;
        for j in 0..rings as u32 {
            for i in 0..segs as u32 {
                let a = base + j * w + i;
                self.quad_idx(a, a + 1, a + w + 1, a + w);
            }
        }
    }

    /// A smooth loft through rings of points (each ring closed, all of the same count), with flat end caps.
    /// Rings run along the body; each ring's points wind counter-clockwise seen from the ring's forward side.
    pub fn loft(&mut self, rings: &[Vec<Vec3>], caps: bool) {
        let n = rings[0].len();
        let base = self.base();
        let start_idx = self.data.idx.len();
        for (ri, ring) in rings.iter().enumerate() {
            for (j, p) in ring.iter().enumerate() {
                self.vert(*p, Vec3::ZERO, Vec2::new(j as f32 / n as f32, ri as f32 / (rings.len() - 1) as f32));
            }
        }
        for ri in 0..rings.len() as u32 - 1 {
            for j in 0..n as u32 {
                let jn = (j + 1) % n as u32;
                let a = base + ri * n as u32 + j;
                let b = base + ri * n as u32 + jn;
                let c = base + (ri + 1) * n as u32 + jn;
                let d = base + (ri + 1) * n as u32 + j;
                self.quad_idx(a, d, c, b);
            }
        }
        self.smooth_normals(base, start_idx);
        // Whatever the rings' winding, the normals face out of the body
        let verts = &self.data.verts[base as usize..];
        let centroid: Vec3 = verts.iter().map(|v| Vec3::from(v.pos)).sum::<Vec3>() / verts.len().max(1) as f32;
        let facing: f32 = verts.iter().map(|v| Vec3::from(v.normal).dot(Vec3::from(v.pos) - centroid)).sum();
        if facing < 0.0 {
            for v in &mut self.data.verts[base as usize..] {
                v.normal = (-Vec3::from(v.normal)).to_array();
            }
        }
        if caps {
            for ri in [0usize, rings.len() - 1] {
                let ring = &rings[ri];
                let c: Vec3 = ring.iter().copied().sum::<Vec3>() / n as f32;
                let mut nrm = Vec3::ZERO;
                for j in 0..n {
                    nrm += (ring[j] - c).cross(ring[(j + 1) % n] - c);
                }
                let wc = self.xf.transform_point3(c);
                let wn = self.xf.transform_vector3(nrm);
                let flip = wn.dot(wc - centroid) < 0.0;
                let nrm = if flip { -nrm } else { nrm }.normalize_or_zero();
                let ci = self.vert(c, nrm, Vec2::splat(0.5));
                let first = self.base();
                for p in ring {
                    self.vert(*p, nrm, Vec2::splat(0.5));
                }
                for j in 0..n as u32 {
                    let jn = (j + 1) % n as u32;
                    if flip {
                        self.tri(ci, first + jn, first + j);
                    } else {
                        self.tri(ci, first + j, first + jn);
                    }
                }
            }
        }
    }

    /// Area-weighted vertex normals for the triangles added since `idx_start`, over vertices from `vert_start`.
    /// Vertices are in mesh space already (the loft transforms them on the way in).
    pub fn smooth_normals(&mut self, vert_start: u32, idx_start: usize) {
        let vs = vert_start as usize;
        let mut acc = vec![Vec3::ZERO; self.data.verts.len() - vs];
        for t in self.data.idx[idx_start..].chunks(3) {
            let p = |i: u32| Vec3::from(self.data.verts[i as usize].pos);
            let n = (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0]));
            for &i in t {
                if i as usize >= vs {
                    acc[i as usize - vs] += n;
                }
            }
        }
        for (k, n) in acc.into_iter().enumerate() {
            self.data.verts[vs + k].normal = n.normalize_or_zero().to_array();
        }
    }

    /// A tube of radius `r` along a Catmull-Rom curve through `pts`
    pub fn tube(&mut self, pts: &[Vec3], r: f32, steps: usize, radial: usize) {
        let path: Vec<Vec3> = (0..=steps).map(|i| catmull_rom(pts, i as f32 / steps as f32)).collect();
        let base = self.base();
        let mut prev_n = Vec3::Y;
        for (i, p) in path.iter().enumerate() {
            let t = (path[(i + 1).min(steps)] - path[i.saturating_sub(1)]).normalize_or_zero();
            // Parallel transport of the frame keeps the tube from twisting
            let mut n = (prev_n - t * prev_n.dot(t)).normalize_or_zero();
            if n == Vec3::ZERO {
                n = t.any_orthonormal_vector();
            }
            prev_n = n;
            let bn = t.cross(n);
            for k in 0..=radial {
                let a = k as f32 / radial as f32 * std::f32::consts::TAU;
                let d = n * a.cos() + bn * a.sin();
                self.vert(*p + d * r, d, Vec2::new(i as f32 / steps as f32, k as f32 / radial as f32));
            }
        }
        let w = radial as u32 + 1;
        for i in 0..steps as u32 {
            for k in 0..radial as u32 {
                let a = base + i * w + k;
                self.quad_idx(a, a + w, a + w + 1, a + 1);
            }
        }
    }

    /// A 2D outline (x, y; counter-clockwise) extruded along Z from -depth/2 to depth/2.
    /// The faces are fan-triangulated, so the outline should be star-shaped about its centroid.
    pub fn extrude(&mut self, outline: &[Vec2], depth: f32) {
        let n = outline.len();
        let z0 = -0.5 * depth;
        let z1 = 0.5 * depth;
        let c: Vec2 = outline.iter().copied().sum::<Vec2>() / n as f32;
        for (z, nz) in [(z1, 1.0f32), (z0, -1.0)] {
            let nrm = Vec3::new(0.0, 0.0, nz);
            let ci = self.vert(c.extend(z), nrm, Vec2::splat(0.5));
            let first = self.base();
            for p in outline {
                self.vert(p.extend(z), nrm, *p);
            }
            for j in 0..n as u32 {
                let jn = (j + 1) % n as u32;
                if nz > 0.0 {
                    self.tri(ci, first + j, first + jn);
                } else {
                    self.tri(ci, first + jn, first + j);
                }
            }
        }
        for j in 0..n {
            let a = outline[j];
            let b = outline[(j + 1) % n];
            self.quad(a.extend(z0), b.extend(z0), b.extend(z1), a.extend(z1));
        }
    }

    /// Appends another mesh (already in this mesh's space)
    pub fn append(&mut self, other: &MeshData) {
        let base = self.base();
        self.data.verts.extend_from_slice(&other.verts);
        self.data.idx.extend(other.idx.iter().map(|i| i + base));
    }
}

/// three.js' Euler XYZ order as a matrix
pub fn euler(r: Vec3) -> Mat4 {
    Mat4::from_rotation_x(r.x) * Mat4::from_rotation_y(r.y) * Mat4::from_rotation_z(r.z)
}

/// A centripetal-free (uniform) Catmull-Rom curve through `pts` at t in 0..1, clamped at the ends
pub fn catmull_rom(pts: &[Vec3], t: f32) -> Vec3 {
    let n = pts.len();
    let f = t.clamp(0.0, 1.0) * (n - 1) as f32;
    let i = (f.floor() as usize).min(n - 2);
    let u = f - i as f32;
    let p0 = pts[i.saturating_sub(1)];
    let p1 = pts[i];
    let p2 = pts[i + 1];
    let p3 = pts[(i + 2).min(n - 1)];
    let u2 = u * u;
    let u3 = u2 * u;
    0.5 * ((2.0 * p1) + (p2 - p0) * u + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * u2 + (3.0 * p1 - p0 - 3.0 * p2 + p3) * u3)
}
