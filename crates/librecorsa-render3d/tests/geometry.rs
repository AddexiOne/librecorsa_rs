//! CPU-side checks of the generated geometry: every circuit and every car builds meshes with finite vertices,
//! unit normals and in-range indices, and the meshes sit where the physics puts the car (no GPU needed)
use librecorsa_core::physics::{cars, Compound};
use librecorsa_core::track::builder;
use librecorsa_render3d::mesh::MeshData;
use librecorsa_render3d::{car, from_core, track};

fn check(name: &str, m: &MeshData) {
    assert_eq!(m.idx.len() % 3, 0, "{name}: index count not a multiple of 3");
    let n = m.verts.len() as u32;
    assert!(m.idx.iter().all(|&i| i < n), "{name}: index out of range");
    for v in &m.verts {
        assert!(v.pos.iter().chain(v.uv.iter()).chain(v.color.iter()).all(|x| x.is_finite()), "{name}: non-finite vertex {:?}", v.pos);
        let len = (v.normal[0] * v.normal[0] + v.normal[1] * v.normal[1] + v.normal[2] * v.normal[2]).sqrt();
        assert!((len - 1.0).abs() < 0.02, "{name}: normal of length {len} at {:?}", v.pos);
    }
}

#[test]
fn every_circuit_builds_clean_meshes() {
    for id in builder::BUILT_IN {
        let t = builder::build(id).unwrap();
        let scene = track::build(&t);
        check(&format!("{id} ground"), &scene.ground);
        check(&format!("{id} scenery"), &scene.scenery);
        check(&format!("{id} lamp"), &scene.lamp);
        assert!(!scene.ground.idx.is_empty() && !scene.scenery.idx.is_empty(), "{id}: empty scene");
        assert_eq!(scene.lamps.len(), 5, "{id}: start lights");
        assert!(scene.radius > 50.0 && scene.centre.is_finite(), "{id}: bounds");
    }
}

#[test]
fn every_car_builds_clean_meshes_of_the_right_size() {
    for spec in cars::all() {
        let look = from_core::look(&spec, Compound::Medium, spec.livery, 7);
        let m = car::build(&look);
        for (part, mesh) in [
            ("body", &m.body),
            ("glass", &m.glass),
            ("driver", &m.driver),
            ("front wheel", &m.wheel_front),
            ("rear wheel", &m.wheel_rear),
            ("steering", &m.steering),
            ("brake lights", &m.brake_lights),
            ("flap", &m.flap),
        ] {
            check(&format!("{} {part}", spec.id), mesh);
        }
        assert!(!m.body.idx.is_empty(), "{}: no body", spec.id);
        // The body's extent matches the car's dimensions (within the wings' and mirrors' overhang)
        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
        for v in &m.body.verts {
            for k in 0..3 {
                lo[k] = lo[k].min(v.pos[k]);
                hi[k] = hi[k].max(v.pos[k]);
            }
        }
        let (width, height, length) = (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]);
        assert!((length / look.length - 1.0).abs() < 0.2, "{}: length {length} vs {}", spec.id, look.length);
        assert!(width <= look.width * 1.15 && width > look.width * 0.6, "{}: width {width} vs {}", spec.id, look.width);
        assert!(lo[1] > -0.05 && height > 0.6 && height < 2.0, "{}: height {}..{}", spec.id, lo[1], hi[1]);
        // The driver's eye is inside the car, above the floor and behind the front axle
        let eye = m.cockpit.pos;
        assert!(eye.y > 0.4 && eye.y < hi[1] + 0.05, "{}: eye height {}", spec.id, eye.y);
        assert!(eye.z < look.a() && eye.z > lo[2], "{}: eye at z {}", spec.id, eye.z);
        assert!(eye.x.abs() < look.width / 2.0, "{}: eye at x {}", spec.id, eye.x);
    }
}
