//! Renders a few frames off screen to PNG files: `cargo run -p librecorsa-render3d --example shot -- <car> <track> <secs> <out-prefix>`
use librecorsa_core::ai::*;
use librecorsa_core::physics::*;
use librecorsa_core::track::builder;
use librecorsa_render3d::{from_core, Camera3d, Onboard, Renderer, Scene3d};

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let car_id = args.get(1).cloned().unwrap_or("lc26".into());
    let tid = args.get(2).cloned().unwrap_or("volt_club".into());
    let secs: f64 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(8.0);
    let prefix = args.get(4).cloned().unwrap_or("shot".into());
    let (w, h) = (1280u32, 720u32);
    let track = builder::build(&tid).map_err(|e| anyhow::anyhow!(e))?;
    let car = cars::by_id(&car_id).unwrap();
    let mut vs = Vec::new();
    let mut ais = Vec::new();
    for k in 0..4 {
        let setup = CarSetup::baseline(&car);
        let ai = AiDriver::new(DRIVERS[k].clone(), &track, &car, &setup, 1.0, 7 + k as u32);
        let mut v = Vehicle::new(car.clone(), setup, Assists::default(), Environment::default());
        let g = &track.grid[k.min(track.grid.len() - 1)];
        v.place(&track, g.s, g.lateral);
        vs.push(v);
        ais.push(ai);
    }
    let mut spins = vec![[0f32; 4]; vs.len()];
    let mut t = 0.0;
    let mut steer = vec![0f32; vs.len()];
    while t < secs {
        for i in 0..vs.len() {
            let inp = ais[i].drive(&vs[i], &track, &[], DT);
            steer[i] = inp.steer as f32;
            vs[i].step(&inp, &track);
            for (k, wh) in vs[i].wheels.iter().enumerate() {
                spins[i][k] += (wh.omega * DT) as f32;
            }
        }
        t += DT;
    }
    let mut r = Renderer::new()?;
    eprintln!("adapter: {} msaa {}", r.adapter_name, r.samples());
    r.set_track(&track);
    let liveries = [car.livery, [0xff2a3c, 0x111111, 0xf5f7fa], [0x00e5ff, 0x08090d, 0xffffff], [0xff8a00, 0x1a1a1a, 0xffffff]];
    let poses: Vec<_> = vs
        .iter()
        .enumerate()
        .map(|(i, v)| from_core::pose(v, &track, from_core::look(&v.spec, v.setup.compound, liveries[i % 4], 7 + i as u32 * 11), spins[i], steer[i]))
        .collect();
    let cams = [
        ("cockpit", Camera3d::Onboard { car: 0, mount: Onboard::Cockpit, head: glam::Vec3::ZERO, look_yaw: 0.0 }),
        ("tcam", Camera3d::Onboard { car: 0, mount: Onboard::TCam, head: glam::Vec3::ZERO, look_yaw: 0.0 }),
        ("chase", Camera3d::Chase { car: 0, yaw: poses[0].heading, dist: 6.5, height: 1.6 }),
        ("side", Camera3d::Free { eye: poses[1].pos + glam::Vec3::new(3.5, 1.2, 3.0), target: poses[1].pos + glam::Vec3::Y * 0.4, fov_deg: 45.0 }),
    ];
    for (name, cam) in cams {
        let started = std::time::Instant::now();
        let bgra = r.render(&Scene3d { cars: &poses, camera: cam, lights: 3, time: t as f32 }, w, h)?;
        let ms = started.elapsed().as_secs_f64() * 1000.0;
        let mut rgba = bgra.clone();
        for px in rgba.chunks_mut(4) {
            px.swap(0, 2);
        }
        let img = image::RgbaImage::from_raw(w, h, rgba).unwrap();
        let path = format!("{prefix}-{name}.png");
        img.save(&path)?;
        eprintln!("{path} in {ms:.0} ms");
    }
    Ok(())
}
