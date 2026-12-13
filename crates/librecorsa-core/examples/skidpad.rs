use librecorsa_core::physics::*;
use librecorsa_core::track::builder;
fn main() {
    let car_id = std::env::args().nth(1).unwrap_or("road".into());
    let kmh: f64 = std::env::args().nth(2).map(|s| s.parse().unwrap()).unwrap_or(80.0);
    let track = builder::build("test_pad").unwrap();
    for steer in [0.05f64, 0.1, 0.15, 0.2, 0.3, 0.45, 0.6] {
        let car = cars::by_id(&car_id).unwrap();
        let setup = CarSetup::baseline(&car);
        let mut v = Vehicle::new(car, setup, Assists::default(), Environment::default());
        v.place(&track, 0.0, 0.0);
        v.open_ground = true;
        v.vx = kmh / 3.6;
        for w in v.wheels.iter_mut() { w.omega = v.vx / w.radius; }
        v.gear = 3;
        let mut t = 0.0;
        let mut thr: f64 = 0.3;
        while t < 8.0 {
            let st = steer.min(t * 0.5);
            let inp = Inputs { throttle: thr, steer: st, ..Default::default() };
            v.step(&inp, &track);
            // hold speed
            thr = (thr + (kmh / 3.6 - v.vx) * 0.002).clamp(0.0, 1.0);
            // stay on the pad's surface
            
            t += DT;
        }
        let (fs, rs) = v.axle_slip();
        println!("steer {:.2} v {:5.1} ay {:5.2} g yaw {:.3} beta {:6.3} slipF {:.2} slipR {:.2} fz {:?} roll {:.3} camb {:.3} {:.3}", steer, v.speed_kmh(), v.ay / 9.81, v.yaw_rate, v.slip_angle(), fs, rs,
            v.wheels.iter().map(|w| w.fz as i32).collect::<Vec<_>>(), v.roll, v.wheels[0].camber, v.wheels[1].camber);
    }
}
