use librecorsa_core::physics::*;
use librecorsa_core::track::builder;
fn main() {
    let car_id = std::env::args().nth(1).unwrap_or("lc26".into());
    let kmh: f64 = std::env::args().nth(2).map(|s| s.parse().unwrap()).unwrap_or(165.0);
    let steer: f64 = std::env::args().nth(3).map(|s| s.parse().unwrap()).unwrap_or(0.2);
    let brake: f64 = std::env::args().nth(4).map(|s| s.parse().unwrap()).unwrap_or(0.0);
    let track = builder::build("test_pad").unwrap();
    let car = cars::by_id(&car_id).unwrap();
    let mut setup = CarSetup::baseline(&car);
    if let Ok(b) = std::env::var("BIAS") { setup.brake_bias = b.parse().unwrap(); }
    if std::env::var("ERSOFF").is_ok() { setup.ers_mode = ErsMode::Off; }
    if let Ok(b) = std::env::var("ARBF") { setup.arb_front = b.parse().unwrap(); }
    let mut v = Vehicle::new(car, setup, Assists::default(), Environment::default());
    v.place(&track, 0.0, 0.0);
    v.open_ground = true;
    v.vx = kmh / 3.6;
    for w in v.wheels.iter_mut() { w.omega = v.vx / w.radius; }
    v.gear = 4;
    let mut t = 0.0; let mut thr: f64 = 0.3; let mut k = 0;
    while t < 9.0 {
        let st = steer.min(t * 0.5);
        let lift = t > 5.0;
        let inp = Inputs { throttle: if lift { 0.0 } else { thr }, brake: if lift { brake } else { 0.0 }, steer: st, ..Default::default() };
        v.step(&inp, &track);
        if !lift { thr = (thr + (kmh / 3.6 - v.vx) * 0.002).clamp(0.0, 1.0); }
        t += DT; k += 1;
        if k % 100 == 0 && t > 4.0 {
            let (fs, rs) = v.axle_slip();
            println!("t {:.1} down {:5.0} {:5.0} rh {:.3} {:.3} pitch {:.4} v {:5.1} g {} ay {:5.2} yaw {:.3} beta {:6.3} sF {:.2} sR {:.2} fz {:?} ers {:5.0} te {:4.0} sr {:.3} {:.3} {:.3} {:.3}", t, v.aero.front, v.aero.rear, v.wheels[0].ride_height, v.wheels[2].ride_height, v.pitch, v.speed_kmh(), v.gear, v.ay/9.81, v.yaw_rate, v.slip_angle(), fs, rs,
                v.wheels.iter().map(|w| w.fz as i32).collect::<Vec<_>>(), v.ers_power_w/1000.0, v.engine_torque,
                v.wheels[0].out.slip_ratio, v.wheels[1].out.slip_ratio, v.wheels[2].out.slip_ratio, v.wheels[3].out.slip_ratio);
        }
    }
}
