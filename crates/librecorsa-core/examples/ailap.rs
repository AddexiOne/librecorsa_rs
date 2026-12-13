use librecorsa_core::ai::*;
use librecorsa_core::physics::*;
use librecorsa_core::track::builder;
fn main() {
    let car_id = std::env::args().nth(1).unwrap_or("lc26".into());
    let tid = std::env::args().nth(2).unwrap_or("volt_club".into());
    let secs: f64 = std::env::args().nth(3).map(|s| s.parse().unwrap()).unwrap_or(60.0);
    let track = builder::build(&tid).unwrap();
    let car = cars::by_id(&car_id).unwrap();
    let setup = CarSetup::baseline(&car);
    let mut ai = AiDriver::new(DRIVERS[0].clone(), &track, &car, &setup, 1.0, 7);
    println!("profile lap estimate {:.2}s", ai.profile.lap_time_estimate);
    let mut v = Vehicle::new(car, setup, Assists::default(), Environment::default());
    v.place(&track, 0.0, track.point_at(0.0).racing_line);
    let mut t = 0.0; let mut k = 0;
    while t < secs {
        let inp = ai.drive(&v, &track, &[], DT);
        v.step(&inp, &track);
        if ai.request_reset { println!("RESET at {:.1}", v.s); v.reset_to_track(&track, v.s); }
        t += DT; k += 1;
        if k % 50 == 0 {
            let p = track.point_at(v.s);
            println!("t {:6.1} s {:7.1} lat {:6.2} line {:6.2} w/2 {:5.1} v {:6.1} prof {:6.1} thr {:.2} brk {:.2} st {:5.2} g {} beta {:5.2} yaw {:5.2} off {} sF {:.2} sR {:.2} srR {:.3} {:.3} ers {:.0} tc {:.2} fz {:?}",
                t, v.s, v.lateral, p.racing_line, p.width/2.0, v.speed_kmh(), ai.profile.at(&track, v.s)*3.6, inp.throttle, inp.brake, inp.steer, v.gear, v.slip_angle(), v.yaw_rate, v.wheels_off, v.axle_slip().0, v.axle_slip().1, v.wheels[2].out.slip_ratio, v.wheels[3].out.slip_ratio, v.ers_power_w/1000.0, v.tc_cut, v.wheels.iter().map(|w| w.fz as i32).collect::<Vec<_>>());
        }
    }
}
