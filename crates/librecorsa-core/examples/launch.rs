use librecorsa_core::physics::*;
use librecorsa_core::track::builder;
fn main() {
    let id = std::env::args().nth(1).unwrap_or("lc26".into());
    let track = builder::build("test_pad").unwrap();
    let car = cars::by_id(&id).unwrap();
    let setup = CarSetup::baseline(&car);
    let mut v = Vehicle::new(car, setup, Assists::default(), Environment::default());
    v.place(&track, 0.0, 0.0);
    let mut t = 0.0;
    let mut k = 0;
    while t < 30.0 {
        v.step(&Inputs { throttle: 1.0, ..Default::default() }, &track);
        v.pos = track.point_at(0.0).pos; v.heading = track.point_at(0.0).heading(); v.s = 0.0; v.yaw_rate = 0.0; v.vy = 0.0;
        t += DT; k += 1;
        if k % 50 == 0 && (t < 5.0 || k % 1000 == 0) {
            let w = &v.wheels;
            println!("t {:5.2} v {:6.1} g {} rpm {:6.0} lock {} cap {:6.0} te {:5.0} ers {:5.0} tc {:.2} sr {:.3} {:.3} fzR {:5.0} fzF {:5.0} rh {:.3} {:.3} down {:5.0} drag {:5.0} soc {:.2}",
                t, v.speed_kmh(), v.gear, v.rpm(), v.clutch_locked as u8, 0.0, v.engine_torque, v.ers_power_w/1000.0, v.tc_cut, w[2].out.slip_ratio, w[3].out.slip_ratio, w[2].fz, w[0].fz, w[0].ride_height, w[2].ride_height, v.aero.down, v.aero.drag, v.ers_soc());
        }
    }
}
