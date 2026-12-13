//! Writes an SVG map of every built-in circuit (road, barriers, racing line, sectors, pit lane) to a folder:
//! `cargo run -p librecorsa-core --example track_svg -- <out_dir>`
use librecorsa_core::track::{builder, Track};
use std::fmt::Write;

fn svg(t: &Track) -> String {
    let pad = 20.0;
    let (mn, mx) = (t.bounds_min, t.bounds_max);
    let (w, h) = (mx.x - mn.x + 2.0 * pad, mx.y - mn.y + 2.0 * pad);
    let tx = |x: f64| x - mn.x + pad;
    let ty = |y: f64| y - mn.y + pad;
    let poly = |f: &dyn Fn(&librecorsa_core::track::TrackSample) -> librecorsa_core::Vec2| {
        let mut s = String::new();
        for smp in &t.samples {
            let p = f(smp);
            write!(s, "{:.1},{:.1} ", tx(p.x), ty(p.y)).unwrap();
        }
        s
    };
    let mut o = format!("<svg xmlns='http://www.w3.org/2000/svg' width='{w:.0}' height='{h:.0}' style='background:#08090D'>");
    o += &format!("<polygon points='{}' fill='none' stroke='#3A4157' stroke-width='1'/>", poly(&|s| s.pos + s.right * -s.wall_left));
    o += &format!("<polygon points='{}' fill='none' stroke='#3A4157' stroke-width='1'/>", poly(&|s| s.pos + s.right * s.wall_right));
    o += &format!("<polygon points='{}' fill='none' stroke='#1B1F2B' stroke-width='{:.1}' stroke-linejoin='round'/>", poly(&|s| s.pos), t.samples[0].width);
    o += &format!("<polygon points='{}' fill='none' stroke='#CCFF00' stroke-width='1'/>", poly(&|s| s.pos + s.right * s.racing_line));
    let p0 = t.samples[0].pos;
    o += &format!("<circle cx='{:.1}' cy='{:.1}' r='6' fill='#FF2A3C'/>", tx(p0.x), ty(p0.y));
    for turn in &t.turns {
        let p = t.point_at(turn.s).pos;
        o += &format!("<text x='{:.1}' y='{:.1}' fill='#F5F7FA' font-size='18'>T{}</text>", tx(p.x) + 8.0, ty(p.y), turn.number);
    }
    o += "</svg>";
    o
}

fn main() {
    let out = std::env::args().nth(1).unwrap_or_else(|| ".".into());
    for id in builder::BUILT_IN {
        match builder::build(id) {
            Ok(t) => {
                std::fs::write(format!("{out}/{id}.svg"), svg(&t)).unwrap();
                println!("{id}: {:.0} m, {} samples, clearance {:.1} m", t.length, t.samples.len(), builder::min_clearance(&t, 150.0));
            }
            Err(e) => println!("{id}: {e}"),
        }
    }
}
