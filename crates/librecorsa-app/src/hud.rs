//! The in-race HUD ("Blade" hard plates, `docs/DESIGN.md` §8): position and standings top left, lap timing and
//! sectors top right, flags, start lights and race messages top centre, the dash (revs, speed, gear, pedals and
//! system states) bottom centre, the car's tyres, brakes, energy and fuel bottom right, and the minimap, g-meter and
//! input trace bottom left. Everything here is read-only; the pause menu and buttons live in `app.rs`.

use crate::drive::Drive;
use crate::theme::*;
use crate::view::{paint_map, MapDot, TrackGeo};
use gpui::prelude::*;
use gpui::*;
use librecorsa_core::ai::PitPhase;
use librecorsa_core::physics::{CarClass, Vehicle};

use librecorsa_core::race::{EventKind, Flag, Gap, Phase, Session, SessionKind};
use librecorsa_core::units::{self, Units};
use std::rc::Rc;

/// The whole HUD layer for a frame
pub fn hud(d: &Drive) -> Div {
    let s = &d.session;
    let k = d.settings.hud_scale as f32;
    let z = move |v: f32| px(v * k);
    let mut root = div().absolute().inset_0().font_family(MONO);
    if d.demo {
        return root;
    }
    if d.replay.is_some() {
        return root.child(replay_bar(d));
    }
    if d.hud {
        root = root
            .child(div().absolute().top(z(20.0)).left(z(20.0)).flex().flex_col().gap(z(8.0)).child(position_plate(s, z)).when(d.board, |e| e.child(board(s, z))))
            .child(div().absolute().top(z(20.0)).right(z(20.0)).flex().flex_col().items_end().gap(z(8.0)).child(timing_plate(s, z)))
            .child(div().absolute().bottom(z(18.0)).left_0().right_0().flex().justify_center().child(dash(d, z)))
            .child(div().absolute().bottom(z(18.0)).right(z(20.0)).child(car_plate(&s.player().vehicle, d.settings.units, s, z)))
            .child(
                div()
                    .absolute()
                    .bottom(z(18.0))
                    .left(z(20.0))
                    .flex()
                    .flex_col()
                    .gap(z(8.0))
                    .when(d.settings.show_inputs, |e| e.child(inputs_plate(d, z)))
                    .when(d.settings.show_minimap, |e| e.child(minimap(d.geo.clone(), d.map_dots(), z(230.0)))),
            )
            .when(d.settings.show_telemetry, |e| e.child(div().absolute().top(z(250.0)).right(z(20.0)).child(telemetry(d, z))));
    }
    root = root.child(div().absolute().top(z(20.0)).left_0().right_0().flex().flex_col().items_center().gap(z(10.0)).child(centre_stack(d, z)));
    if d.help {
        root = root.child(help_overlay());
    }
    root
}

fn gap_text(g: Gap) -> String {
    match g {
        Gap::None => String::new(),
        Gap::Time(t) => format!("+{t:.3}"),
        Gap::Laps(n) => format!("+{n} L"),
    }
}

fn session_badge(kind: SessionKind) -> Div {
    let col = match kind {
        SessionKind::Race => VOLT,
        SessionKind::Qualifying => PURPLE,
        SessionKind::TimeTrial => CYAN,
        SessionKind::Practice => FOG,
    };
    badge(kind.label(), col, 16.0)
}

// ── Top left ───────────────────────────────────────────────────────────────────────────────────────────────────────

fn position_plate(s: &Session, z: impl Fn(f32) -> Pixels + Copy) -> Div {
    let p = s.player();
    let n = s.cars.len();
    let mut row = plate().flex().items_center().gap(z(16.0)).px(z(14.0)).py(z(10.0));
    if n > 1 {
        row = row.child(
            div().flex().flex_col().child(hud_label("Pos")).child(
                div()
                    .flex()
                    .items_end()
                    .child(display(34.0, format!("P{}", p.position)).text_color(hex(CHALK)).text_size(z(34.0)))
                    .child(mono(14.0, FontWeight::BOLD).text_color(hex(SLATE)).text_size(z(14.0)).pb(z(4.0)).child(format!("/{n}"))),
            ),
        );
    }
    let lap = match s.total_laps() {
        Some(t) => format!("{}/{}", s.player_lap(), t),
        None => format!("{}", s.player_lap()),
    };
    row = row.child(div().flex().flex_col().child(hud_label("Lap")).child(data(22.0, lap).text_size(z(22.0))));
    if let Some(left) = s.time_left() {
        row = row.child(div().flex().flex_col().child(hud_label("Left")).child(data(22.0, units::clock(left)).text_size(z(22.0))));
    } else if s.config.kind == SessionKind::Race {
        row = row.child(div().flex().flex_col().child(hud_label("Race")).child(data(22.0, units::clock(s.race_time)).text_size(z(22.0))));
    }
    row.child(div().flex().flex_col().gap(z(4.0)).child(session_badge(s.config.kind)).when(p.penalty_s > 0.0, |e| e.child(badge(format!("+{:.0}s pen", p.penalty_s), CRIMSON, 16.0))))
}

fn board(s: &Session, z: impl Fn(f32) -> Pixels + Copy) -> Div {
    let order = s.standings();
    let race = s.config.kind == SessionKind::Race;
    let fastest = s.fastest_lap.map(|f| f.0);
    let mut col = plate().flex().flex_col().py(z(6.0)).w(z(236.0));
    // With many cars, show the top three and the player's neighbours
    let pi = order.iter().position(|&i| i == s.player).unwrap_or(0);
    let shown: Vec<usize> = (0..order.len()).filter(|&k| order.len() <= 12 || k < 3 || (k as i64 - pi as i64).abs() <= 3).collect();
    let mut last = None;
    for k in shown {
        if let Some(l) = last {
            if k > l + 1 {
                col = col.child(div().h(z(6.0)).mx(z(10.0)).border_b_1().border_color(hex(LINE)));
            }
        }
        last = Some(k);
        let c = &s.cars[order[k]];
        let right = if race {
            if k == 0 {
                if c.finished {
                    "Finished".to_string()
                } else {
                    "Leader".to_string()
                }
            } else {
                gap_text(c.gap_leader)
            }
        } else {
            c.best_lap.map(units::lap_time).unwrap_or_else(|| "No time".into())
        };
        let in_pit = c.ai.as_ref().map(|a| !matches!(a.pit, PitPhase::None | PitPhase::Requested)).unwrap_or(false);
        let mut r = div()
            .h(z(22.0))
            .px(z(10.0))
            .flex()
            .items_center()
            .gap(z(8.0))
            .child(mono(11.0, FontWeight::BOLD).text_size(z(11.0)).w(z(18.0)).text_color(hex(if c.is_player { VOLT } else { FOG })).child(format!("{}", k + 1)))
            .child(div().w(z(3.0)).h(z(14.0)).bg(hex(c.color)))
            .child(mono(12.0, FontWeight::BOLD).text_size(z(12.0)).w(z(40.0)).text_color(hex(CHALK)).child(c.code.clone()))
            .child(compound_badge(c.vehicle.setup.compound, (13.0 * 1.0f32).max(10.0)))
            .child(div().flex_1())
            .when(in_pit, |e| e.child(badge("Pit", AMBER, 16.0)))
            .when(fastest == Some(order[k]), |e| e.child(div().size(z(6.0)).rounded(z(3.0)).bg(hex(PURPLE))))
            .when(c.retired, |e| e.child(badge("Out", CRIMSON, 16.0)))
            .child(mono(11.0, FontWeight::SEMIBOLD).text_size(z(11.0)).text_color(hex(if c.finished { CHALK } else { SLATE })).child(right));
        if c.is_player {
            r = r.bg(hexa(VOLT, 0.1)).border_l_2().border_color(hex(VOLT));
        }
        col = col.child(r);
    }
    col
}

// ── Top right ──────────────────────────────────────────────────────────────────────────────────────────────────────

fn timing_plate(s: &Session, z: impl Fn(f32) -> Pixels + Copy) -> Div {
    let p = s.player();
    let running = s.lights_out() || s.config.kind != SessionKind::Race;
    let lap_t = if running { p.current_lap_time(s.time) } else { 0.0 };
    let valid = p.lap_valid;
    let best_overall: Vec<Option<f64>> = (0..s.track.sectors.len().max(1))
        .map(|i| s.cars.iter().filter_map(|c| c.best_sectors.get(i).copied().flatten()).fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.min(b)))))
        .collect();
    let mut sectors = div().flex().gap(z(4.0));
    for i in 0..s.track.sectors.len().max(1) {
        let (txt, col, fg) = if let Some(&t) = p.current_sectors.get(i) {
            let pb = p.best_sectors.get(i).copied().flatten();
            let ob = best_overall.get(i).copied().flatten();
            let col = if ob.is_some_and(|b| t <= b + 1e-6) {
                BEST
            } else if pb.is_some_and(|b| t <= b + 1e-6) {
                GAIN
            } else {
                CAUTION
            };
            (units::sector_time(t), col, VOID)
        } else if i == p.current_sectors.len() && running {
            (units::sector_time(s.time - p.sector_start), LINE, FOG)
        } else {
            ("—".to_string(), TITANIUM, DIM)
        };
        sectors = sectors.child(
            div()
                .w(z(72.0))
                .h(z(26.0))
                .flex()
                .flex_col()
                .justify_center()
                .px(z(6.0))
                .bg(hex(col))
                .child(mono(8.0, FontWeight::BOLD).text_size(z(8.0)).text_color(hexa(fg, 0.7)).child(format!("S{}", i + 1)))
                .child(mono(11.0, FontWeight::BOLD).text_size(z(11.0)).text_color(hex(fg)).child(txt)),
        );
    }
    let delta = s.live_delta();
    plate()
        .flex()
        .flex_col()
        .gap(z(6.0))
        .px(z(14.0))
        .py(z(10.0))
        .child(
            div()
                .flex()
                .items_center()
                .gap(z(10.0))
                .child(hud_label("Lap time"))
                .child(div().flex_1())
                .when(!valid, |e| e.child(badge("Invalid", CRIMSON, 16.0)))
                .when_some(delta, |e, d| e.child(badge(units::delta(d), if d <= 0.0 { GAIN } else { LOSS }, 16.0))),
        )
        .child(mono(32.0, FontWeight::EXTRA_BOLD).text_size(z(32.0)).text_color(hex(if valid { CHALK } else { 0xFF8A94 })).child(units::lap_time(lap_t)))
        .child(
            div()
                .flex()
                .gap(z(18.0))
                .child(div().flex().flex_col().child(hud_label("Last")).child(data(13.0, p.last_lap.map(units::lap_time).unwrap_or_else(|| "-:--.---".into())).text_size(z(13.0))))
                .child(
                    div().flex().flex_col().child(hud_label("Best")).child(
                        mono(13.0, FontWeight::BOLD)
                            .text_size(z(13.0))
                            .text_color(hex(if s.fastest_lap.map(|f| f.0) == Some(s.player) { PURPLE } else { GREEN }))
                            .child(p.best_lap.map(units::lap_time).unwrap_or_else(|| "-:--.---".into())),
                    ),
                )
                .when_some(s.fastest_lap, |e, (who, t)| {
                    e.child(div().flex().flex_col().child(hud_label("Fastest")).child(
                        mono(13.0, FontWeight::BOLD).text_size(z(13.0)).text_color(hex(PURPLE)).child(format!("{} {}", s.cars[who].code, units::lap_time(t))),
                    ))
                }),
        )
        .child(sectors)
}

// ── Top centre ─────────────────────────────────────────────────────────────────────────────────────────────────────

fn centre_stack(d: &Drive, z: impl Fn(f32) -> Pixels + Copy) -> Div {
    let s = &d.session;
    let mut col = div().flex().flex_col().items_center().gap(z(8.0));
    // Start lights
    match s.phase {
        Phase::Grid(_) | Phase::Lights { .. } => {
            let lit = if let Phase::Lights { lit, .. } = s.phase { lit } else { 0 };
            let mut row = plate().flex().gap(z(10.0)).p(z(12.0));
            for i in 0..5u8 {
                let on = i < lit;
                row = row.child(
                    div()
                        .flex()
                        .flex_col()
                        .gap(z(6.0))
                        .p(z(5.0))
                        .bg(hex(0x050608))
                        .child(div().size(z(26.0)).rounded(z(13.0)).bg(hex(0x1A1C22)))
                        .child(div().size(z(26.0)).rounded(z(13.0)).bg(if on { hex(CRIMSON) } else { hex(0x2A0C10) }).when(on, |e| e.shadow_md())),
                );
            }
            col = col.child(row);
            if matches!(s.phase, Phase::Grid(_)) {
                col = col.child(plate().px(z(12.0)).py(z(6.0)).child(hud_label("Hold the brake · lights soon")));
            }
        }
        _ => {
            if s.config.kind == SessionKind::Race && s.race_time < 1.6 && s.race_time > 0.0 {
                col = col.child(display(44.0, "Go").text_size(z(44.0)).text_color(hex(GREEN)));
            }
        }
    }
    // Flags
    let flag = match s.flag {
        Flag::Yellow => Some((AMBER, format!("Yellow flag · sector {}", s.yellow_sector.unwrap_or(1)))),
        Flag::Blue => Some((AZURE, "Blue flag · let the leader by".to_string())),
        Flag::Chequered => Some((CHALK, "Chequered flag".to_string())),
        Flag::Green => None,
    };
    if let Some((c, t)) = flag {
        col = col.child(
            div()
                .flex()
                .items_center()
                .gap(z(10.0))
                .px(z(16.0))
                .py(z(7.0))
                .bg(hexa(c, 0.18))
                .border_1()
                .border_color(hex(c))
                .child(div().size(z(12.0)).bg(hex(c)))
                .child(mono(12.0, FontWeight::BOLD).text_size(z(12.0)).text_color(hex(c)).child(caps(&t))),
        );
    }
    // Race messages
    let p = s.player();
    if d.wrong_way() {
        col = col.child(display(34.0, "Wrong way").text_size(z(34.0)).text_color(hex(CRIMSON)));
    }
    if p.finished {
        let txt = if s.cars.len() > 1 { format!("Finished P{}", p.position) } else { "Finished".to_string() };
        col = col.child(plate().px(z(18.0)).py(z(8.0)).child(display(34.0, txt).text_size(z(34.0)).text_color(hex(VOLT))));
    }
    if d.pit_limiter {
        col = col.child(badge("Pit limiter", AMBER, 24.0));
    }
    if d.autopilot.is_some() {
        col = col.child(badge("Autopilot · O to drive", CYAN, 24.0));
    }
    for e in s.recent_events(6.0).filter(|e| e.car.is_none_or(|c| c == s.player) || matches!(e.kind, EventKind::Best | EventKind::Overtake)).collect::<Vec<_>>().into_iter().rev().take(3) {
        let c = match e.kind {
            EventKind::Info => INFO,
            EventKind::Best => PURPLE,
            EventKind::Warning => AMBER,
            EventKind::Penalty => CRIMSON,
            EventKind::Overtake => GREEN,
        };
        col = col.child(
            plate()
                .flex()
                .items_center()
                .gap(z(8.0))
                .px(z(12.0))
                .py(z(6.0))
                .border_l_2()
                .border_color(hex(c))
                .child(ui(13.0, FontWeight::SEMIBOLD).text_size(z(13.0)).text_color(hex(CHALK)).child(e.text.clone())),
        );
    }
    if let Some((t, at)) = &d.toast {
        if s.time - at < 1.8 {
            col = col.child(plate().px(z(12.0)).py(z(6.0)).child(ui(13.0, FontWeight::SEMIBOLD).text_size(z(13.0)).text_color(hex(FOG)).child(t.clone())));
        }
    }
    col
}

// ── Bottom centre: the dash ────────────────────────────────────────────────────────────────────────────────────────

fn dash(d: &Drive, z: impl Fn(f32) -> Pixels + Copy) -> Div {
    let v = &d.session.player().vehicle;
    let units = d.settings.units;
    let rpm = v.rpm();
    let limiter = v.spec.engine.limiter_rpm;
    let frac = (rpm / limiter).clamp(0.0, 1.0) as f32;
    let shift = v.shift_light() as f32;
    let flash = shift >= 0.999 && ((d.session.time * 8.0) as i64) % 2 == 0;
    let segs = 20;
    let mut bar = div().flex().gap(z(3.0));
    for i in 0..segs {
        let f = (i as f32 + 0.5) / segs as f32;
        let on = f <= frac;
        let col = if flash {
            PURPLE
        } else if f > 0.92 {
            CRIMSON
        } else if f > 0.78 {
            AMBER
        } else {
            GREEN
        };
        bar = bar.child(div().w(z(15.0)).h(z(9.0)).bg(if on { hex(col) } else { hex(0x1A1D25) }));
    }
    let gear = match v.gear {
        g if g < 0 => "R".to_string(),
        0 => "N".to_string(),
        g => g.to_string(),
    };
    let speed = units.speed(v.speed()).round() as i64;
    let mut states = div().flex().gap(z(6.0)).h(z(16.0));
    let flag = |on: bool, text: &str, col: u32| if on { badge(text, col, 16.0) } else { badge(text, DIM, 16.0).opacity(0.45) };
    states = states
        .child(flag(v.tc_active, &format!("TC {}", v.setup.tc), AMBER))
        .child(flag(v.abs_active, &format!("ABS {}", v.setup.abs), AMBER))
        .child(flag(v.limiter_cut || d.pit_limiter, "LIM", CRIMSON));
    if v.spec.ers.is_some() {
        states = states.child(flag(v.overtake_active, "OVT", CYAN));
    }
    if !matches!(v.spec.active_aero, librecorsa_core::physics::spec::ActiveAeroKind::None) {
        states = states.child(flag(v.x_blend > 0.5, if matches!(v.spec.active_aero, librecorsa_core::physics::spec::ActiveAeroKind::Drs) { "DRS" } else { "X-MODE" }, GREEN));
    }
    let pedals = div()
        .flex()
        .items_end()
        .gap(z(5.0))
        .h(z(64.0))
        .child(pedal(if v.clutch_locked { 0.0 } else { 1.0 }, CYAN, z))
        .child(pedal(v.brake_applied as f32, CRIMSON, z))
        .child(pedal(v.throttle_applied as f32, GREEN, z));
    let steer = (v.steer_angle / v.spec.max_steer_rad).clamp(-1.0, 1.0) as f32;
    plate()
        .flex()
        .flex_col()
        .items_center()
        .gap(z(8.0))
        .px(z(18.0))
        .py(z(12.0))
        .child(bar)
        .child(
            div()
                .flex()
                .items_center()
                .gap(z(18.0))
                .child(pedals)
                .child(
                    div()
                        .flex()
                        .flex_col()
                        .items_end()
                        .w(z(150.0))
                        .child(mono(58.0, FontWeight::EXTRA_BOLD).text_size(z(58.0)).line_height(z(58.0)).text_color(hex(CHALK)).child(format!("{speed}")))
                        .child(hud_label(units.speed_label())),
                )
                .child(
                    div()
                        .w(z(70.0))
                        .h(z(78.0))
                        .bg(hex(VOLT))
                        .flex()
                        .items_center()
                        .justify_center()
                        .child(display(60.0, gear).text_size(z(60.0)).line_height(z(60.0)).text_color(hex(VOID))),
                )
                .child(
                    div()
                        .flex()
                        .flex_col()
                        .w(z(150.0))
                        .gap(z(4.0))
                        .child(div().flex().items_end().gap(z(6.0)).child(data(20.0, format!("{:.0}", rpm)).text_size(z(20.0))).child(hud_label("rpm")))
                        .child(states)
                        .child(steer_bar(steer, z)),
                ),
        )
}

fn pedal(v: f32, color: u32, z: impl Fn(f32) -> Pixels + Copy) -> Div {
    let v = v.clamp(0.0, 1.0);
    div().w(z(9.0)).h(z(64.0)).bg(hex(0x1A1D25)).flex().flex_col().justify_end().child(div().w_full().h(z(64.0 * v)).bg(hex(color)))
}

fn steer_bar(steer: f32, z: impl Fn(f32) -> Pixels + Copy) -> Div {
    let w = 150.0;
    let mid = w / 2.0;
    let x = mid * steer;
    let (left, width) = if x >= 0.0 { (mid, x) } else { (mid + x, -x) };
    div()
        .relative()
        .w(z(w))
        .h(z(6.0))
        .bg(hex(0x1A1D25))
        .child(div().absolute().top_0().left(z(left)).w(z(width.max(1.0))).h_full().bg(hex(FOG)))
        .child(div().absolute().top(z(-2.0)).left(z(mid - 1.0)).w(z(2.0)).h(z(10.0)).bg(hex(VOLT)))
}

// ── Bottom right: tyres, brakes, energy, fuel ──────────────────────────────────────────────────────────────────────

fn car_plate(v: &Vehicle, units: Units, s: &Session, z: impl Fn(f32) -> Pixels + Copy) -> Div {
    let tyre = |i: usize| -> Div {
        let w = &v.wheels[i];
        let peak = w.tyre.spec.thermal_curve.argmax_x();
        let (lo, hi) = (peak - 15.0, peak + 15.0);
        let bands = w.tyre.band_surface_c();
        let mut body = div().w(z(34.0)).h(z(54.0)).flex().overflow_hidden().rounded(z(7.0)).border_1().border_color(hex(KEYLINE));
        for b in bands {
            body = body.child(div().flex_1().h_full().bg(heat(b, lo, hi)));
        }
        let wear = (1.0 - w.tyre.wear) * 100.0;
        let (dlo, dhi) = w.disc.window();
        let disc = div().w(z(5.0)).h(z(40.0)).bg(heat(w.disc.temp_c, dlo, dhi));
        let core = units.temp(w.tyre.core_c).round();
        let left = i.is_multiple_of(2);
        let info = div()
            .flex()
            .flex_col()
            .when(!left, |e| e.items_start())
            .when(left, |e| e.items_end())
            .child(data(12.0, format!("{core:.0}°")).text_size(z(12.0)))
            .child(mono(10.0, FontWeight::SEMIBOLD).text_size(z(10.0)).text_color(hex(if wear < 40.0 { CRIMSON } else { FOG })).child(format!("{wear:.0}%")))
            .child(mono(10.0, FontWeight::SEMIBOLD).text_size(z(10.0)).text_color(hex(SLATE)).child(format!("{:.1}", w.tyre.pressure_psi)));
        let row = div().flex().items_center().gap(z(5.0));
        if left {
            row.child(info).child(body).child(disc)
        } else {
            row.child(disc).child(body).child(info)
        }
    };
    let tyres = div()
        .flex()
        .flex_col()
        .gap(z(8.0))
        .child(div().flex().gap(z(10.0)).child(tyre(0)).child(tyre(1)))
        .child(div().flex().gap(z(10.0)).child(tyre(2)).child(tyre(3)));

    let mut right = div().flex().flex_col().gap(z(7.0)).w(z(150.0));
    right = right.child(
        div()
            .flex()
            .items_center()
            .gap(z(8.0))
            .child(compound_badge(v.setup.compound, 22.0))
            .child(div().flex().flex_col().child(hud_label(v.setup.compound.label())).child(data(11.0, format!("{:.0} {}", units.temp(v.wheels[0].tyre.surface_c), units.temp_label())).text_size(z(11.0)))),
    );
    if let Some(ers) = &v.spec.ers {
        let soc = v.ers_soc() as f32;
        let kw = v.ers_power_w / 1000.0;
        let harvest_frac = (v.harvested_lap_j / ers.harvest_per_lap_j.max(1.0)) as f32;
        right = right
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap(z(6.0))
                    .child(hud_label("ERS"))
                    .child(badge(v.ers_mode.label(), PURPLE, 16.0))
                    .child(div().flex_1())
                    .child(mono(10.0, FontWeight::BOLD).text_size(z(10.0)).text_color(hex(if kw >= 0.0 { CYAN } else { GREEN })).child(format!("{:+.0} kW", kw))),
            )
            .child(meter(soc, PURPLE, 150.0 * 1.0))
            .child(div().flex().items_center().gap(z(6.0)).child(hud_label("Harvest")).child(div().flex_1()).child(mono(10.0, FontWeight::SEMIBOLD).text_size(z(10.0)).text_color(hex(FOG)).child(format!("{:.1} MJ", v.harvested_lap_j / 1e6))))
            .child(meter(harvest_frac, GREEN, 150.0));
    }
    let fuel_used_per_lap = {
        let p = s.player();
        let start = s.config.setup.fuel_kg;
        if p.laps > 0 {
            Some((start - v.fuel_kg) / p.laps as f64)
        } else {
            None
        }
    };
    let laps_left = fuel_used_per_lap.filter(|f| *f > 0.01).map(|f| v.fuel_kg / f);
    right = right.child(
        div()
            .flex()
            .items_center()
            .gap(z(6.0))
            .child(hud_label("Fuel"))
            .child(div().flex_1())
            .child(data(12.0, format!("{:.1} kg", v.fuel_kg)).text_size(z(12.0)))
            .when_some(laps_left, |e, l| e.child(mono(10.0, FontWeight::SEMIBOLD).text_size(z(10.0)).text_color(hex(SLATE)).child(format!("{l:.1} L")))),
    );
    right = right.child(
        div()
            .flex()
            .gap(z(10.0))
            .child(div().flex().flex_col().child(hud_label("BB")).child(data(11.0, format!("{:.1}", v.setup.brake_bias * 100.0)).text_size(z(11.0))))
            .child(div().flex().flex_col().child(hud_label("TC")).child(data(11.0, format!("{}", v.setup.tc)).text_size(z(11.0))))
            .child(div().flex().flex_col().child(hud_label("ABS")).child(data(11.0, format!("{}", v.setup.abs)).text_size(z(11.0))))
            .child(div().flex().flex_col().child(hud_label("Dmg")).child(mono(11.0, FontWeight::BOLD).text_size(z(11.0)).text_color(hex(if v.damage > 0.2 { CRIMSON } else { CHALK })).child(format!("{:.0}%", v.damage * 100.0)))),
    );
    plate().flex().gap(z(16.0)).px(z(14.0)).py(z(12.0)).child(tyres).child(right)
}

// ── Bottom left: inputs, g-meter, minimap ──────────────────────────────────────────────────────────────────────────

fn inputs_plate(d: &Drive, z: impl Fn(f32) -> Pixels + Copy) -> Div {
    let v = &d.session.player().vehicle;
    let trace: Vec<(f32, f32, f32)> = d.trace.iter().copied().collect();
    let g = ((v.ay / 9.81) as f32, (v.ax / 9.81) as f32);
    let max_g = if matches!(v.spec.class, CarClass::OpenWheel) { 5.0f32 } else { 2.5 };
    let gmeter = canvas(
        move |_, _, _| {},
        move |b, _, window, _| {
            let c = b.center();
            let r = f32::from(b.size.width.min(b.size.height)) * 0.5 - 4.0;
            for (k, a) in [(1.0f32, 0.18f32), (0.5, 0.12)] {
                let rr = r * k;
                window.paint_quad(
                    quad(Bounds::new(point(c.x - px(rr), c.y - px(rr)), size(px(2.0 * rr), px(2.0 * rr))), px(rr), hexa(0, 0.0), px(1.0), whitea(a), BorderStyle::Solid),
                );
            }
            window.paint_quad(fill(Bounds::new(point(c.x - px(0.5), c.y - px(r)), size(px(1.0), px(2.0 * r))), whitea(0.1)));
            window.paint_quad(fill(Bounds::new(point(c.x - px(r), c.y - px(0.5)), size(px(2.0 * r), px(1.0))), whitea(0.1)));
            let x = (g.0 / max_g).clamp(-1.0, 1.0) * r;
            let y = (-g.1 / max_g).clamp(-1.0, 1.0) * r;
            let dot = 5.0;
            window.paint_quad(fill(Bounds::new(point(c.x + px(x - dot), c.y + px(y - dot)), size(px(2.0 * dot), px(2.0 * dot))), hex(VOLT)).corner_radii(px(dot)));
        },
    )
    .size(z(84.0));
    let graph = canvas(
        move |_, _, _| {},
        move |b, _, window, _| {
            let w = f32::from(b.size.width);
            let h = f32::from(b.size.height);
            let n = trace.len().max(2);
            let line = |sel: &dyn Fn(&(f32, f32, f32)) -> f32, col: Hsla, window: &mut Window| {
                let mut p = PathBuilder::stroke(px(1.5));
                for (i, t) in trace.iter().enumerate() {
                    let x = b.origin.x + px(w * i as f32 / (n - 1) as f32);
                    let y = b.origin.y + px(h - 2.0 - sel(t).clamp(0.0, 1.0) * (h - 4.0));
                    if i == 0 {
                        p.move_to(point(x, y))
                    } else {
                        p.line_to(point(x, y))
                    }
                }
                if let Ok(p) = p.build() {
                    window.paint_path(p, col);
                }
            };
            window.paint_quad(fill(Bounds::new(point(b.origin.x, b.origin.y + px(h * 0.5)), size(px(w), px(1.0))), whitea(0.06)));
            line(&|t| 0.5 + 0.5 * t.2, hexa(FOG, 0.6), window);
            line(&|t| t.1, hex(CRIMSON), window);
            line(&|t| t.0, hex(GREEN), window);
        },
    )
    .w(z(136.0))
    .h(z(84.0));
    plate()
        .flex()
        .gap(z(10.0))
        .p(z(8.0))
        .child(div().flex().flex_col().items_center().child(gmeter).child(mono(10.0, FontWeight::BOLD).text_size(z(10.0)).text_color(hex(FOG)).child(format!("{:.1}g", (g.0.hypot(g.1))))))
        .child(div().flex().flex_col().gap(z(2.0)).child(hud_label("Inputs")).child(graph))
}

pub fn minimap(geo: Rc<TrackGeo>, dots: Vec<MapDot>, side: Pixels) -> Div {
    plate().p(px(6.0)).child(
        canvas(move |_, _, _| {}, move |b, _, window, _| paint_map(b, &geo, &dots, true, 3.0, window)).w(side).h(side),
    )
}

// ── Right: telemetry ───────────────────────────────────────────────────────────────────────────────────────────────

fn telemetry(d: &Drive, z: impl Fn(f32) -> Pixels + Copy) -> Div {
    let v = &d.session.player().vehicle;
    let row = |l: &str, val: String| div().flex().justify_between().gap(z(10.0)).child(hud_label(l)).child(mono(11.0, FontWeight::BOLD).text_size(z(11.0)).text_color(hex(FOG)).child(val));
    let ride_f = 0.5 * (v.wheels[0].ride_height + v.wheels[1].ride_height) * 1000.0;
    let ride_r = 0.5 * (v.wheels[2].ride_height + v.wheels[3].ride_height) * 1000.0;
    let (fs, rs) = v.axle_slip();
    plate()
        .flex()
        .flex_col()
        .gap(z(3.0))
        .w(z(190.0))
        .px(z(12.0))
        .py(z(10.0))
        .child(div().pb(z(4.0)).child(hud_label("Telemetry").text_color(hex(CHALK))))
        .child(row("Downforce", format!("{:.2} kN", v.aero.down / 1000.0)))
        .child(row("Drag", format!("{:.2} kN", v.aero.drag / 1000.0)))
        .child(row("Aero balance", format!("{:.1} % F", v.aero.cop_front_pct)))
        .child(row("Ride F / R", format!("{ride_f:.0} / {ride_r:.0} mm")))
        .child(row("Lat / long", format!("{:+.2} / {:+.2} g", v.ay / 9.81, v.ax / 9.81)))
        .child(row("Slip angle", format!("{:+.1}°", v.slip_angle().to_degrees())))
        .child(row("Yaw rate", format!("{:+.0}°/s", v.yaw_rate.to_degrees())))
        .child(row("Axle slip F / R", format!("{fs:.2} / {rs:.2}")))
        .child(row("Torque", format!("{:.0} N·m", v.engine_torque)))
        .when(v.spec.engine.boost_curve.is_some(), |e| e.child(row("Boost", format!("{:.2} bar", v.boost))))
        .child(row("Wheels off", format!("{}", v.wheels_off)))
        .child(row("Drive", d.driven_label().to_string()))
        .child(row("Frame", format!("{:.0} fps · sim {:.1} ms", d.fps, d.sim_ms)))
}

// ── Replay ─────────────────────────────────────────────────────────────────────────────────────────────────────────

fn replay_bar(d: &Drive) -> Div {
    let rv = d.replay.as_ref().unwrap();
    let r = &d.session.replay;
    let (a, b) = (r.start(), r.end());
    let f = ((rv.t - a) / (b - a).max(1e-6)) as f32;
    let car = &d.session.cars[rv.follow.min(d.session.cars.len() - 1)];
    let speed = r.at(rv.t).and_then(|fr| fr.get(rv.follow).map(|c| (c.speed, c.gear))).unwrap_or((0.0, 0));
    let w = 640.0;
    div()
        .absolute()
        .inset_0()
        .child(
            div()
                .absolute()
                .top(px(20.0))
                .left_0()
                .right_0()
                .flex()
                .justify_center()
                .child(
                    plate()
                        .flex()
                        .items_center()
                        .gap(px(12.0))
                        .px(px(16.0))
                        .py(px(8.0))
                        .child(badge(if rv.playing { "Replay" } else { "Replay · paused" }, CRIMSON, 24.0))
                        .child(div().w(px(4.0)).h(px(20.0)).bg(hex(car.color)))
                        .child(data(16.0, car.code.clone()))
                        .child(ui(14.0, FontWeight::NORMAL).text_color(hex(FOG)).child(car.name.clone()))
                        .child(data(16.0, format!("{:.0} {}", d.settings.units.speed(speed.0 as f64), d.settings.units.speed_label())))
                        .child(data(16.0, format!("G{}", speed.1))),
                ),
        )
        .child(
            div().absolute().bottom(px(24.0)).left_0().right_0().flex().justify_center().child(
                plate()
                    .flex()
                    .flex_col()
                    .gap(px(8.0))
                    .px(px(16.0))
                    .py(px(12.0))
                    .child(
                        div()
                            .flex()
                            .justify_between()
                            .child(data(13.0, units::clock(rv.t - a)))
                            .child(mono(12.0, FontWeight::BOLD).text_color(hex(SLATE)).child(format!("×{}", rv.speed)))
                            .child(data(13.0, units::clock(b - a))),
                    )
                    .child(div().w(px(w)).h(px(6.0)).bg(hex(LINE)).child(div().h_full().w(px(w * f.clamp(0.0, 1.0))).bg(hex(CRIMSON))))
                    .child(
                        div()
                            .flex()
                            .gap(px(14.0))
                            .child(prompt("Space", "Play / pause"))
                            .child(prompt("← →", "±5 s"))
                            .child(prompt("↑ ↓", "Car"))
                            .child(prompt("1–5", "Speed"))
                            .child(prompt("Esc", "Close")),
                    ),
            ),
        )
}

pub fn prompt(k: &str, text: &str) -> Div {
    div().flex().items_center().gap(px(6.0)).child(keycap(k, false)).child(ui(12.0, FontWeight::MEDIUM).text_color(hex(FOG)).child(text.to_string()))
}

fn help_overlay() -> Div {
    let keys: [(&str, &str); 22] = [
        ("W / ↑", "Throttle"),
        ("S / ↓", "Brake"),
        ("A D / ← →", "Steer"),
        ("F / G", "Half throttle / brake"),
        ("E / Q", "Shift up / down"),
        ("C", "Clutch"),
        ("Space / Z", "Overtake · DRS"),
        ("M / ;", "ERS mode"),
        ("L / \\", "Pit limiter"),
        ("1 2", "Traction control − +"),
        ("3 4", "ABS − +"),
        ("[ ]", "Brake bias"),
        ("V", "Camera"),
        ("- =", "Zoom"),
        ("R", "Racing line"),
        ("H", "HUD"),
        ("J", "Standings"),
        ("O", "Autopilot"),
        ("Backspace", "Restart"),
        ("I", "This help"),
        ("Esc / P", "Pause"),
        ("T", "Replay (pause menu)"),
    ];
    let mut grid = div().flex().flex_wrap().gap(px(8.0)).w(px(620.0));
    for (k, t) in keys {
        grid = grid.child(div().w(px(300.0)).flex().items_center().gap(px(10.0)).child(div().w(px(110.0)).flex().justify_end().child(keycap(k, false))).child(ui(13.0, FontWeight::MEDIUM).text_color(hex(FOG)).child(t)));
    }
    div().absolute().inset_0().flex().items_center().justify_center().child(sheet().p(px(28.0)).flex().flex_col().gap(px(16.0)).child(display(34.0, "Controls").text_color(hex(CHALK))).child(grid))
}
