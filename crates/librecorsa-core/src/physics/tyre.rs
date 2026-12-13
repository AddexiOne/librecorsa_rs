//! Tyres (`src/lib/sim/ac-tyre.ts`, the tyre half of `src/lib/f1-physics-2026.ts`).
//!
//! - **Forces**: a relaxation-length carcass (the deflection states follow the slip velocities with time constant
//!   σ/|vx|, integrated exactly) gives the slip ratio and slip angle; they are normalised by the peak slip ratio and
//!   tan(peak slip angle), combined by an elliptical coupling (k = 0.94) and put through a Magic Formula fitted so its
//!   slope at zero slip is 2, its peak (1.0) sits at normalised slip 1 and it has fallen to the compound's
//!   `falloff_level` at 3. The peak friction is load-sensitive (16-point Fz → μ tables), braking gets `brake_dx_mod`,
//!   and the grip state scales it: temperature (per band, WLF-shifted when sliding), inflation pressure, wear,
//!   sliding speed, camber, surface and water. Camber thrust enters as a slip-angle shift.
//! - **Heat**: 9 nodes (inner / middle / outer band × surface / bulk / carcass) and the inflation gas. Slip power
//!   heats the surface, rolling hysteresis the bulk and carcass; the air, the road and the rim take heat away; the
//!   bands share it sideways. The gas follows the ideal-gas law (pressure) and the radial rate follows the pressure.
//! - **Wear**: proportional to sliding energy, faster outside the working window.

use crate::lut::Lut;
use crate::math::{clamp, DEG2RAD};

/// Number of tread bands across the tyre
pub const BANDS: usize = 3;
const MAX_NORM_SLIP: f64 = 5.0;
const LOW_SPEED_BLEND_MS: f64 = 3.0;
/// Slope of the normalised slip curve at zero slip
const MF_SLOPE: f64 = 2.0;
/// Normalised slip at which the Magic Formula has fallen to FALLOFF_LEVEL
const MF_FALLOFF_AT: f64 = 3.0;
pub const COLD_REF_C: f64 = 20.0;
const GAS_REF_C: f64 = 95.0;
const RATE_PRESSURE_SHARE: f64 = 0.4;
const PRESSURE_GRIP_LOSS: f64 = 1.5;
const BAND_CAMBER_SHIFT: f64 = 7.0;
const BAND_LATERAL_SHIFT: f64 = 0.22;
const BAND_CROWN: f64 = 2.0;
const WEAR_GRIP_LINEAR: f64 = 0.06;
const WEAR_GRIP_KNEE: f64 = 0.5;
const WEAR_GRIP_QUAD: f64 = 0.5;
const ATMOSPHERIC_PSI: f64 = 14.696;
const KELVIN: f64 = 273.15;
// Thermal network (per band; totals as the calibrated two-node model: surface 2600 J/K, core 21000 J/K)
const C_SURFACE: f64 = 2600.0 / 3.0;
const C_BULK: f64 = 14000.0 / 3.0;
const C_CARCASS: f64 = 7000.0 / 3.0;
const LAYER_CAPS: [f64; 3] = [C_SURFACE, C_BULK, C_CARCASS];
const C_GAS: f64 = 80.0;
const G_SURFACE_BULK: f64 = 95.0 / 3.0;
const G_BULK_CARCASS: f64 = 60.0 / 3.0;
const G_CARCASS_GAS: f64 = 10.0;
const G_LATERAL: [f64; 3] = [2.0, 6.0, 4.0];
const G_RIM_GAS: f64 = 0.6;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Compound {
    Soft,
    Medium,
    Hard,
    Intermediate,
    Wet,
}

impl Compound {
    pub const ALL: [Compound; 5] = [Compound::Soft, Compound::Medium, Compound::Hard, Compound::Intermediate, Compound::Wet];
    pub fn label(self) -> &'static str {
        match self {
            Compound::Soft => "Soft",
            Compound::Medium => "Medium",
            Compound::Hard => "Hard",
            Compound::Intermediate => "Intermediate",
            Compound::Wet => "Wet",
        }
    }
    pub fn letter(self) -> &'static str {
        match self {
            Compound::Soft => "S",
            Compound::Medium => "M",
            Compound::Hard => "H",
            Compound::Intermediate => "I",
            Compound::Wet => "W",
        }
    }
    pub fn is_rain(self) -> bool {
        matches!(self, Compound::Intermediate | Compound::Wet)
    }
}

/// One tyre's data (`Lc26TyreSpec`)
#[derive(Debug, Clone)]
pub struct TyreSpec {
    pub name: String,
    pub width: f64,
    pub radius: f64,
    /// Radial stiffness (N/m) and damping (N·s/m)
    pub rate: f64,
    pub damp: f64,
    pub fz0: f64,
    /// Peak friction against load (N → μ)
    pub dy_curve: Lut,
    pub dx_curve: Lut,
    pub friction_limit_angle_deg: f64,
    pub peak_slip_ratio: f64,
    pub falloff_level: f64,
    pub dcamber0: f64,
    pub dcamber1: f64,
    pub camber_gain: f64,
    pub contact_camber_c1: f64,
    pub contact_camber_c2: f64,
    pub speed_sensitivity: f64,
    pub rolling_resistance: f64,
    pub angular_inertia: f64,
    pub relaxation_length: f64,
    /// Running pressure at 95 °C gas (psi gauge): the grip optimum
    pub pressure_ref_psi: f64,
    /// Grip against temperature (°C → ×)
    pub thermal_curve: Lut,
    pub wear_per_j: f64,
    pub brake_dx_mod: f64,
    /// Rain tyre: how much of the dry grip it has on a dry road, and how much water it clears (mm before it floats)
    pub rain: Option<RainTraits>,
}

#[derive(Debug, Clone, Copy)]
pub struct RainTraits {
    pub dry_grip: f64,
    pub clears_mm: f64,
    pub dry_heat: f64,
}

/// A 16-point load-sensitivity table (`buildLc26LoadCurve`): D_REF·(Fz/Fz0)^(lsExp−1), saturating above 6.5 kN
pub fn load_curve(d_ref: f64, fz0: f64, ls_exp: f64) -> Lut {
    let loads = [0.0, 500.0, 1000.0, 1500.0, 2000.0, 2500.0, 3000.0, 3500.0, 4000.0, 4500.0, 5000.0, 6000.0, 7000.0, 8000.0, 9000.0, 10500.0];
    let pts: Vec<(f64, f64)> = loads
        .iter()
        .map(|&fz| {
            let ratio = (fz / fz0).max(0.18);
            let base = d_ref * ratio.powf(ls_exp - 1.0);
            let sat = if fz > 6500.0 { 1.0 - 0.01 * ((fz - 6500.0) / 3500.0).powf(1.3) } else { 1.0 };
            (fz, base * sat)
        })
        .collect();
    Lut::new(&pts)
}

/// Magic Formula shape
#[derive(Debug, Clone, Copy)]
pub struct MfShape {
    pub b: f64,
    pub c: f64,
    pub e: f64,
}

pub fn magic_formula(x: f64, m: &MfShape) -> f64 {
    let bx = m.b * x;
    (m.c * (bx - m.e * (bx - bx.atan())).atan()).sin()
}

/// MF shape with slope 2 at zero slip, its peak (1.0) at x = 1 and `falloff` left at x = 3 (`fitMagicFormula`)
pub fn fit_magic_formula(falloff: f64) -> MfShape {
    let shape = |c: f64| {
        let b = MF_SLOPE / c;
        let phi = (std::f64::consts::PI / (2.0 * c)).tan();
        MfShape { b, c, e: (b - phi) / (b - b.atan()) }
    };
    let (mut lo, mut hi) = (1.3, 1.95);
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if magic_formula(MF_FALLOFF_AT, &shape(mid)) > falloff {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    shape(0.5 * (lo + hi))
}

pub fn gauge_pressure_at(psi: f64, from_c: f64, to_c: f64) -> f64 {
    (psi + ATMOSPHERIC_PSI) * (to_c + KELVIN) / (from_c + KELVIN) - ATMOSPHERIC_PSI
}

/// Cold pressure (psi at 20 °C) that reaches `ref_psi` at 95 °C gas
pub fn cold_pressure_for(ref_psi: f64) -> f64 {
    gauge_pressure_at(ref_psi, GAS_REF_C, COLD_REF_C)
}

/// Grip multiplier from tread wear (0 new, 1 destroyed): ≈1.8 % at 30 %, 9 % at 80 %
pub fn wear_grip(wear: f64) -> f64 {
    let w = clamp(wear, 0.0, 1.0);
    1.0 - WEAR_GRIP_LINEAR * w - WEAR_GRIP_QUAD * (w - WEAR_GRIP_KNEE).max(0.0).powi(2)
}

/// What a tyre needs from the car each sub-step
#[derive(Debug, Clone, Copy, Default)]
pub struct TyreInput {
    pub fz: f64,
    /// Contact patch velocity in the wheel frame (m/s): forward, and sideways to the right
    pub vx: f64,
    pub vy: f64,
    /// Tread speed ω·R (m/s)
    pub rim_speed: f64,
    /// Camber, + leaning to the car's right (rad)
    pub camber_right: f64,
    pub surface_grip: f64,
    /// Standing water under the tyre (mm)
    pub water_mm: f64,
    /// +1 when the car's centre is to this tyre's right (a left wheel), −1 for a right wheel
    pub inward_right: f64,
    pub dt: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct TyreOutput {
    /// Longitudinal force (+ forward) and lateral force (+ right) in the wheel frame (N)
    pub fx: f64,
    pub fy: f64,
    /// Self-aligning torque (N·m)
    pub mz: f64,
    pub slip_ratio: f64,
    pub slip_angle: f64,
    pub norm_slip: f64,
    pub mu: f64,
    pub grip_factor: f64,
    pub slip_power: f64,
}

/// One tyre's live state (`TyreRuntime`)
#[derive(Debug, Clone)]
pub struct Tyre {
    pub spec: TyreSpec,
    pub compound: Compound,
    pub mf: MfShape,
    pub tan_peak_angle: f64,
    defl_x: f64,
    defl_y: f64,
    /// band × layer (surface, bulk, carcass) temperatures (°C)
    pub nodes: [[f64; 3]; BANDS],
    pub band_load: [f64; BANDS],
    pub gas_c: f64,
    pub cold_psi: f64,
    pub pressure_psi: f64,
    pub vertical_rate: f64,
    pub wear: f64,
    pub surface_c: f64,
    pub core_c: f64,
    pub wear_scale: f64,
    pub thermal_grip_scale: f64,
    pub dirt: f64,
    pub grain: f64,
    pub flat_spot: f64,
}

impl Tyre {
    pub fn new(spec: TyreSpec, compound: Compound, start_c: f64) -> Self {
        let mf = fit_magic_formula(spec.falloff_level);
        let tan_peak_angle = (spec.friction_limit_angle_deg * DEG2RAD).tan();
        let cold = cold_pressure_for(spec.pressure_ref_psi);
        let rate = spec.rate;
        let mut t = Tyre {
            spec,
            compound,
            mf,
            tan_peak_angle,
            defl_x: 0.0,
            defl_y: 0.0,
            nodes: [[start_c; 3]; BANDS],
            band_load: [1.0 / 3.0; BANDS],
            gas_c: start_c,
            cold_psi: cold,
            pressure_psi: cold,
            vertical_rate: rate,
            wear: 0.0,
            surface_c: start_c,
            core_c: start_c,
            wear_scale: 1.0,
            thermal_grip_scale: 1.0,
            dirt: 0.0,
            grain: 0.0,
            flat_spot: 0.0,
        };
        t.update_inflation();
        t
    }

    pub fn set_cold_pressure(&mut self, psi: f64) {
        self.cold_psi = psi;
        self.update_inflation();
    }

    pub fn set_temperature(&mut self, c: f64) {
        self.nodes = [[c; 3]; BANDS];
        self.gas_c = c;
        self.surface_c = c;
        self.core_c = c;
        self.update_inflation();
    }

    fn update_inflation(&mut self) {
        self.pressure_psi = gauge_pressure_at(self.cold_psi, COLD_REF_C, self.gas_c);
        let rel = self.pressure_psi / self.spec.pressure_ref_psi;
        self.vertical_rate = self.spec.rate * (1.0 - RATE_PRESSURE_SHARE + RATE_PRESSURE_SHARE * rel);
    }

    /// Effective rolling radius under load (`tyreRollingRadius`)
    pub fn rolling_radius(&self, fz: f64, omega: f64) -> f64 {
        let delta = (fz.max(0.0) / self.vertical_rate).min(0.06);
        let delta_ref = self.spec.fz0 / self.spec.rate;
        let growth = (8.6e-6 * omega.abs()).min(0.0045);
        self.spec.radius - (delta - delta_ref) / 3.0 + growth
    }

    /// Grip from temperature: the curve per band, weighted by each band's contact share, WLF-shifted when sliding
    fn thermal_grip(&self, slide_ms: f64) -> f64 {
        let log_f = if slide_ms > 0.05 { (1.0 + slide_ms * 0.12).log10() } else { 0.0 };
        let wlf = -1.8 * (log_f / (2.0 + log_f));
        let mut g = 0.0;
        for b in 0..BANDS {
            let t = 0.6 * self.nodes[b][0] + 0.4 * self.nodes[b][1] + wlf;
            g += self.band_load[b] * self.spec.thermal_curve.eval(t);
        }
        g
    }

    /// Combined grip multiplier before load and camber (for the HUD and the AI's grip estimate)
    pub fn grip_state(&self) -> f64 {
        let p_rel = self.pressure_psi / self.spec.pressure_ref_psi - 1.0;
        let pressure = (1.0 - PRESSURE_GRIP_LOSS * p_rel * p_rel).max(0.8);
        let thermal = 1.0 - (1.0 - self.thermal_grip(0.0)) * self.thermal_grip_scale;
        thermal * pressure * wear_grip(self.wear) * (1.0 - 0.18 * self.dirt) * (1.0 - 0.08 * self.grain)
    }

    /// Peak lateral friction coefficient at load `fz` (clean, no grip state)
    pub fn peak_mu_y(&self, fz: f64) -> f64 {
        self.spec.dy_curve.eval(fz)
    }

    /// Water grip: lubrication of the film and aquaplaning past what the tread clears at this speed
    fn water_grip(&self, water_mm: f64, speed: f64) -> f64 {
        if water_mm <= 0.0 {
            return 1.0;
        }
        let clears = self.spec.rain.map(|r| r.clears_mm).unwrap_or(0.4) * (1.0 - 0.5 * self.wear);
        let film = 1.0 - 0.28 * (water_mm / (water_mm + 0.5));
        let excess = (water_mm - clears * (60.0 / speed.max(10.0)).min(3.0)).max(0.0);
        let aqua = 1.0 / (1.0 + 0.9 * excess * (speed / 50.0).powi(2));
        let rain_bonus = if self.spec.rain.is_some() { 1.12 } else { 1.0 };
        (film * aqua * rain_bonus).min(1.0)
    }

    /// Advances the carcass and returns the contact forces (`computeTyreForces`)
    pub fn forces(&mut self, inp: &TyreInput) -> TyreOutput {
        let spec = &self.spec;
        let sigma_y = spec.relaxation_length;
        let sigma_x = spec.relaxation_length * 0.7;
        let abs_vx = inp.vx.abs();
        let slip_vx = inp.rim_speed - inp.vx; // + when driving
        let slip_vy = inp.vy;

        // Relaxation-length carcass, integrated exactly over dt: d(defl)/dt = slipVel − |vx|/σ · defl
        let prev_sq = (self.defl_x / sigma_x / spec.peak_slip_ratio).powi(2) + (self.defl_y / sigma_y / self.tan_peak_angle).powi(2);
        let relax = 1.0 / (0.68 + 0.32 / (1.0 + 0.65 * prev_sq.min(25.0)));
        let decay_x = abs_vx / sigma_x;
        let decay_y = abs_vx / sigma_y;
        if decay_x > 1e-6 {
            let ss_x = slip_vx / decay_x;
            let ss_y = slip_vy / decay_y;
            let ex = (-decay_x * relax * inp.dt).exp();
            let ey = (-decay_y * relax * inp.dt).exp();
            self.defl_x = ss_x + (self.defl_x - ss_x) * ex;
            self.defl_y = ss_y + (self.defl_y - ss_y) * ey;
        } else {
            self.defl_x += slip_vx * inp.dt;
            self.defl_y += slip_vy * inp.dt;
        }
        if inp.fz <= 1.0 {
            self.defl_x *= 0.5;
            self.defl_y *= 0.5;
            return TyreOutput { grip_factor: 1.0, ..Default::default() };
        }

        let mut sk = self.defl_x / sigma_x / spec.peak_slip_ratio;
        let mut sa = self.defl_y / sigma_y / self.tan_peak_angle;
        let mut s = sk.hypot(sa);
        if s > MAX_NORM_SLIP {
            let k = MAX_NORM_SLIP / s;
            self.defl_x *= k;
            self.defl_y *= k;
            sk *= k;
            sa *= k;
        }

        let mut mu_y = spec.dy_curve.eval(inp.fz);
        let mut mu_x = spec.dx_curve.eval(inp.fz);
        if sk < 0.0 {
            mu_x *= 1.0 + spec.brake_dx_mod;
        }
        s = sk.hypot(sa);
        let slide = slip_vx.hypot(slip_vy) * clamp(s - 0.6, 0.0, 1.0);
        let speed_sens = 1.0 / (1.0 + spec.speed_sensitivity * slide);
        let thermal = 1.0 - (1.0 - self.thermal_grip(slide)) * self.thermal_grip_scale;
        let p_rel = self.pressure_psi / spec.pressure_ref_psi - 1.0;
        let pressure_grip = (1.0 - PRESSURE_GRIP_LOSS * p_rel * p_rel).max(0.8);
        let wear_mult = wear_grip(self.wear);
        let degradation = (1.0 - 0.08 * self.grain) * (1.0 - 0.18 * self.dirt) * (1.0 - 0.05 * self.flat_spot);

        // Camber thrust, as a slip-angle shift on the curve's linear slope; fades in with rolling speed.
        // Lateral is + right here, so a tyre leaning right pushes right: the shift is toward −sa (sa > 0 is a slide
        // to the right, which makes a force to the left).
        let gamma = inp.camber_right;
        let g_lim = if spec.contact_camber_c2 > 0.0 { (spec.contact_camber_c1 / (3.0 * spec.contact_camber_c2)).sqrt() } else { f64::INFINITY };
        let gc = clamp(gamma, -g_lim, g_lim);
        let thrust = spec.camber_gain * (spec.contact_camber_c1 * gc - spec.contact_camber_c2 * gc * gc * gc);
        let roll_fade = (abs_vx / LOW_SPEED_BLEND_MS).min(1.0);
        sa -= roll_fade * thrust / (mu_y * MF_SLOPE).max(1e-3);
        s = sk.hypot(sa);

        // Camber grip: γ positive when leaning into the force direction (the force is −sa)
        let dir_y = if s > 1e-9 { -sa / s } else { 0.0 };
        let camber_lat = 1.0 + spec.dcamber0 * gamma * dir_y.signum() * (dir_y.abs() * 4.0).min(1.0) + spec.dcamber1 * gamma * gamma;
        let camber_long = 1.0 + spec.dcamber1 * gamma * gamma;
        let water = self.water_grip(inp.water_mm, abs_vx);
        let dry_rain = match (spec.rain, inp.water_mm > 0.05) {
            (Some(r), false) => r.dry_grip,
            _ => 1.0,
        };
        let common = thermal * pressure_grip * wear_mult * degradation * speed_sens * inp.surface_grip * water * dry_rain;
        mu_y *= common * camber_lat.max(0.75);
        mu_x *= common * camber_long.max(0.75);

        // Elliptical combined slip (k_xy = 0.94)
        let kc = 0.94;
        let sx_c = sk.hypot(kc * sa);
        let sy_c = sa.hypot(kc * sk);
        let mut fx = 0.0;
        let mut fy = 0.0;
        if s > 1e-9 {
            if sx_c > 1e-9 {
                fx = inp.fz * mu_x * magic_formula(sx_c, &self.mf) * sk / sx_c;
            }
            if sy_c > 1e-9 {
                fy = -inp.fz * mu_y * magic_formula(sy_c, &self.mf) * sa / sy_c;
            }
        }
        // Low-speed carcass damping so the deflection spring does not ring at standstill
        if abs_vx < LOW_SPEED_BLEND_MS {
            let blend = 1.0 - abs_vx / LOW_SPEED_BLEND_MS;
            let c = inp.fz * 3.0 * blend;
            fx += c * slip_vx;
            fy -= c * slip_vy;
            fx = clamp(fx, -inp.fz * mu_x, inp.fz * mu_x);
            fy = clamp(fy, -inp.fz * mu_y, inp.fz * mu_y);
        }

        // Pneumatic trail ≈ patch length / 6, collapsing at the peak
        let contact_len = 2.0 * (spec.radius * (inp.fz / self.vertical_rate)).max(1e-4).sqrt();
        let trail0 = contact_len / 6.0;
        let abs_sa = sa.abs();
        let trail = if abs_sa <= 1.0 {
            trail0 * (1.0 - abs_sa) * (1.0 - (sk.abs() * 0.3).min(0.6))
        } else {
            -trail0 * 0.08 * (abs_sa - 1.0).min(1.0)
        };
        let mz = -trail * fy;

        // Contact pressure across the tread (band 0 = inner, the side toward the car)
        let camber_in = inp.inward_right * gamma;
        let fy_in = inp.inward_right * fy / inp.fz;
        let shift = clamp(BAND_CAMBER_SHIFT * camber_in - BAND_LATERAL_SHIFT * fy_in, -0.85, 0.85);
        let crown = clamp(1.0 + BAND_CROWN * p_rel, 0.6, 1.6);
        let norm = 1.0 / (2.0 + crown);
        self.band_load = [(1.0 + shift) * norm, crown * norm, (1.0 - shift) * norm];

        let slip_power = (fx * slip_vx).abs() + (fy * slip_vy).abs();
        TyreOutput {
            fx,
            fy,
            mz,
            slip_ratio: self.defl_x / sigma_x,
            slip_angle: (self.defl_y / sigma_y).atan(),
            norm_slip: s,
            mu: mu_y,
            grip_factor: common * camber_lat.max(0.75),
            slip_power,
        }
    }

    /// The 9-node + gas thermal step, wear, graining and dirt (`updateTyreThermal`)
    #[allow(clippy::too_many_arguments)]
    pub fn update_thermal(&mut self, slip_power: f64, fz: f64, roll_speed: f64, ambient_c: f64, track_c: f64, brake_c: f64, wetness: f64, dirty_surface: bool, dt: f64) {
        let v = roll_speed.abs();
        let loaded = fz > 1.0;
        let dry_heat = match self.spec.rain {
            Some(r) => 1.0 + (r.dry_heat - 1.0) * (1.0 - wetness),
            None => 1.0,
        };
        let slip_heat = 0.45 * slip_power * dry_heat;
        let rolling_heat = 0.0105 * fz * v * dry_heat;
        let wet_cool = if loaded { 40.0 * wetness * (1.0 + v / 30.0) } else { 0.0 };
        let air_surface = (4.0 + 0.9 * v + 6.0 * wetness * v / 30.0) / 3.0;
        let sidewall = 0.5 * (4.0 + 0.3 * v + 4.0 * wetness);
        let mut q = [[0.0f64; 3]; BANDS];
        let mut gas_in = G_RIM_GAS * (brake_c - self.gas_c) - 0.3 * wetness * (self.gas_c - ambient_c);
        let n = self.nodes;
        for b in 0..BANDS {
            let w = self.band_load[b];
            q[b][0] += slip_heat * w;
            q[b][1] += 0.7 * rolling_heat * w;
            q[b][2] += 0.3 * rolling_heat * w;
            q[b][0] -= air_surface * (n[b][0] - ambient_c);
            if loaded {
                q[b][0] -= (12.0 + wet_cool) * w * (n[b][0] - track_c);
            }
            let sb = G_SURFACE_BULK * (n[b][0] - n[b][1]);
            q[b][0] -= sb;
            q[b][1] += sb;
            let bc = G_BULK_CARCASS * (n[b][1] - n[b][2]);
            q[b][1] -= bc;
            q[b][2] += bc;
            if b != 1 {
                q[b][2] -= sidewall * (n[b][2] - ambient_c);
            }
            let cg = G_CARCASS_GAS * (n[b][2] - self.gas_c);
            q[b][2] -= cg;
            gas_in += cg;
        }
        for layer in 0..3 {
            for b in 0..BANDS - 1 {
                let flow = G_LATERAL[layer] * (n[b][layer] - n[b + 1][layer]);
                q[b][layer] -= flow;
                q[b + 1][layer] += flow;
            }
        }
        let (mut sum_s, mut sum_b) = (0.0, 0.0);
        for b in 0..BANDS {
            for layer in 0..3 {
                let cap = if layer == 0 { 220.0 } else { 180.0 };
                self.nodes[b][layer] = clamp(self.nodes[b][layer] + q[b][layer] / LAYER_CAPS[layer] * dt, ambient_c - 5.0, cap);
            }
            sum_s += self.nodes[b][0];
            sum_b += self.nodes[b][1];
        }
        self.gas_c = clamp(self.gas_c + gas_in / C_GAS * dt, ambient_c - 5.0, 180.0);
        self.surface_c = sum_s / 3.0;
        self.core_c = sum_b / 3.0;
        self.update_inflation();

        // Wear proportional to sliding energy, faster away from the working window (2 % per °C, as VehiclePhysics)
        let peak_c = self.spec.thermal_curve.argmax_x();
        let temp_factor = clamp((1.02f64).powf((self.core_c - peak_c).abs() - 15.0), 0.5, 3.0);
        let wet_wear = if self.spec.rain.is_some() { 1.0 + 1.5 * (1.0 - wetness) } else { 1.0 };
        self.wear = (self.wear + slip_power * dt * self.spec.wear_per_j * self.wear_scale * temp_factor * wet_wear).min(1.0);
        // Graining when slid cold, cleaned off when warm
        if self.core_c < peak_c - 25.0 && slip_power > 20_000.0 {
            self.grain = (self.grain + 2e-8 * slip_power * dt).min(1.0);
        } else if self.core_c > peak_c - 10.0 {
            self.grain = (self.grain - 0.01 * dt).max(0.0);
        }
        // Dirt from grass and gravel, rolled off on the road
        if dirty_surface {
            self.dirt = (self.dirt + v * dt / 40.0).min(1.0);
        } else {
            self.dirt = (self.dirt - v * dt / 350.0).max(0.0);
        }
    }

    /// Flat spot from a locked wheel: severity grows with sliding energy while the tread does not turn
    pub fn add_lock_wear(&mut self, slip_power: f64, locked: bool, dt: f64) {
        if locked && slip_power > 5000.0 {
            self.flat_spot = (self.flat_spot + 4e-8 * slip_power * dt).min(1.0);
        }
    }

    /// Temperatures of the three bands' surfaces (inner, middle, outer)
    pub fn band_surface_c(&self) -> [f64; 3] {
        [self.nodes[0][0], self.nodes[1][0], self.nodes[2][0]]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::cars;

    #[test]
    fn magic_formula_peaks_at_one() {
        for f in [0.7, 0.8, 0.9] {
            let m = fit_magic_formula(f);
            assert!((magic_formula(1.0, &m) - 1.0).abs() < 1e-6);
            assert!((magic_formula(3.0, &m) - f).abs() < 1e-3);
            assert!(magic_formula(0.9, &m) < 1.0 && magic_formula(1.1, &m) < 1.0);
        }
    }

    #[test]
    fn pressure_follows_gas() {
        let spec = cars::lc26().tyres(Compound::Medium).0;
        let mut t = Tyre::new(spec, Compound::Medium, 20.0);
        let cold = t.pressure_psi;
        t.set_temperature(95.0);
        assert!((t.pressure_psi - t.spec.pressure_ref_psi).abs() < 0.01, "{} vs {}", t.pressure_psi, t.spec.pressure_ref_psi);
        assert!(t.pressure_psi > cold + 3.0);
    }

    #[test]
    fn steady_slip_angle_gives_peak_lateral() {
        let spec = cars::lc26().tyres(Compound::Medium).0;
        let mut t = Tyre::new(spec, Compound::Medium, 100.0);
        let alpha = t.spec.friction_limit_angle_deg * DEG2RAD;
        let v = 50.0;
        let mut out = TyreOutput::default();
        for _ in 0..4000 {
            out = t.forces(&TyreInput { fz: 4000.0, vx: v * alpha.cos(), vy: v * alpha.sin(), rim_speed: v * alpha.cos(), surface_grip: 1.0, inward_right: 1.0, dt: 0.0005, ..Default::default() });
        }
        // Sliding right makes a force to the left, near μ·Fz
        let mu = t.spec.dy_curve.eval(4000.0);
        assert!(out.fy < 0.0);
        assert!((out.fy.abs() / (mu * 4000.0) - 1.0).abs() < 0.08, "fy {} vs {}", out.fy, mu * 4000.0);
    }

    #[test]
    fn sliding_heats_and_wears() {
        let spec = cars::lc26().tyres(Compound::Soft).0;
        let mut t = Tyre::new(spec, Compound::Soft, 60.0);
        for _ in 0..500 {
            t.update_thermal(60_000.0, 4000.0, 60.0, 25.0, 35.0, 400.0, 0.0, false, 0.01);
        }
        assert!(t.surface_c > 80.0, "surface {}", t.surface_c);
        assert!(t.wear > 0.0);
    }
}
