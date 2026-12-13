//! Racing line solver.
//!
//! The converters (`scripts/tracks/port_ac_track.py`, `build_blender_track.py`) optimise a lap-time line offline and
//! store it per sample (`ro`). Circuits built in code (and files whose line is flat) get one here: a minimum-curvature
//! line: the offsets that minimise the summed squared curvature of the line (its second differences), solved by
//! Gauss-Seidel sweeps with every offset clamped inside the road. It uses the full width through each corner: wide on
//! entry, the apex, wide on exit.

use super::Track;
use crate::math::clamp;

/// Solves the line, keeping `margin_m` from the road edges (half a car plus a little)
pub fn optimise_racing_line(track: &mut Track, margin_m: f64) {
    let n = track.samples.len();
    let centres: Vec<_> = track.samples.iter().map(|s| s.pos).collect();
    let rights: Vec<_> = track.samples.iter().map(|s| s.right).collect();
    let limits: Vec<f64> = track.samples.iter().map(|s| (s.width * 0.5 - margin_m).max(0.0)).collect();
    let mut o = vec![0.0f64; n];

    // Minimum curvature: each sweep sets o_i to the value that minimises |D_{i-1}|² + |D_i|² + |D_{i+1}|², the squared
    // second differences D_j = p_{j-1} − 2 p_j + p_{j+1} that involve p_i = c_i + n_i·o_i. With A, B, C those
    // differences at o_i = 0: o_i = (2 n·B − n·A − n·C) / 6. A wider stencil first converges the long wavelengths.
    let p = |o: &Vec<f64>, j: usize| centres[j] + rights[j] * o[j];
    for &(stride, iters) in &[(8usize, 300usize), (4, 500), (2, 800), (1, 2500)] {
        for _ in 0..iters {
            for i in 0..n {
                let im2 = (i + 2 * n - 2 * stride) % n;
                let im1 = (i + n - stride) % n;
                let ip1 = (i + stride) % n;
                let ip2 = (i + 2 * stride) % n;
                let c = centres[i];
                let a = p(&o, im2) - p(&o, im1) * 2.0 + c;
                let b = p(&o, im1) + p(&o, ip1) - c * 2.0;
                let cc = c - p(&o, ip1) * 2.0 + p(&o, ip2);
                let nr = rights[i];
                let want = (2.0 * nr.dot(b) - nr.dot(a) - nr.dot(cc)) / 6.0;
                o[i] = clamp(o[i] + 1.3 * (want - o[i]), -limits[i], limits[i]);
            }
        }
    }
    // Light periodic smoothing so derivatives stay silky (as the Test Pad generator's [1, 2, 1] × 4)
    let o = super::smooth_periodic(&o, 4);
    for (i, smp) in track.samples.iter_mut().enumerate() {
        smp.racing_line = clamp(o[i], -limits[i], limits[i]);
    }
    track.compute_line_curvature();
}

#[cfg(test)]
mod tests {
    use crate::track::builder;

    #[test]
    fn line_cuts_the_apex() {
        let t = builder::build("test_pad").unwrap();
        // Turn 2 (the hairpin, a right-hander) must have the line on its inside (+ right) at the apex
        let apex = t.turns.iter().find(|x| x.number == 2).unwrap().s;
        let p = t.point_at(apex);
        assert!(p.racing_line > 2.0, "hairpin apex offset {}", p.racing_line);
        // Over the lap the line bends less than the centreline (the energy it minimises), same estimator for both
        let n = t.samples.len();
        let line: Vec<_> = t.samples.iter().map(|s| s.pos + s.right * s.racing_line).collect();
        let centre: Vec<_> = t.samples.iter().map(|s| s.pos).collect();
        let energy = |pts: &Vec<crate::Vec2>| -> f64 {
            (0..n).map(|i| crate::track::menger_curvature(pts[(i + n - 1) % n], pts[i], pts[(i + 1) % n]).powi(2)).sum()
        };
        let (kl, kc) = (energy(&line), energy(&centre));
        assert!(kl < 0.9 * kc, "line {kl} vs centre {kc}");
    }
}
