//! 1D piecewise-linear lookup table (`src/lib/sim/lut.ts`): sorted `(x, y)` pairs, clamped outside the domain.

#[derive(Debug, Clone)]
pub struct Lut {
    xs: Vec<f64>,
    ys: Vec<f64>,
    slopes: Vec<f64>,
}

impl Lut {
    pub fn new(points: &[(f64, f64)]) -> Self {
        assert!(!points.is_empty(), "Lut requires at least one point");
        let mut sorted = points.to_vec();
        sorted.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        let xs: Vec<f64> = sorted.iter().map(|p| p.0).collect();
        let ys: Vec<f64> = sorted.iter().map(|p| p.1).collect();
        let slopes = (0..xs.len().saturating_sub(1))
            .map(|i| {
                let dx = xs[i + 1] - xs[i];
                if dx != 0.0 {
                    (ys[i + 1] - ys[i]) / dx
                } else {
                    0.0
                }
            })
            .collect();
        Lut { xs, ys, slopes }
    }

    pub fn min_x(&self) -> f64 {
        self.xs[0]
    }
    pub fn max_x(&self) -> f64 {
        *self.xs.last().unwrap()
    }
    pub fn max_y(&self) -> f64 {
        self.ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
    }
    /// x of the largest y (first one on a plateau)
    pub fn argmax_x(&self) -> f64 {
        let mut best = 0;
        for i in 0..self.ys.len() {
            if self.ys[i] > self.ys[best] {
                best = i;
            }
        }
        self.xs[best]
    }
    pub fn points(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.xs.iter().cloned().zip(self.ys.iter().cloned())
    }

    pub fn eval(&self, x: f64) -> f64 {
        let n = self.xs.len();
        if n == 1 || x <= self.xs[0] {
            return self.ys[0];
        }
        if x >= self.xs[n - 1] {
            return self.ys[n - 1];
        }
        // Binary search for the bracketing segment
        let mut lo = 0;
        let mut hi = n - 1;
        while hi - lo > 1 {
            let mid = (lo + hi) >> 1;
            if self.xs[mid] <= x {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        self.ys[lo] + (x - self.xs[lo]) * self.slopes[lo]
    }

    /// A table with every y multiplied by `k`
    pub fn scaled(&self, k: f64) -> Lut {
        let pts: Vec<(f64, f64)> = self.points().map(|(x, y)| (x, y * k)).collect();
        Lut::new(&pts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn interpolates_and_clamps() {
        let l = Lut::new(&[(0.0, 0.0), (10.0, 100.0), (20.0, 50.0)]);
        assert_eq!(l.eval(-5.0), 0.0);
        assert_eq!(l.eval(5.0), 50.0);
        assert_eq!(l.eval(15.0), 75.0);
        assert_eq!(l.eval(25.0), 50.0);
        assert_eq!(l.max_y(), 100.0);
        assert_eq!(l.argmax_x(), 10.0);
    }
    #[test]
    fn sorts_input() {
        let l = Lut::new(&[(10.0, 1.0), (0.0, 0.0)]);
        assert_eq!(l.eval(5.0), 0.5);
    }
}
