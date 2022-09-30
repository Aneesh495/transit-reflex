use serde::{Deserialize, Serialize};

/// Monotonicity-preserving Piecewise Cubic Hermite Interpolating Polynomial (PCHIP).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PchipCurve {
    pub xs: Vec<f64>,
    pub ys: Vec<f64>,
    pub slopes: Vec<f64>,
}

impl PchipCurve {
    /// Fits a shape-preserving PCHIP spline over strictly increasing knot abscissae `xs`.
    pub fn fit(xs: Vec<f64>, ys: Vec<f64>) -> Result<Self, String> {
        let n = xs.len();
        if n < 2 || n != ys.len() {
            return Err("PCHIP requires matching slices of length >= 2".into());
        }
        for i in 1..n {
            if xs[i] <= xs[i - 1] {
                return Err("PCHIP knots must be strictly increasing".into());
            }
        }

        let mut h = Vec::with_capacity(n - 1);
        let mut delta = Vec::with_capacity(n - 1);
        for i in 0..(n - 1) {
            let hi = xs[i + 1] - xs[i];
            h.push(hi);
            delta.push((ys[i + 1] - ys[i]) / hi);
        }

        let mut d = vec![0.0f64; n];
        if n == 2 {
            d[0] = delta[0];
            d[1] = delta[0];
        } else {
            for k in 1..(n - 1) {
                if delta[k - 1] * delta[k] > 0.0 {
                    let w1 = 2.0 * h[k] + h[k - 1];
                    let w2 = h[k] + 2.0 * h[k - 1];
                    d[k] = (w1 + w2) / (w1 / delta[k - 1] + w2 / delta[k]);
                } else {
                    d[k] = 0.0;
                }
            }
            d[0] = Self::edge_slope(h[0], h[1], delta[0], delta[1]);
            d[n - 1] = Self::edge_slope(h[n - 2], h[n - 3], delta[n - 2], delta[n - 3]);
        }

        Ok(Self { xs, ys, slopes: d })
    }

    fn edge_slope(h0: f64, h1: f64, del0: f64, del1: f64) -> f64 {
        let mut s = ((2.0 * h0 + h1) * del0 - h0 * del1) / (h0 + h1).max(1e-9);
        if s * del0 <= 0.0 {
            s = 0.0;
        } else if (del0 * del1 <= 0.0) && (s.abs() > 3.0 * del0.abs()) {
            s = 3.0 * del0;
        }
        s
    }

    /// Evaluates shape-preserving cubic Hermite spline clamped to endpoint knot range.
    pub fn eval(&self, x: f64) -> f64 {
        let n = self.xs.len();
        if x <= self.xs[0] {
            return self.ys[0];
        }
        if x >= self.xs[n - 1] {
            return self.ys[n - 1];
        }
        let idx = self
            .xs
            .partition_point(|&xk| xk <= x)
            .saturating_sub(1)
            .min(n - 2);
        let h = self.xs[idx + 1] - self.xs[idx];
        let t = ((x - self.xs[idx]) / h).clamp(0.0, 1.0);
        let t2 = t * t;
        let t3 = t2 * t;

        let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        let h10 = t3 - 2.0 * t2 + t;
        let h01 = -2.0 * t3 + 3.0 * t2;
        let h11 = t3 - t2;

        h00 * self.ys[idx]
            + h10 * h * self.slopes[idx]
            + h01 * self.ys[idx + 1]
            + h11 * h * self.slopes[idx + 1]
    }
}
