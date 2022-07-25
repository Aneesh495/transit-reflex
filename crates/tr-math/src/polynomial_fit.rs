use serde::{Deserialize, Serialize};

use crate::interval::Interval;
use crate::matrix_ops::MatrixF64;

/// Fitted polynomial `sum_{k=0..deg} coeffs[k] * x^k` over normalized coordinate `u in [-1, 1]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PolynomialFit {
    pub degree: usize,
    pub x_min: f64,
    pub x_max: f64,
    pub coeffs: Vec<f64>,
    pub rmse: f64,
}

impl PolynomialFit {
    /// Evaluates polynomial at scalar `x` using Horner's scheme mapped to normalized `[-1, 1]`.
    pub fn eval(&self, x: f64) -> f64 {
        let u = normalize_coord(x, self.x_min, self.x_max);
        let mut acc = 0.0_f64;
        for &c in self.coeffs.iter().rev() {
            acc = acc * u + c;
        }
        acc
    }

    /// Evaluates conservative interval enclosure over `x in interval` via Horner interval arithmetic.
    pub fn eval_interval(&self, x: Interval) -> Interval {
        let u_lo = normalize_coord(x.min, self.x_min, self.x_max);
        let u_hi = normalize_coord(x.max, self.x_min, self.x_max);
        let u = Interval::new(u_lo.min(u_hi), u_lo.max(u_hi));
        let mut acc = Interval::point(0.0);
        for &c in self.coeffs.iter().rev() {
            acc = acc.mul(u).add(Interval::point(c));
        }
        acc
    }
}

/// Evaluates Legendre polynomial `P_n(u)` iteratively on `u in [-1, 1]`.
pub fn legendre_poly(n: usize, u: f64) -> f64 {
    if n == 0 {
        return 1.0;
    }
    if n == 1 {
        return u;
    }
    let mut p0 = 1.0_f64;
    let mut p1 = u;
    for k in 2..=n {
        let kf = k as f64;
        let p2 = ((2.0 * kf - 1.0) * u * p1 - (kf - 1.0) * p0) / kf;
        p0 = p1;
        p1 = p2;
    }
    p1
}

/// Fits a monomial basis polynomial of `degree` on `(xs, ys)` via regularized normal equations.
pub fn fit_polynomial_ridge(
    xs: &[f64],
    ys: &[f64],
    degree: usize,
    ridge_lambda: f64,
) -> Result<PolynomialFit, String> {
    if xs.len() != ys.len() || xs.is_empty() {
        return Err("sample vectors must be equal length and non-empty".into());
    }
    let x_min = xs.iter().copied().fold(f64::INFINITY, f64::min);
    let x_max = xs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let n = xs.len();
    let cols = degree + 1;
    let mut design = MatrixF64::zeros(n, cols);

    for (r, &x) in xs.iter().enumerate() {
        let u = normalize_coord(x, x_min, x_max);
        let mut pow_u = 1.0_f64;
        for c in 0..cols {
            design.set(r, c, pow_u);
            pow_u *= u;
        }
    }

    let coeffs = design.solve_ridge_regression(ys, ridge_lambda)?;
    let fit = PolynomialFit {
        degree,
        x_min,
        x_max,
        coeffs,
        rmse: 0.0,
    };
    let mut sq_err = 0.0_f64;
    for (&x, &y) in xs.iter().zip(ys.iter()) {
        let d = fit.eval(x) - y;
        sq_err += d * d;
    }
    Ok(PolynomialFit {
        rmse: (sq_err / (n as f64)).sqrt(),
        ..fit
    })
}

/// Computes `n`-th Chebyshev node `cos((2k+1)*pi / (2n))` mapped onto `[a, b]`.
pub fn chebyshev_nodes(a: f64, b: f64, count: usize) -> Vec<f64> {
    let n = count.max(1);
    let mid = 0.5 * (a + b);
    let half = 0.5 * (b - a);
    (0..n)
        .map(|k| {
            let theta = ((2 * k + 1) as f64) * std::f64::consts::PI / ((2 * n) as f64);
            mid + half * theta.cos()
        })
        .collect()
}

/// Richardson-extrapolated O(h^4) numerical derivative at `x`.
pub fn richardson_derivative<F>(f: F, x: f64, h: f64) -> f64
where
    F: Fn(f64) -> f64,
{
    let step = h.abs().max(1e-6);
    let d1 = (f(x + step) - f(x - step)) / (2.0 * step);
    let h2 = 0.5 * step;
    let d2 = (f(x + h2) - f(x - h2)) / (2.0 * h2);
    (4.0 * d2 - d1) / 3.0
}

/// Composite Simpson quadrature on `[a, b]` with `2 * half_panels` sub-intervals.
pub fn simpson_quadrature<F>(f: F, a: f64, b: f64, half_panels: usize) -> f64
where
    F: Fn(f64) -> f64,
{
    let n = (half_panels.max(1)) * 2;
    let h = (b - a) / (n as f64);
    let mut sum = f(a) + f(b);
    for i in 1..n {
        let x = a + (i as f64) * h;
        sum += if i % 2 == 1 { 4.0 * f(x) } else { 2.0 * f(x) };
    }
    sum * (h / 3.0)
}

fn normalize_coord(x: f64, min_v: f64, max_v: f64) -> f64 {
    let span = (max_v - min_v).abs();
    if span <= 1e-12 {
        0.0
    } else {
        2.0 * ((x - min_v) / (max_v - min_v)) - 1.0
    }
}
