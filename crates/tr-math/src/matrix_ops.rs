use serde::{Deserialize, Serialize};

/// Dense row-major real matrix for least-squares fitting, covariance updates, and linearized dynamics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MatrixF64 {
    pub rows: usize,
    pub cols: usize,
    pub data: Vec<f64>,
}

impl MatrixF64 {
    pub fn zeros(rows: usize, cols: usize) -> Self {
        Self {
            rows,
            cols,
            data: vec![0.0; rows * cols],
        }
    }

    pub fn identity(n: usize) -> Self {
        let mut m = Self::zeros(n, n);
        for i in 0..n {
            m.set(i, i, 1.0);
        }
        m
    }

    pub fn from_vec(rows: usize, cols: usize, data: Vec<f64>) -> Result<Self, String> {
        if data.len() != rows * cols {
            return Err(format!(
                "matrix dimension mismatch: {}x{} != {}",
                rows,
                cols,
                data.len()
            ));
        }
        Ok(Self { rows, cols, data })
    }

    #[inline]
    pub fn get(&self, r: usize, c: usize) -> f64 {
        self.data[r * self.cols + c]
    }

    #[inline]
    pub fn set(&mut self, r: usize, c: usize, val: f64) {
        self.data[r * self.cols + c] = val;
    }

    pub fn transpose(&self) -> Self {
        let mut out = Self::zeros(self.cols, self.rows);
        for r in 0..self.rows {
            for c in 0..self.cols {
                out.set(c, r, self.get(r, c));
            }
        }
        out
    }

    pub fn add(&self, other: &Self) -> Result<Self, String> {
        if self.rows != other.rows || self.cols != other.cols {
            return Err("matrix addition dimension mismatch".into());
        }
        let data = self
            .data
            .iter()
            .zip(other.data.iter())
            .map(|(a, b)| a + b)
            .collect();
        Ok(Self {
            rows: self.rows,
            cols: self.cols,
            data,
        })
    }

    pub fn mul(&self, other: &Self) -> Result<Self, String> {
        if self.cols != other.rows {
            return Err(format!(
                "matrix multiply mismatch: ({}x{}) * ({}x{})",
                self.rows, self.cols, other.rows, other.cols
            ));
        }
        let mut out = Self::zeros(self.rows, other.cols);
        for i in 0..self.rows {
            for k in 0..self.cols {
                let aik = self.get(i, k);
                if aik == 0.0 {
                    continue;
                }
                for j in 0..other.cols {
                    let cur = out.get(i, j);
                    out.set(i, j, cur + aik * other.get(k, j));
                }
            }
        }
        Ok(out)
    }

    pub fn mul_vec(&self, v: &[f64]) -> Result<Vec<f64>, String> {
        if v.len() != self.cols {
            return Err("matrix-vector dimension mismatch".into());
        }
        let mut out = vec![0.0_f64; self.rows];
        for r in 0..self.rows {
            let mut acc = 0.0_f64;
            for c in 0..self.cols {
                acc += self.get(r, c) * v[c];
            }
            out[r] = acc;
        }
        Ok(out)
    }

    pub fn frobenius_norm(&self) -> f64 {
        self.data.iter().map(|x| x * x).sum::<f64>().sqrt()
    }

    pub fn trace(&self) -> f64 {
        let n = self.rows.min(self.cols);
        (0..n).map(|i| self.get(i, i)).sum()
    }

    /// Computes lower-triangular Cholesky factor `L` such that `A = L * L^T` for symmetric positive definite `A`.
    pub fn cholesky(&self) -> Result<Self, String> {
        if self.rows != self.cols || self.rows == 0 {
            return Err("Cholesky requires non-empty square matrix".into());
        }
        let n = self.rows;
        let mut l = Self::zeros(n, n);
        for i in 0..n {
            for j in 0..=i {
                let mut sum = self.get(i, j);
                for k in 0..j {
                    sum -= l.get(i, k) * l.get(j, k);
                }
                if i == j {
                    if sum <= 1e-14 {
                        return Err("matrix is not symmetric positive definite".into());
                    }
                    l.set(i, j, sum.sqrt());
                } else {
                    let diag = l.get(j, j);
                    l.set(i, j, sum / diag);
                }
            }
        }
        Ok(l)
    }

    /// Solves `A * x = b` via Gaussian elimination with partial pivoting.
    pub fn solve_linear(&self, rhs: &[f64]) -> Result<Vec<f64>, String> {
        if self.rows != self.cols || self.rows != rhs.len() || self.rows == 0 {
            return Err("linear solve requires compatible non-empty square matrix".into());
        }
        let n = self.rows;
        let mut a = self.clone();
        let mut b = rhs.to_vec();

        for col in 0..n {
            let mut pivot_row = col;
            let mut pivot_val = a.get(col, col).abs();
            for r in (col + 1)..n {
                let cand = a.get(r, col).abs();
                if cand > pivot_val {
                    pivot_val = cand;
                    pivot_row = r;
                }
            }
            if pivot_val <= 1e-14 {
                return Err("singular matrix in Gaussian elimination".into());
            }
            if pivot_row != col {
                for c in 0..n {
                    let tmp = a.get(col, c);
                    a.set(col, c, a.get(pivot_row, c));
                    a.set(pivot_row, c, tmp);
                }
                b.swap(col, pivot_row);
            }

            let diag = a.get(col, col);
            for r in (col + 1)..n {
                let factor = a.get(r, col) / diag;
                if factor.abs() <= 1e-18 {
                    continue;
                }
                for c in col..n {
                    let v = a.get(r, c) - factor * a.get(col, c);
                    a.set(r, c, v);
                }
                b[r] -= factor * b[col];
            }
        }

        let mut x = vec![0.0_f64; n];
        for i in (0..n).rev() {
            let mut acc = b[i];
            for j in (i + 1)..n {
                acc -= a.get(i, j) * x[j];
            }
            x[i] = acc / a.get(i, i);
        }
        Ok(x)
    }

    /// Solves ridge-regularized least squares `(X^T X + lambda * I) w = X^T y`.
    pub fn solve_ridge_regression(&self, targets: &[f64], ridge_lambda: f64) -> Result<Vec<f64>, String> {
        if self.rows != targets.len() || self.rows == 0 || self.cols == 0 {
            return Err("ridge regression dimension mismatch".into());
        }
        let xt = self.transpose();
        let mut xtx = xt.mul(self)?;
        for i in 0..self.cols {
            let cur = xtx.get(i, i);
            xtx.set(i, i, cur + ridge_lambda.max(1e-10));
        }
        let xty = xt.mul_vec(targets)?;
        xtx.solve_linear(&xty)
    }

    /// Computes symmetric real eigenvalues via classical cyclic Jacobi sweeps (`max_sweeps`).
    pub fn symmetric_jacobi_eigenvalues(&self, max_sweeps: usize) -> Result<Vec<f64>, String> {
        if self.rows != self.cols || self.rows == 0 {
            return Err("Jacobi solver requires non-empty square matrix".into());
        }
        let n = self.rows;
        let mut a = self.clone();
        for _ in 0..max_sweeps.max(1) {
            let mut max_off = 0.0_f64;
            for p in 0..n {
                for q in (p + 1)..n {
                    let apq = a.get(p, q);
                    max_off = max_off.max(apq.abs());
                    if apq.abs() <= 1e-12 {
                        continue;
                    }
                    let app = a.get(p, p);
                    let aqq = a.get(q, q);
                    let tau = (aqq - app) / (2.0 * apq);
                    let t = if tau >= 0.0 {
                        1.0 / (tau + (1.0 + tau * tau).sqrt())
                    } else {
                        -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                    };
                    let c = 1.0 / (1.0 + t * t).sqrt();
                    let s = t * c;

                    a.set(p, p, app - t * apq);
                    a.set(q, q, aqq + t * apq);
                    a.set(p, q, 0.0);
                    a.set(q, p, 0.0);

                    for r in 0..n {
                        if r == p || r == q {
                            continue;
                        }
                        let arp = a.get(r, p);
                        let arq = a.get(r, q);
                        let np = c * arp - s * arq;
                        let nq = s * arp + c * arq;
                        a.set(r, p, np);
                        a.set(p, r, np);
                        a.set(r, q, nq);
                        a.set(q, r, nq);
                    }
                }
            }
            if max_off <= 1e-11 {
                break;
            }
        }
        let mut evals: Vec<f64> = (0..n).map(|i| a.get(i, i)).collect();
        evals.sort_by(|u, v| v.total_cmp(u));
        Ok(evals)
    }

    /// Modified Gram-Schmidt QR decomposition returning `(Q, R)` where `Q * R == self`.
    pub fn qr_decompose(&self) -> Result<(Self, Self), String> {
        if self.rows < self.cols || self.cols == 0 {
            return Err("QR requires rows >= cols > 0".into());
        }
        let m = self.rows;
        let n = self.cols;
        let mut q = Self::zeros(m, n);
        let mut r = Self::zeros(n, n);

        let mut cols: Vec<Vec<f64>> = (0..n)
            .map(|c| (0..m).map(|row| self.get(row, c)).collect())
            .collect();

        for k in 0..n {
            for i in 0..k {
                let dot: f64 = (0..m).map(|row| q.get(row, i) * cols[k][row]).sum();
                r.set(i, k, dot);
                for row in 0..m {
                    cols[k][row] -= dot * q.get(row, i);
                }
            }
            let norm = cols[k].iter().map(|v| v * v).sum::<f64>().sqrt();
            if norm <= 1e-14 {
                return Err("rank-deficient matrix in QR decomposition".into());
            }
            r.set(k, k, norm);
            let inv = 1.0 / norm;
            for row in 0..m {
                q.set(row, k, cols[k][row] * inv);
            }
        }
        Ok((q, r))
    }
}
