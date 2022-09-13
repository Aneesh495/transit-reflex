use serde::{Deserialize, Serialize};

use crate::vec::Vec3;

/// Scalar 5th-order (quintic) minimum-jerk trajectory segment `p(t) = sum_{i=0..5} c_i * t^i`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct QuinticPoly1D {
    pub coeffs: [f64; 6],
    pub duration_secs: f64,
}

impl QuinticPoly1D {
    /// Solves exact unique minimum-jerk quintic matching position, velocity, and acceleration boundary conditions.
    pub fn from_boundary(
        p0: f64,
        v0: f64,
        a0: f64,
        p1: f64,
        v1: f64,
        a1: f64,
        duration_secs: f64,
    ) -> Self {
        let t = duration_secs.max(1e-4);
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t3 * t;
        let t5 = t4 * t;

        let c0 = p0;
        let c1 = v0;
        let c2 = 0.5 * a0;

        let dp = p1 - (c0 + c1 * t + c2 * t2);
        let dv = v1 - (c1 + 2.0 * c2 * t);
        let da = a1 - 2.0 * c2;

        let c3 = (10.0 * dp - 4.0 * dv * t + 0.5 * da * t2) / t3;
        let c4 = (-15.0 * dp + 7.0 * dv * t - da * t2) / t4;
        let c5 = (6.0 * dp - 3.0 * dv * t + 0.5 * da * t2) / t5;

        Self {
            coeffs: [c0, c1, c2, c3, c4, c5],
            duration_secs: t,
        }
    }

    /// Evaluates `(pos, vel, acc, jerk)` at time `t_secs in [0, duration_secs]`.
    pub fn eval_kinematics(&self, t_secs: f64) -> (f64, f64, f64, f64) {
        let t = t_secs.clamp(0.0, self.duration_secs);
        let [c0, c1, c2, c3, c4, c5] = self.coeffs;
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t3 * t;
        let t5 = t4 * t;

        let pos = c0 + c1 * t + c2 * t2 + c3 * t3 + c4 * t4 + c5 * t5;
        let vel = c1 + 2.0 * c2 * t + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4;
        let acc = 2.0 * c2 + 6.0 * c3 * t + 12.0 * c4 * t2 + 20.0 * c5 * t3;
        let jerk = 6.0 * c3 + 24.0 * c4 * t + 60.0 * c5 * t2;
        (pos, vel, acc, jerk)
    }
}

/// Sampled 3D quintic corridor motion curve with analytical peak acceleration and jerk diagnostics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MinimumJerkPath3D {
    pub duration_secs: f64,
    pub positions: Vec<Vec3>,
    pub velocities: Vec<Vec3>,
    pub arc_length_m: f64,
    pub max_accel_mps2: f64,
    pub rms_jerk_mps3: f64,
}

/// Generates a smooth minimum-jerk 3D trajectory over `steps` subdivisions between boundary states.
pub fn sample_minimum_jerk_3d(
    p0: Vec3,
    v0: Vec3,
    a0: Vec3,
    p1: Vec3,
    v1: Vec3,
    a1: Vec3,
    duration_secs: f64,
    steps: usize,
) -> MinimumJerkPath3D {
    let qx = QuinticPoly1D::from_boundary(p0.x, v0.x, a0.x, p1.x, v1.x, a1.x, duration_secs);
    let qy = QuinticPoly1D::from_boundary(p0.y, v0.y, a0.y, p1.y, v1.y, a1.y, duration_secs);
    let qz = QuinticPoly1D::from_boundary(p0.z, v0.z, a0.z, p1.z, v1.z, a1.z, duration_secs);

    let n = steps.max(2);
    let mut positions = Vec::with_capacity(n);
    let mut velocities = Vec::with_capacity(n);
    let mut arc_len = 0.0f64;
    let mut max_acc = 0.0f64;
    let mut sum_jerk_sq = 0.0f64;

    for i in 0..n {
        let t = duration_secs * ((i as f64) / ((n - 1) as f64));
        let (px, vx, ax, jx) = qx.eval_kinematics(t);
        let (py, vy, ay, jy) = qy.eval_kinematics(t);
        let (pz, vz, az, jz) = qz.eval_kinematics(t);

        let pos = Vec3::new(px, py, pz);
        let vel = Vec3::new(vx, vy, vz);
        let acc_norm = (ax * ax + ay * ay + az * az).sqrt();
        let jerk_sq = jx * jx + jy * jy + jz * jz;

        if let Some(prev) = positions.last() {
            arc_len += (pos - *prev).len();
        }
        if acc_norm > max_acc {
            max_acc = acc_norm;
        }
        sum_jerk_sq += jerk_sq;

        positions.push(pos);
        velocities.push(vel);
    }

    MinimumJerkPath3D {
        duration_secs,
        positions,
        velocities,
        arc_length_m: arc_len,
        max_accel_mps2: max_acc,
        rms_jerk_mps3: (sum_jerk_sq / (n as f64)).sqrt(),
    }
}
