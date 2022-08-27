use serde::{Deserialize, Serialize};

use crate::matrix_ops::MatrixF64;
use crate::vec::Vec3;

/// Single 3D fixed-lag Rauch-Tung-Striebel state estimate with posterior covariance trace.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SmoothedKinematicsSample {
    pub tick: u64,
    pub position_m: Vec3,
    pub velocity_mps: Vec3,
    pub acceleration_mps2: Vec3,
    pub position_std_m: f64,
    pub velocity_std_mps: f64,
    pub innovation_norm: f64,
}

/// Complete fixed-lag RTS smoothed 3D corridor trajectory reconstruction.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SmootherTrajectoryReport {
    pub dt_secs: f64,
    pub samples: Vec<SmoothedKinematicsSample>,
    pub mean_innovation_norm: f64,
    pub max_position_std_m: f64,
    pub max_speed_mps: f64,
    pub energy_consistency_residual: f64,
}

#[derive(Debug, Clone)]
struct AxisFilterStep {
    x_pred: [f64; 3],
    p_pred: [[f64; 3]; 3],
    x_filt: [f64; 3],
    p_filt: [[f64; 3]; 3],
    innovation: f64,
}

fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let mut sum = 0.0;
            for k in 0..3 {
                sum += a[i][k] * b[k][j];
            }
            out[i][j] = sum;
        }
    }
    out
}

fn mat3_mul_trans(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let mut sum = 0.0;
            for k in 0..3 {
                sum += a[i][k] * b[j][k];
            }
            out[i][j] = sum;
        }
    }
    out
}

fn mat3_add(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][j] + b[i][j];
        }
    }
    out
}

fn mat3_sub(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][j] - b[i][j];
        }
    }
    out
}

fn mat3_vec(a: &[[f64; 3]; 3], v: &[f64; 3]) -> [f64; 3] {
    [
        a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
        a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
        a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2],
    ]
}

fn mat3_invert(m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut raw = Vec::with_capacity(9);
    for row in m {
        raw.extend_from_slice(row);
    }
    if let Ok(mat) = MatrixF64::from_vec(3, 3, raw) {
        let e0 = mat.solve_linear(&[1.0, 0.0, 0.0]);
        let e1 = mat.solve_linear(&[0.0, 1.0, 0.0]);
        let e2 = mat.solve_linear(&[0.0, 0.0, 1.0]);
        if let (Ok(c0), Ok(c1), Ok(c2)) = (e0, e1, e2) {
            return [
                [c0[0], c1[0], c2[0]],
                [c0[1], c1[1], c2[1]],
                [c0[2], c1[2], c2[2]],
            ];
        }
    }
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

/// Runs a scalar 3-state `[pos, vel, acc]` forward Kalman filter + backward RTS smoother.
fn smooth_scalar_axis(
    measurements: &[f64],
    dt: f64,
    process_jerk_var: f64,
    meas_var: f64,
) -> (Vec<[f64; 3]>, Vec<[[f64; 3]; 3]>, Vec<f64>) {
    let n = measurements.len();
    if n == 0 {
        return (Vec::new(), Vec::new(), Vec::new());
    }

    let dt2 = 0.5 * dt * dt;
    let f = [[1.0, dt, dt2], [0.0, 1.0, dt], [0.0, 0.0, 1.0]];

    let dt3 = dt * dt * dt;
    let dt4 = dt3 * dt;
    let dt5 = dt4 * dt;
    let q = [
        [process_jerk_var * dt5 / 20.0, process_jerk_var * dt4 / 8.0, process_jerk_var * dt3 / 6.0],
        [process_jerk_var * dt4 / 8.0, process_jerk_var * dt3 / 3.0, process_jerk_var * dt2],
        [process_jerk_var * dt3 / 6.0, process_jerk_var * dt2, process_jerk_var * dt],
    ];

    let mut forward = Vec::with_capacity(n);
    let init_v = if n >= 2 {
        (measurements[1] - measurements[0]) / dt.max(1e-6)
    } else {
        0.0
    };
    let mut x = [measurements[0], init_v, 0.0];
    let mut p = [[meas_var, 0.0, 0.0], [0.0, 4.0, 0.0], [0.0, 0.0, 9.0]];

    for (k, &z_meas) in measurements.iter().enumerate() {
        let (x_pred, p_pred) = if k == 0 {
            (x, p)
        } else {
            let xp = mat3_vec(&f, &x);
            let fp = mat3_mul(&f, &p);
            let pp = mat3_add(&mat3_mul_trans(&fp, &f), &q);
            (xp, pp)
        };

        let innov = z_meas - x_pred[0];
        let s = (p_pred[0][0] + meas_var).max(1e-9);
        let k_gain = [p_pred[0][0] / s, p_pred[1][0] / s, p_pred[2][0] / s];

        let mut x_filt = x_pred;
        for i in 0..3 {
            x_filt[i] += k_gain[i] * innov;
        }

        // Standard covariance update P_filt = (I - K H) P_pred with symmetry projection.
        let mut p_filt = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                p_filt[i][j] = p_pred[i][j] - k_gain[i] * p_pred[0][j];
            }
        }
        for i in 0..3 {
            for j in (i + 1)..3 {
                let avg = 0.5 * (p_filt[i][j] + p_filt[j][i]);
                p_filt[i][j] = avg;
                p_filt[j][i] = avg;
            }
            p_filt[i][i] = p_filt[i][i].max(1e-9);
        }

        x = x_filt;
        p = p_filt;
        forward.push(AxisFilterStep {
            x_pred,
            p_pred,
            x_filt,
            p_filt,
            innovation: innov.abs(),
        });
    }

    let mut x_smooth = vec![[0.0; 3]; n];
    let mut p_smooth = vec![[[0.0; 3]; 3]; n];
    let mut innovs = Vec::with_capacity(n);
    for st in &forward {
        innovs.push(st.innovation);
    }

    x_smooth[n - 1] = forward[n - 1].x_filt;
    p_smooth[n - 1] = forward[n - 1].p_filt;

    for k in (0..(n - 1)).rev() {
        let p_next_inv = mat3_invert(&forward[k + 1].p_pred);
        let pf_ft = mat3_mul_trans(&forward[k].p_filt, &f);
        let c_gain = mat3_mul(&pf_ft, &p_next_inv);

        let dx = [
            x_smooth[k + 1][0] - forward[k + 1].x_pred[0],
            x_smooth[k + 1][1] - forward[k + 1].x_pred[1],
            x_smooth[k + 1][2] - forward[k + 1].x_pred[2],
        ];
        let corr = mat3_vec(&c_gain, &dx);
        x_smooth[k] = [
            forward[k].x_filt[0] + corr[0],
            forward[k].x_filt[1] + corr[1],
            forward[k].x_filt[2] + corr[2],
        ];

        let dp = mat3_sub(&p_smooth[k + 1], &forward[k + 1].p_pred);
        let cd = mat3_mul(&c_gain, &dp);
        p_smooth[k] = mat3_add(&forward[k].p_filt, &mat3_mul_trans(&cd, &c_gain));
    }

    (x_smooth, p_smooth, innovs)
}

/// Reconstructs smoothed 3D position, velocity, acceleration, and uncertainty envelopes from
/// noisy or quantized trajectory observations using decoupled 3-axis fixed-lag RTS smoothing.
pub fn rts_smooth_trajectory_3d(
    ticks: &[u64],
    positions: &[Vec3],
    dt_secs: f64,
    process_jerk_var: f64,
    meas_noise_var: f64,
) -> SmootherTrajectoryReport {
    let n = ticks.len().min(positions.len());
    if n == 0 {
        return SmootherTrajectoryReport {
            dt_secs,
            samples: Vec::new(),
            mean_innovation_norm: 0.0,
            max_position_std_m: 0.0,
            max_speed_mps: 0.0,
            energy_consistency_residual: 0.0,
        };
    }

    let xs: Vec<f64> = positions[..n].iter().map(|p| p.x).collect();
    let ys: Vec<f64> = positions[..n].iter().map(|p| p.y).collect();
    let zs: Vec<f64> = positions[..n].iter().map(|p| p.z).collect();

    let (sx, px, ix) = smooth_scalar_axis(&xs, dt_secs, process_jerk_var, meas_noise_var);
    let (sy, py, iy) = smooth_scalar_axis(&ys, dt_secs, process_jerk_var, meas_noise_var);
    let (sz, pz, iz) = smooth_scalar_axis(&zs, dt_secs, process_jerk_var, meas_noise_var);

    let mut samples = Vec::with_capacity(n);
    let mut sum_innov = 0.0f64;
    let mut max_pos_std = 0.0f64;
    let mut max_speed = 0.0f64;

    for i in 0..n {
        let pos = Vec3::new(sx[i][0], sy[i][0], sz[i][0]);
        let vel = Vec3::new(sx[i][1], sy[i][1], sz[i][1]);
        let acc = Vec3::new(sx[i][2], sy[i][2], sz[i][2]);
        let pos_var = (px[i][0][0].max(0.0) + py[i][0][0].max(0.0) + pz[i][0][0].max(0.0)).max(0.0);
        let vel_var = (px[i][1][1].max(0.0) + py[i][1][1].max(0.0) + pz[i][1][1].max(0.0)).max(0.0);
        let pos_std = pos_var.sqrt();
        let vel_std = vel_var.sqrt();
        let innov = (ix[i] * ix[i] + iy[i] * iy[i] + iz[i] * iz[i]).sqrt();

        sum_innov += innov;
        if pos_std > max_pos_std {
            max_pos_std = pos_std;
        }
        let spd = vel.len();
        if spd > max_speed {
            max_speed = spd;
        }

        samples.push(SmoothedKinematicsSample {
            tick: ticks[i],
            position_m: pos,
            velocity_mps: vel,
            acceleration_mps2: acc,
            position_std_m: pos_std,
            velocity_std_mps: vel_std,
            innovation_norm: innov,
        });
    }

    // Measure average second-order work-energy drift between successive velocity steps.
    let mut energy_res = 0.0f64;
    if samples.len() >= 2 {
        for pair in samples.windows(2) {
            let dv2 = 0.5 * (pair[1].velocity_mps.len_sq() - pair[0].velocity_mps.len_sq());
            let disp = pair[1].position_m - pair[0].position_m;
            let avg_acc = (pair[0].acceleration_mps2 + pair[1].acceleration_mps2) * 0.5;
            let work = avg_acc.dot(disp);
            energy_res += (dv2 - work).abs();
        }
        energy_res /= (samples.len() - 1) as f64;
    }

    SmootherTrajectoryReport {
        dt_secs,
        samples,
        mean_innovation_norm: sum_innov / (n as f64),
        max_position_std_m: max_pos_std,
        max_speed_mps: max_speed,
        energy_consistency_residual: energy_res,
    }
}
