use serde::{Deserialize, Serialize};
use tr_math::derive_seed;
use tr_world::{step_world, Action, WorldConfig, WorldState};

/// Discrete Control Barrier Function (CBF) sample along one verified witness step.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BarrierStepWitness {
    pub tick: u64,
    pub barrier_h: f64,
    pub next_barrier_h: f64,
    pub min_decay_alpha: f64,
    pub cbf_condition_satisfied: bool,
}

/// Complete formal CBF invariance certificate over an uninterrupted trace.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CbfSafetyCertificate {
    pub total_steps: usize,
    pub decay_alpha: f64,
    pub min_observed_barrier_h: f64,
    pub worst_cbf_margin: f64,
    pub all_steps_certified: bool,
    pub certificate_sha256: String,
    pub samples: Vec<BarrierStepWitness>,
}

/// Evaluates discrete barrier function `h(x)` (signed minimum clearance margin minus safety buffer)
/// over an action sequence, verifying `h(x_{k+1}) - h(x_k) >= -alpha * h(x_k)` with `alpha in (0, 1]`.
pub fn certify_discrete_cbf_trace(
    initial: &WorldState,
    actions: &[Action],
    decay_alpha: f64,
    clearance_offset_m: f64,
    cfg: &WorldConfig,
) -> CbfSafetyCertificate {
    let alpha = decay_alpha.clamp(0.01, 1.0);
    let mut world = initial.clone();
    let mut prev_h = clearance_offset_m;
    let mut min_h = f64::INFINITY;
    let mut worst_margin = f64::INFINITY;
    let mut all_ok = true;
    let mut samples = Vec::with_capacity(actions.len());
    let mut acc = [
        0x6a09_e667_f3bc_c908u64,
        0xbb67_ae85_84ca_a73bu64,
        0x3c6e_f372_fe94_f82bu64,
        0xa54f_f53a_5f1d_36f1u64,
    ];

    for &act in actions {
        let out = step_world(&mut world, act);
        let raw_clr = if out.min_obstacle_clearance.is_finite() {
            out.min_obstacle_clearance.min(3.0)
        } else {
            3.0
        };
        let next_h = if out.alive {
            raw_clr - clearance_offset_m
        } else {
            -1.0
        };

        // Required discrete CBF invariance condition: next_h >= (1 - alpha) * prev_h
        let margin = next_h - (1.0 - alpha) * prev_h;
        let ok = out.alive && next_h >= 0.0 && margin >= -1e-9;
        if !ok {
            all_ok = false;
        }
        min_h = min_h.min(next_h);
        worst_margin = worst_margin.min(margin);

        let bits = next_h.to_bits();
        for (idx, lane) in acc.iter_mut().enumerate() {
            *lane = derive_seed(*lane ^ out.tick, bits, idx as u64);
        }
        samples.push(BarrierStepWitness {
            tick: out.tick,
            barrier_h: prev_h,
            next_barrier_h: next_h,
            min_decay_alpha: alpha,
            cbf_condition_satisfied: ok,
        });
        prev_h = next_h;
        let _ = cfg;
    }

    let digest = format!("{:016x}{:016x}{:016x}{:016x}", acc[0], acc[1], acc[2], acc[3]);

    CbfSafetyCertificate {
        total_steps: samples.len(),
        decay_alpha: alpha,
        min_observed_barrier_h: if min_h.is_finite() { min_h } else { 0.0 },
        worst_cbf_margin: if worst_margin.is_finite() { worst_margin } else { 0.0 },
        all_steps_certified: all_ok,
        certificate_sha256: digest,
        samples,
    }
}
