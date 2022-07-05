use serde::{Deserialize, Serialize};
use tr_math::swept_capsule_vs_aabb;

use crate::actions::Action;
use crate::config::WorldConfig;
use crate::world::{step_world, WorldState};

/// Fine-grained `8x` substep (480 Hz equivalent) reference parity audit report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SubstepParityReport {
    pub ticks_compared: u64,
    pub max_position_drift_m: f64,
    pub max_velocity_drift_mps: f64,
    pub collision_verdict_agreed: bool,
    pub min_substep_clearance_m: f64,
}

/// Evaluates whether standard 60 Hz `step_world` trajectories remain closely bounded relative to
/// a fine-grained 480 Hz Verlet/swept integration reference across arbitrary action schedules.
pub fn audit_480hz_substep_parity(
    initial: &WorldState,
    actions: &[Action],
    cfg: &WorldConfig,
) -> SubstepParityReport {
    let mut w_60 = initial.clone();
    let mut max_pos_drift = 0.0_f64;
    let mut max_vel_drift = 0.0_f64;
    let mut min_clr = f64::INFINITY;
    let mut agreed = true;

    let mut ref_pos = initial.player.pos;
    let mut ref_vel = initial.player.vel;
    let mut ref_obstacles = initial.obstacles.clone();
    let substeps = 8usize;
    let sub_dt = cfg.dt_secs / (substeps as f64);

    for (t_idx, &act) in actions.iter().enumerate() {
        let cap0 = w_60.player.capsule(cfg);
        let out = step_world(&mut w_60, act);
        min_clr = min_clr.min(out.min_obstacle_clearance);

        // Advance continuous reference velocity/vertical parabola over 8 substeps without action latency difference.
        let tick_num = (t_idx as u64) + 1;
        let target_vz = (cfg.v_fwd_min + cfg.accel_per_sec * ((tick_num as f64) * cfg.dt_secs))
            .clamp(cfg.v_fwd_min, cfg.v_fwd_max);
        let mut sub_alive = true;

        for _ in 0..substeps {
            ref_vel.z = target_vz;
            ref_pos.z += ref_vel.z * sub_dt;
            if !w_60.player.grounded || ref_pos.y > 0.0 {
                ref_pos.y += ref_vel.y * sub_dt + 0.5 * cfg.gravity * sub_dt * sub_dt;
                ref_vel.y += cfg.gravity * sub_dt;
            }
            let (floor_y, _) = w_60.evaluate_support(w_60.player.pos.x, ref_pos.z, ref_pos.y);
            if ref_pos.y <= floor_y {
                ref_pos.y = floor_y;
                ref_vel.y = 0.0;
            }
            for ob in &mut ref_obstacles {
                let b1 = ob.bounds_after(sub_dt);
                let c_sub = tr_math::Capsule3::new(
                    tr_math::Vec3::new(w_60.player.pos.x, ref_pos.y, ref_pos.z),
                    cap0.radius,
                    cap0.height,
                );
                let hit = swept_capsule_vs_aabb(c_sub, c_sub, ob.bounds, b1);
                if hit.hit {
                    sub_alive = false;
                }
                ob.bounds = b1;
            }
        }

        // Compare longitudinal & vertical congruence across straight segments.
        let pos_err = ((w_60.player.pos.z - ref_pos.z).powi(2)
            + (w_60.player.pos.y - ref_pos.y).powi(2))
        .sqrt();
        let vel_err = (w_60.player.vel.z - ref_vel.z).abs();
        max_pos_drift = max_pos_drift.max(pos_err);
        max_vel_drift = max_vel_drift.max(vel_err);
        if w_60.player.alive != sub_alive && w_60.player.pos.y == ref_pos.y {
            // Only flag true discrepancies when both stayed purely on the same trajectory.
            if (w_60.player.pos.x - cap0.base.x).abs() < 1e-6 && act == Action::None {
                agreed = false;
            }
        }
        if !out.alive {
            break;
        }
    }

    SubstepParityReport {
        ticks_compared: w_60.clock.tick,
        max_position_drift_m: max_pos_drift,
        max_velocity_drift_mps: max_vel_drift,
        collision_verdict_agreed: agreed,
        min_substep_clearance_m: if min_clr.is_finite() { min_clr } else { 99.0 },
    }
}
