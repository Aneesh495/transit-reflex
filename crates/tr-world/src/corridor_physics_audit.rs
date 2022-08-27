use serde::{Deserialize, Serialize};
use tr_math::Vec3;

use crate::actions::{Action, Posture};
use crate::config::{WorldConfig, CORRIDOR_HALF_WIDTH};
use crate::entities::{Lane, SurfaceKind};
use crate::world::{step_world, TickEvent, WorldState};

/// Physical invariant anomaly category detected during trajectory continuity inspection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PhysicsAuditAnomaly {
    SpeedOutOfDomain,
    LateralOutOfCorridor,
    CoyoteWindowExceeded,
    RollDurationMismatch,
    VerticalDiscontinuityJump,
    DeckGapUnflaggedSurvive,
}

/// Consolidated physical continuity and energy-conservation audit record across N ticks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CorridorPhysicsAuditReport {
    pub seed: u64,
    pub ticks_audited: usize,
    pub anomalies: Vec<(u64, PhysicsAuditAnomaly, String)>,
    pub max_vertical_step_m: f64,
    pub max_lateral_step_m: f64,
    pub max_speed_observed_mps: f64,
    pub min_speed_observed_mps: f64,
    pub airborne_ticks: usize,
    pub rolling_ticks: usize,
    pub elevated_deck_ticks: usize,
    pub total_near_misses: u64,
    pub physics_invariants_hold: bool,
}

impl CorridorPhysicsAuditReport {
    /// Summarizes trajectory continuity as a compact Markdown block.
    pub fn to_markdown(&self) -> String {
        format!(
            "- Seed `{}`: {} ticks audited | Speed `[{:.2}, {:.2}] m/s` | Max step `(dx={:.3}m, dy={:.3}m)` | Anomalies: `{}` | Valid: `{}`",
            self.seed,
            self.ticks_audited,
            self.min_speed_observed_mps,
            self.max_speed_observed_mps,
            self.max_lateral_step_m,
            self.max_vertical_step_m,
            self.anomalies.len(),
            self.physics_invariants_hold
        )
    }
}

/// Checks single-step kinematic bounds, posture timers, coyote windows, and deck elevations
/// continuously along `actions`, reporting any continuity or physical domain violations.
pub fn audit_corridor_physics_continuity(
    initial_world: &WorldState,
    actions: &[Action],
    config: &WorldConfig,
) -> CorridorPhysicsAuditReport {
    let mut w = initial_world.clone();
    let mut anomalies = Vec::new();
    let mut prev_pos = w.player.pos;
    let mut prev_alive = w.player.alive;

    let mut max_dy = 0.0f64;
    let mut max_dx = 0.0f64;
    let mut max_vz = f64::NEG_INFINITY;
    let mut min_vz = f64::INFINITY;
    let mut air_cnt = 0usize;
    let mut roll_cnt = 0usize;
    let mut deck_cnt = 0usize;
    let mut near_misses = 0u64;
    let mut ticks_done = 0usize;

    for (idx, &act) in actions.iter().enumerate() {
        if !w.player.alive {
            break;
        }
        ticks_done += 1;
        let out = step_world(&mut w, act);
        let t = w.clock.tick;

        for ev in &out.events {
            if let TickEvent::NearMiss { .. } = ev {
                near_misses += 1;
            }
        }

        let p = &w.player;
        if p.vel.z > max_vz {
            max_vz = p.vel.z;
        }
        if p.vel.z < min_vz {
            min_vz = p.vel.z;
        }

        // Check declared domain velocity and corridor lateral wall invariants.
        if p.vel.z < config.v_fwd_min - 1e-6 || p.vel.z > config.v_fwd_max + 1e-6 {
            anomalies.push((
                t,
                PhysicsAuditAnomaly::SpeedOutOfDomain,
                format!("vz={:.4} outside [{}, {}]", p.vel.z, config.v_fwd_min, config.v_fwd_max),
            ));
        }
        if p.pos.x.abs() > CORRIDOR_HALF_WIDTH + 0.05 {
            anomalies.push((
                t,
                PhysicsAuditAnomaly::LateralOutOfCorridor,
                format!("x={:.4} beyond +/-{}", p.pos.x, CORRIDOR_HALF_WIDTH),
            ));
        }

        if p.coyote_ticks_rem > config.coyote_ticks {
            anomalies.push((
                t,
                PhysicsAuditAnomaly::CoyoteWindowExceeded,
                format!("coyote {} > {}", p.coyote_ticks_rem, config.coyote_ticks),
            ));
        }
        if p.roll_ticks_rem > config.roll_duration_ticks {
            anomalies.push((
                t,
                PhysicsAuditAnomaly::RollDurationMismatch,
                format!("roll_rem {} > {}", p.roll_ticks_rem, config.roll_duration_ticks),
            ));
        }

        let dx = (p.pos.x - prev_pos.x).abs();
        let dy = (p.pos.y - prev_pos.y).abs();
        if dx > max_dx {
            max_dx = dx;
        }
        if dy > max_dy {
            max_dy = dy;
        }

        // Reject unphysical vertical teleports > 0.65 m in one 60 Hz tick while alive.
        if prev_alive && p.alive && dy > 0.65 {
            anomalies.push((
                t,
                PhysicsAuditAnomaly::VerticalDiscontinuityJump,
                format!("step {} dy={:.4}m > 0.65m", idx, dy),
            ));
        }

        if p.posture == Posture::Airborne {
            air_cnt += 1;
        } else if p.posture == Posture::Rolling {
            roll_cnt += 1;
        }
        if p.pos.y > 0.4 {
            deck_cnt += 1;
        }

        // Verify standing over an active DeckGap never silently avoids drop if y <= floor.
        if p.alive && p.grounded {
            for seg in &w.surfaces {
                if seg.kind == SurfaceKind::DeckGap
                    && seg.lane == p.current_lane
                    && p.pos.z >= seg.z_start + 0.2
                    && p.pos.z <= seg.z_end - 0.2
                    && p.pos.y <= seg.gap_floor_y + 0.05
                {
                    anomalies.push((
                        t,
                        PhysicsAuditAnomaly::DeckGapUnflaggedSurvive,
                        format!("grounded inside gap at z={:.2}", p.pos.z),
                    ));
                }
            }
        }

        prev_pos = p.pos;
        prev_alive = p.alive;
    }

    if !min_vz.is_finite() {
        min_vz = initial_world.player.vel.z;
    }
    if !max_vz.is_finite() {
        max_vz = initial_world.player.vel.z;
    }

    let valid = anomalies.is_empty();
    CorridorPhysicsAuditReport {
        seed: initial_world.seed,
        ticks_audited: ticks_done,
        anomalies,
        max_vertical_step_m: max_dy,
        max_lateral_step_m: max_dx,
        max_speed_observed_mps: max_vz,
        min_speed_observed_mps: min_vz,
        airborne_ticks: air_cnt,
        rolling_ticks: roll_cnt,
        elevated_deck_ticks: deck_cnt,
        total_near_misses: near_misses,
        physics_invariants_hold: valid,
    }
}

/// Evaluates lane center X consistency and smooth target transition alignment.
pub fn lane_transition_lateral_bound_m(from: Lane, to: Lane, progress_frac: f64) -> Vec3 {
    let f = progress_frac.clamp(0.0, 1.0);
    let smooth = f * f * (3.0 - 2.0 * f);
    let x = from.x_center() + (to.x_center() - from.x_center()) * smooth;
    Vec3::new(x, 0.0, 0.0)
}
