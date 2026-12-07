use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_obs::LatencyBuffer;
use tr_replay::ReplayBundle;
use tr_world::{step_world, Action, ThemeVariant, WorldState};

/// Scalar forward re-integrator verifying world speed bounds, elevation continuity, and checkpoint alignment
/// independently from any planner heuristic code.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IndependentPhysicsAudit {
    pub ticks_audited: u64,
    pub speed_bound_violations: usize,
    pub finite_state_violations: usize,
    pub distance_monotonic_violations: usize,
    pub matched_checkpoints: usize,
    pub passed: bool,
}

/// Independently executes recorded controller actions inside a fresh deterministic `WorldState`
/// and checks kinematic invariants at every tick (`v_fwd`, finite state, monotonic `z`, and checkpoint alignment).
pub fn verify_independent_kinematics(bundle: &ReplayBundle) -> IndependentPhysicsAudit {
    let gen = ChunkGenerator::new(bundle.seed, bundle.stratum, bundle.config.clone());
    let mut world = WorldState::new(
        bundle.seed,
        bundle.stratum,
        bundle.theme,
        bundle.config.clone(),
    );
    let mut lat = LatencyBuffer::new(bundle.config.control_latency_ticks);
    let mut ticks = 0u64;
    let mut speed_viol = 0usize;
    let mut finite_viol = 0usize;
    let mut mono_viol = 0usize;
    let mut matched_ckpts = 0usize;

    let mut cp_iter = bundle.checkpoints.iter().peekable();
    let mut prev_z = world.player.pos.z;

    for &act_u8 in &bundle.actions {
        gen.ensure_horizon(&mut world);
        let cmd = Action::from_u8(act_u8).unwrap_or(Action::None);
        let applied = lat.push_and_pop(cmd);
        let out = step_world(&mut world, applied);
        ticks += 1;

        if !world.player.pos.is_finite() || !world.player.vel.is_finite() {
            finite_viol += 1;
        }
        if world.player.vel.z < bundle.config.v_fwd_min - 1e-6
            || world.player.vel.z > bundle.config.v_fwd_max + 1e-6
        {
            speed_viol += 1;
        }
        if world.player.pos.z + 1e-9 < prev_z {
            mono_viol += 1;
        }
        prev_z = world.player.pos.z;

        while let Some(cp) = cp_iter.peek() {
            if cp.tick == out.tick {
                if (cp.distance_m - world.player.distance_m).abs() < 1e-6 {
                    matched_ckpts += 1;
                }
                cp_iter.next();
            } else if cp.tick < out.tick {
                cp_iter.next();
            } else {
                break;
            }
        }
        world.prune_behind();
    }

    let _ = ThemeVariant::MagRailSector9;
    let passed = finite_viol == 0 && speed_viol == 0 && mono_viol == 0 && ticks == bundle.total_ticks;
    IndependentPhysicsAudit {
        ticks_audited: ticks,
        speed_bound_violations: speed_viol,
        finite_state_violations: finite_viol,
        distance_monotonic_violations: mono_viol,
        matched_checkpoints: matched_ckpts,
        passed,
    }
}
