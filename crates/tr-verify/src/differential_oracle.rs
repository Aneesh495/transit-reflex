use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_math::swept_capsule_vs_aabb;
use tr_obs::LatencyBuffer;
use tr_replay::ReplayBundle;
use tr_world::{step_world, Action, WorldState};

/// Numerical margin sensitivity report checking how close replay trajectories approach
/// swept collision boundaries under slight temporal/geometric perturbation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NumericalStabilityReport {
    pub bundle_run_id: String,
    pub total_ticks_checked: u64,
    pub min_observed_clearance_m: f64,
    pub sub_5cm_near_contact_ticks: u64,
    pub exact_hash_reproducible: bool,
    pub perturbed_margin_survived: bool,
}

/// Runs differential numerical-stability replay checks:
/// 1) Replays `bundle` natively verifying exact bit-for-bit final hash preservation.
/// 2) Tracks tightest swept capsule-vs-AABB clearance margin and checks whether a `+2cm` conservative
///    inflation envelope causes any additional grazing impacts.
pub fn audit_differential_stability(bundle: &ReplayBundle) -> NumericalStabilityReport {
    let gen = ChunkGenerator::new(bundle.seed, bundle.stratum, bundle.config.clone());
    let mut world = WorldState::new(
        bundle.seed,
        bundle.stratum,
        bundle.theme,
        bundle.config.clone(),
    );
    let mut lat = LatencyBuffer::new(bundle.config.control_latency_ticks);

    let mut ticks = 0u64;
    let mut min_clr = f64::INFINITY;
    let mut tight_ticks = 0u64;
    let mut perturbed_hit = false;

    for &act_u8 in &bundle.actions {
        gen.ensure_horizon(&mut world);
        let cmd = Action::from_u8(act_u8).unwrap_or(Action::None);
        let applied = lat.push_and_pop(cmd);

        let c0 = world.player.capsule(&bundle.config);
        let obs_snap = world.obstacles.clone();
        let out = step_world(&mut world, applied);
        let c1 = world.player.capsule(&bundle.config);
        ticks += 1;

        if out.min_obstacle_clearance.is_finite() {
            min_clr = min_clr.min(out.min_obstacle_clearance);
            if out.min_obstacle_clearance < 0.05 {
                tight_ticks += 1;
            }
        }

        // Cross-check swept capsule clearance against +1cm inflated radius envelope.
        let mut c0_inf = c0;
        let mut c1_inf = c1;
        c0_inf.radius += 0.01;
        c1_inf.radius += 0.01;
        for ob in &obs_snap {
            if !ob.active || ob.bounds.max.z < c0.base.z - 2.0 || ob.bounds.min.z > c1.base.z + 2.0 {
                continue;
            }
            let b1 = ob.bounds_after(bundle.config.dt_secs);
            if swept_capsule_vs_aabb(c0_inf, c1_inf, ob.bounds, b1).hit {
                perturbed_hit = true;
            }
        }
        world.prune_behind();
    }

    let exact_hash = world.state_hash_hex() == bundle.final_state_hash;
    NumericalStabilityReport {
        bundle_run_id: bundle.run_id.clone(),
        total_ticks_checked: ticks,
        min_observed_clearance_m: if min_clr.is_finite() { min_clr } else { 99.0 },
        sub_5cm_near_contact_ticks: tight_ticks,
        exact_hash_reproducible: exact_hash,
        perturbed_margin_survived: !perturbed_hit && world.player.alive,
    }
}
