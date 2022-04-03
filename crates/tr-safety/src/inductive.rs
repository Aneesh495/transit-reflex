use serde::{Deserialize, Serialize};
use tr_math::Interval;
use tr_world::{Action, Obstacle, Posture, SurfaceSegment, WorldConfig, WorldState};

use crate::abstraction::{check_abstract_step_safety, step_abstract, AbstractState, PostureMask};
use crate::invariant::check_domain_scope;

/// Result of verifying a multi-tick closed inductive safety tube from an initial concrete state.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InductiveTubeResult {
    pub steps_verified: usize,
    pub closed_invariant_holds: bool,
    pub min_tube_clearance_m: f64,
    pub terminal_posture_mask: u8,
    pub failure_step: Option<usize>,
}

/// Verifies that a sequence of actions keeps the interval abstraction safely separated
/// from all obstacles and surface hazards across `actions.len()` consecutive ticks,
/// while proving the concrete trajectory remains enclosed inside the abstract tube at every step.
pub fn verify_inductive_tube(
    initial: &WorldState,
    actions: &[Action],
    measured_latency_ticks: u16,
) -> InductiveTubeResult {
    if check_domain_scope(initial, measured_latency_ticks).is_err() {
        return InductiveTubeResult {
            steps_verified: 0,
            closed_invariant_holds: false,
            min_tube_clearance_m: 0.0,
            terminal_posture_mask: 0,
            failure_step: Some(0),
        };
    }

    let mut abs = AbstractState::from_player(&initial.player, 0.01, 0.01);
    let mut world = initial.clone();
    let mut min_clr = f64::INFINITY;

    for (step_idx, &act) in actions.iter().enumerate() {
        let next_abs = step_abstract(&abs, act, &world.config, &world.surfaces, &world.obstacles);
        let safety = check_abstract_step_safety(
            &abs,
            &next_abs,
            &world.obstacles,
            &world.surfaces,
            &world.config,
        );
        min_clr = min_clr.min(safety.min_abstract_clearance);

        let concrete = tr_world::step_world(&mut world, act);

        // Closed invariant property:
        // 1. Concrete state remains inside `next_abs` (soundness of abstract post-operator).
        // 2. If `safety.safe` is true, concrete trajectory MUST remain alive.
        let enclosed = next_abs.contains_player(&world.player);
        if (safety.safe && !concrete.alive) || !enclosed || !safety.safe {
            return InductiveTubeResult {
                steps_verified: step_idx,
                closed_invariant_holds: safety.safe && concrete.alive && enclosed,
                min_tube_clearance_m: if min_clr.is_finite() { min_clr } else { 0.0 },
                terminal_posture_mask: next_abs.postures.0,
                failure_step: Some(step_idx),
            };
        }

        abs = next_abs;
    }

    InductiveTubeResult {
        steps_verified: actions.len(),
        closed_invariant_holds: true,
        min_tube_clearance_m: if min_clr.is_finite() { min_clr } else { 99.0 },
        terminal_posture_mask: abs.postures.0,
        failure_step: None,
    }
}

/// Checks whether a candidate abstract state remains within declared domain bounds.
pub fn abstract_state_in_domain(abs: &AbstractState, config: &WorldConfig) -> bool {
    let speed_domain = Interval::new(config.v_fwd_min - 0.1, config.v_fwd_max + 0.1);
    let lat_domain = Interval::new(
        -tr_world::CORRIDOR_HALF_WIDTH - 0.05,
        tr_world::CORRIDOR_HALF_WIDTH + 0.05,
    );
    speed_domain.encloses(abs.vz)
        && lat_domain.encloses(abs.x)
        && abs.postures.0 != 0
        && (abs.postures.0 & !(PostureMask::ALL.0)) == 0
        && check_posture_consistency(abs)
}

fn check_posture_consistency(abs: &AbstractState) -> bool {
    let _ = (Posture::Standing, std::marker::PhantomData::<(Obstacle, SurfaceSegment)>);
    abs.grounded_possible || abs.airborne_possible
}
