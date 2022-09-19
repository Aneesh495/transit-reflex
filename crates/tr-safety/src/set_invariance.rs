use serde::{Deserialize, Serialize};
use tr_world::{Action, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

use crate::abstraction::{check_abstract_step_safety, step_abstract, AbstractState};

/// Discretized safety lattice state used for fixed-point Control Invariant Set (CIS) iteration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CisCellSummary {
    pub lane_idx: u8,
    pub posture_band: u8,
    pub step_safe_actions: usize,
    pub closed_under_step: bool,
}

/// Report produced by finite fixed-point backward invariant operator over corridor postures.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ControlInvariantSetReport {
    pub iterations_to_fixed_point: usize,
    pub total_cells: usize,
    pub invariant_cells: usize,
    pub recurrent_safe_core_exists: bool,
    pub cell_summaries: Vec<CisCellSummary>,
}

/// Computes largest closed-under-control invariant subset across `(lane, posture_state)` grid cells
/// over horizon `rollout_steps` ticks without collision inside `world`.
pub fn compute_discrete_control_invariant_set(
    world: &WorldState,
    rollout_steps: usize,
    config: &WorldConfig,
) -> ControlInvariantSetReport {
    let base_abs = AbstractState::from_player(&world.player, 0.015, 0.015);
    let mut cells = Vec::new();
    let mut active_safe = [[true; 3]; 3]; // [lane][posture: 0=Stand, 1=Jump, 2=Roll]

    // Fixed-point pruning: iteratively remove any (lane, posture) cell with zero transitions
    // landing safely into remaining active cells across `rollout_steps`.
    let mut fixed_iters = 0usize;
    for iter in 0..5 {
        fixed_iters = iter + 1;
        let mut changed = false;

        for li in 0..3u8 {
            for pi in 0..3u8 {
                if !active_safe[li as usize][pi as usize] {
                    continue;
                }
                let mut cell_state = base_abs.clone();
                let lane_x = tr_world::LANE_X[li as usize];
                cell_state.x = tr_math::Interval::new(lane_x - 0.03, lane_x + 0.03);
                cell_state.y = match pi {
                    1 => tr_math::Interval::new(0.8, 1.3),
                    2 => tr_math::Interval::new(0.0, 0.04),
                    _ => tr_math::Interval::new(0.0, 0.02),
                };

                let mut has_safe_successor = false;
                for &act in &Action::ALL {
                    let mut st = cell_state.clone();
                    let mut step_ok = true;
                    for _ in 0..rollout_steps.max(1) {
                        st = step_abstract(&st, act, config, &world.surfaces, &world.obstacles);
                        let chk = check_abstract_step_safety(
                            &cell_state,
                            &st,
                            &world.obstacles,
                            &world.surfaces,
                            config,
                        );
                        if !chk.safe {
                            step_ok = false;
                            break;
                        }
                    }
                    if step_ok {
                        let next_l = match act {
                            Action::LaneLeft => li.saturating_sub(1),
                            Action::LaneRight => (li + 1).min(2),
                            _ => li,
                        };
                        let next_p = match act {
                            Action::Jump => 1,
                            Action::Roll => 2,
                            _ => 0,
                        };
                        if active_safe[next_l as usize][next_p] {
                            has_safe_successor = true;
                            break;
                        }
                    }
                }

                if !has_safe_successor {
                    active_safe[li as usize][pi as usize] = false;
                    changed = true;
                }
            }
        }
        if !changed {
            break;
        }
    }

    let mut inv_count = 0usize;
    for li in 0..3u8 {
        for pi in 0..3u8 {
            let mut safe_acts = 0usize;
            for &act in &Action::ALL {
                let mut st = base_abs.clone();
                st.x = tr_math::Interval::new(
                    tr_world::LANE_X[li as usize] - 0.02,
                    tr_world::LANE_X[li as usize] + 0.02,
                );
                let nxt = step_abstract(&st, act, config, &world.surfaces, &world.obstacles);
                if check_abstract_step_safety(&st, &nxt, &world.obstacles, &world.surfaces, config).safe {
                    safe_acts += 1;
                }
            }
            let closed = active_safe[li as usize][pi as usize];
            if closed {
                inv_count += 1;
            }
            cells.push(CisCellSummary {
                lane_idx: li,
                posture_band: pi,
                step_safe_actions: safe_acts,
                closed_under_step: closed,
            });
        }
    }

    ControlInvariantSetReport {
        iterations_to_fixed_point: fixed_iters,
        total_cells: cells.len(),
        invariant_cells: inv_count,
        recurrent_safe_core_exists: inv_count > 0,
        cell_summaries: cells,
    }
}

/// Evaluates open-track empty baseline invariant core on `WorldState::new`.
pub fn audit_empty_track_invariant_core(seed: u64, config: &WorldConfig) -> ControlInvariantSetReport {
    let w = WorldState::new(seed, DifficultyStratum::Calm, ThemeVariant::MagRailSector9, config.clone());
    compute_discrete_control_invariant_set(&w, 4, config)
}
