use serde::{Deserialize, Serialize};
use tr_world::{Action, WorldConfig, WorldState};

use crate::abstraction::{check_abstract_step_safety, step_abstract, AbstractState};

/// Outcome of bounded-depth interval BFS over discrete controls `[LaneLeft, LaneRight, Jump, Roll, None]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EscapeTreeAudit {
    pub horizon_depth: usize,
    pub total_states_explored: usize,
    pub surviving_leaf_paths: usize,
    pub safe_root_actions: Vec<Action>,
    pub escape_exists: bool,
}

/// Runs a multi-step conservative interval reachability BFS from `world`'s current state,
/// verifying which root actions preserve at least one provably collision-free continuation up to `depth` steps.
pub fn verify_escape_reachability_tree(
    world: &WorldState,
    depth: usize,
    macro_ticks: usize,
    config: &WorldConfig,
) -> EscapeTreeAudit {
    let root = AbstractState::from_player(&world.player, 0.015, 0.015);
    let max_depth = depth.clamp(1, 5);
    let sub_steps = macro_ticks.max(1);

    let mut frontier: Vec<(usize, AbstractState)> = Vec::new();
    let mut safe_roots = Vec::new();
    let mut explored = 0usize;

    // Expand root choices separately so we track exactly which root action leads to safe leaves.
    for (root_idx, &root_act) in Action::ALL.iter().enumerate() {
        let mut s = root.clone();
        let mut alive = true;
        for sub in 0..sub_steps {
            let cmd = if sub == 0 { root_act } else { Action::None };
            let nxt = step_abstract(&s, cmd, config, &world.surfaces, &world.obstacles);
            let chk = check_abstract_step_safety(&s, &nxt, &world.obstacles, &world.surfaces, config);
            explored += 1;
            if !chk.safe {
                alive = false;
                break;
            }
            s = nxt;
        }
        if alive {
            frontier.push((root_idx, s));
        }
    }

    for _d in 1..max_depth {
        let mut next_frontier = Vec::with_capacity(frontier.len() * 3);
        for (root_idx, cur_s) in frontier {
            for &act in &Action::ALL {
                let mut s = cur_s.clone();
                let mut alive = true;
                for sub in 0..sub_steps {
                    let cmd = if sub == 0 { act } else { Action::None };
                    let nxt = step_abstract(&s, cmd, config, &world.surfaces, &world.obstacles);
                    let chk = check_abstract_step_safety(
                        &s,
                        &nxt,
                        &world.obstacles,
                        &world.surfaces,
                        config,
                    );
                    explored += 1;
                    if !chk.safe {
                        alive = false;
                        break;
                    }
                    s = nxt;
                }
                if alive {
                    next_frontier.push((root_idx, s));
                }
                if next_frontier.len() >= 120 {
                    break;
                }
            }
            if next_frontier.len() >= 120 {
                break;
            }
        }
        frontier = next_frontier;
        if frontier.is_empty() {
            break;
        }
    }

    for (root_idx, _) in &frontier {
        let act = Action::ALL[*root_idx];
        if !safe_roots.contains(&act) {
            safe_roots.push(act);
        }
    }

    EscapeTreeAudit {
        horizon_depth: max_depth,
        total_states_explored: explored,
        surviving_leaf_paths: frontier.len(),
        escape_exists: !frontier.is_empty(),
        safe_root_actions: safe_roots,
    }
}
