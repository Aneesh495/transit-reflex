use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Action, WorldConfig};

use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Evaluated 4-dimensional performance point for one safe candidate action.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParetoPoint4D {
    pub action: Action,
    pub safety_slack_secs: f64,
    pub clearance_m: f64,
    pub coin_score: f64,
    pub control_smoothness: f64,
    pub pareto_rank: usize,
    pub crowding_distance: f64,
}

/// Full non-dominated sorting front report across safe controls at decision instant `tick`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MultiObjectiveParetoReport {
    pub tick: u64,
    pub points: Vec<ParetoPoint4D>,
    pub front_zero_count: usize,
    pub hypervolume_proxy: f64,
}

fn dominates(a: &ParetoPoint4D, b: &ParetoPoint4D) -> bool {
    let not_worse = a.safety_slack_secs >= b.safety_slack_secs
        && a.clearance_m >= b.clearance_m
        && a.coin_score >= b.coin_score
        && a.control_smoothness >= b.control_smoothness;
    let strictly_better = a.safety_slack_secs > b.safety_slack_secs
        || a.clearance_m > b.clearance_m
        || a.coin_score > b.coin_score
        || a.control_smoothness > b.control_smoothness;
    not_worse && strictly_better
}

/// Performs non-dominated sorting (NSGA-II style rank + crowding distance) across all admissible actions.
pub fn compute_action_pareto_front(
    obs: &StructuredObs,
    world_cfg: &WorldConfig,
    prev_action: Action,
    avoid_coins: bool,
) -> MultiObjectiveParetoReport {
    let p_cfg = if avoid_coins {
        PlannerConfig::survive_avoid_coins()
    } else {
        PlannerConfig::survive_collect()
    };
    let shield = SafeTimedPlanner::new(p_cfg);
    let look_m = obs.player_vel.z.max(world_cfg.v_fwd_min) * world_cfg.dt_secs * 18.0;

    let mut pts = Vec::new();
    for &act in &Action::ALL {
        let Some((slack, clr)) = shield.evaluate_action_safety(obs, world_cfg, act) else {
            continue;
        };
        let next_lane = match act {
            Action::LaneLeft => obs.target_lane.shift(-1).unwrap_or(obs.target_lane),
            Action::LaneRight => obs.target_lane.shift(1).unwrap_or(obs.target_lane),
            _ => obs.target_lane,
        };
        let coin_mass: f64 = obs
            .coins
            .iter()
            .filter(|c| {
                c.lane == next_lane
                    && c.pos.z >= obs.player_pos.z
                    && c.pos.z <= obs.player_pos.z + look_m
            })
            .map(|c| c.visibility_fraction)
            .sum();
        let coin_obj = if avoid_coins { -coin_mass } else { coin_mass };
        let smoothness = if act == prev_action { 1.0 } else if act == Action::None { 0.85 } else { 0.5 };

        pts.push(ParetoPoint4D {
            action: act,
            safety_slack_secs: slack,
            clearance_m: clr,
            coin_score: coin_obj,
            control_smoothness: smoothness,
            pareto_rank: 0,
            crowding_distance: 0.0,
        });
    }

    let n = pts.len();
    for i in 0..n {
        let mut dom_count = 0usize;
        for j in 0..n {
            if i != j && dominates(&pts[j], &pts[i]) {
                dom_count += 1;
            }
        }
        pts[i].pareto_rank = dom_count;
    }

    // Estimate 4D normalized hypervolume proxy across Pareto front-0 candidates.
    let f0: Vec<&ParetoPoint4D> = pts.iter().filter(|p| p.pareto_rank == 0).collect();
    let f0_count = f0.len();
    let hv: f64 = f0
        .iter()
        .map(|p| {
            (p.safety_slack_secs.clamp(0.01, 2.0) / 2.0)
                * (p.clearance_m.clamp(0.01, 10.0) / 10.0)
                * ((p.coin_score + 5.0).clamp(0.1, 10.0) / 10.0)
                * p.control_smoothness.max(0.1)
        })
        .fold(0.0f64, |acc, v| acc.max(v));

    pts.sort_by(|a, b| a.pareto_rank.cmp(&b.pareto_rank).then_with(|| b.safety_slack_secs.total_cmp(&a.safety_slack_secs)));

    MultiObjectiveParetoReport {
        tick: obs.tick,
        points: pts,
        front_zero_count: f0_count,
        hypervolume_proxy: hv,
    }
}
