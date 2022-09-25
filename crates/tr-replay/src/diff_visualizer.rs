use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_obs::LatencyBuffer;
use tr_world::{step_world, Action, WorldState};

use crate::ReplayBundle;

/// Quantitative divergence metrics comparing two paired replay executions (e.g., Collect vs Avoid).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReplayDivergenceReport {
    pub shared_seed: u64,
    pub compared_ticks: usize,
    pub total_action_diffs: usize,
    pub first_action_diff_tick: Option<u64>,
    pub first_lane_divergence_tick: Option<u64>,
    pub max_lateral_separation_m: f64,
    pub max_longitudinal_separation_m: f64,
    pub coin_delta: i64,
    pub distance_delta_m: f64,
}

impl ReplayDivergenceReport {
    /// Summarizes replay trajectory divergence in Markdown.
    pub fn to_markdown(&self) -> String {
        format!(
            "- Seed `{}` (`{}` ticks): Action diffs=`{}`, First diff tick=`{:?}`, Max `(dx={:.2}m, dz={:.2}m)`, Coin delta=`{}`",
            self.shared_seed,
            self.compared_ticks,
            self.total_action_diffs,
            self.first_action_diff_tick,
            self.max_lateral_separation_m,
            self.max_longitudinal_separation_m,
            self.coin_delta
        )
    }
}

/// Co-simulates two `ReplayBundle` streams tick-by-tick and measures action, lane, and spatial divergence.
pub fn analyze_paired_replay_divergence(
    run_a: &ReplayBundle,
    run_b: &ReplayBundle,
    max_ticks_to_scan: usize,
) -> Result<ReplayDivergenceReport, String> {
    let n = run_a
        .actions
        .len()
        .min(run_b.actions.len())
        .min(max_ticks_to_scan.max(1));

    let gen_a = ChunkGenerator::new(run_a.seed, run_a.stratum, run_a.config.clone());
    let gen_b = ChunkGenerator::new(run_b.seed, run_b.stratum, run_b.config.clone());

    let mut w_a = WorldState::new(run_a.seed, run_a.stratum, run_a.theme, run_a.config.clone());
    let mut w_b = WorldState::new(run_b.seed, run_b.stratum, run_b.theme, run_b.config.clone());

    let mut lat_a = LatencyBuffer::new(run_a.config.control_latency_ticks);
    let mut lat_b = LatencyBuffer::new(run_b.config.control_latency_ticks);

    let mut action_diffs = 0usize;
    let mut first_act_diff = None;
    let mut first_lane_diff = None;
    let mut max_dx = 0.0f64;
    let mut max_dz = 0.0f64;

    for t in 0..n {
        if !w_a.player.alive || !w_b.player.alive {
            break;
        }
        gen_a.ensure_horizon(&mut w_a);
        gen_b.ensure_horizon(&mut w_b);

        let a_raw = run_a.actions[t];
        let b_raw = run_b.actions[t];
        if a_raw != b_raw {
            action_diffs += 1;
            if first_act_diff.is_none() {
                first_act_diff = Some(t as u64);
            }
        }

        let eff_a = lat_a.push_and_pop(Action::from_u8(a_raw).unwrap_or(Action::None));
        let eff_b = lat_b.push_and_pop(Action::from_u8(b_raw).unwrap_or(Action::None));
        step_world(&mut w_a, eff_a);
        step_world(&mut w_b, eff_b);

        if w_a.player.target_lane != w_b.player.target_lane && first_lane_diff.is_none() {
            first_lane_diff = Some(t as u64);
        }

        let dx = (w_a.player.pos.x - w_b.player.pos.x).abs();
        let dz = (w_a.player.pos.z - w_b.player.pos.z).abs();
        if dx > max_dx {
            max_dx = dx;
        }
        if dz > max_dz {
            max_dz = dz;
        }

        w_a.prune_behind();
        w_b.prune_behind();
    }

    let coin_delta = (w_a.player.coins_collected as i64) - (w_b.player.coins_collected as i64);
    let dist_delta = w_a.player.distance_m - w_b.player.distance_m;

    Ok(ReplayDivergenceReport {
        shared_seed: run_a.seed,
        compared_ticks: n,
        total_action_diffs: action_diffs,
        first_action_diff_tick: first_act_diff,
        first_lane_divergence_tick: first_lane_diff,
        max_lateral_separation_m: max_dx,
        max_longitudinal_separation_m: max_dz,
        coin_delta,
        distance_delta_m: dist_delta,
    })
}
