use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};
use tr_replay::ReplayBundle;

/// Detailed structural integrity check diagnostics over a decoded `ReplayBundle`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReplaySanityReport {
    pub run_id: String,
    pub total_actions: usize,
    pub invalid_action_codes: usize,
    pub duplicate_coin_events: usize,
    pub out_of_order_checkpoints: usize,
    pub non_finite_time_fields: bool,
    pub sanity_passed: bool,
}

/// Validates internal structural invariants on `bundle` prior to full physics re-execution.
pub fn check_replay_structural_sanity(bundle: &ReplayBundle) -> ReplaySanityReport {
    let invalid_actions = bundle.actions.iter().filter(|&&a| a > 4).count();

    let mut seen_coins = BTreeSet::new();
    let mut dup_coins = 0usize;
    for &(tick, coin_id, _) in &bundle.coin_events {
        if !seen_coins.insert((tick, coin_id)) {
            dup_coins += 1;
        }
    }

    let mut bad_cp = 0usize;
    let mut prev_tick = 0u64;
    for (idx, cp) in bundle.checkpoints.iter().enumerate() {
        if idx > 0 && cp.tick < prev_tick {
            bad_cp += 1;
        }
        prev_tick = cp.tick;
    }

    let non_finite = !bundle.wall_elapsed_secs.is_finite()
        || !bundle.sim_duration_secs.is_finite()
        || !bundle.speed_ratio.is_finite()
        || bundle.wall_elapsed_secs < 0.0
        || bundle.sim_duration_secs < 0.0;

    let passed = invalid_actions == 0
        && dup_coins == 0
        && bad_cp == 0
        && !non_finite
        && bundle.actions.len() as u64 == bundle.total_ticks;

    ReplaySanityReport {
        run_id: bundle.run_id.clone(),
        total_actions: bundle.actions.len(),
        invalid_action_codes: invalid_actions,
        duplicate_coin_events: dup_coins,
        out_of_order_checkpoints: bad_cp,
        non_finite_time_fields: non_finite,
        sanity_passed: passed,
    }
}
