use serde::{Deserialize, Serialize};
use tr_world::Action;

use crate::ReplayBundle;

/// 5x5 empirical Markov action transition matrix computed over a replay action stream.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ActionMarkovSummary {
    pub total_transitions: usize,
    pub transition_counts: [[u64; 5]; 5],
    pub action_frequencies: [f64; 5],
    pub stationary_none_share: f64,
    pub active_maneuver_rate: f64,
}

/// Filtered event slice summarizing coins, near misses, and action entropy inside `[start_tick, end_tick]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReplayWindowQueryReport {
    pub run_id: String,
    pub start_tick: u64,
    pub end_tick: u64,
    pub window_ticks: usize,
    pub coins_in_window: usize,
    pub near_misses_in_window: usize,
    pub deaths_in_window: usize,
    pub action_markov: ActionMarkovSummary,
    pub peak_coin_streak_value: u64,
}

impl ReplayWindowQueryReport {
    /// Renders query report as compact Markdown summary.
    pub fn to_markdown(&self) -> String {
        format!(
            "- Window `[{}..={}]` (`{}` ticks): coins=`{}`, near_misses=`{}`, deaths=`{}`, active_maneuver=`{:.1}%`",
            self.start_tick,
            self.end_tick,
            self.window_ticks,
            self.coins_in_window,
            self.near_misses_in_window,
            self.deaths_in_window,
            self.action_markov.active_maneuver_rate * 100.0
        )
    }
}

/// Computes action frequencies and pairwise Markov transition matrix across discrete actions.
pub fn compute_action_markov_summary(actions: &[u8]) -> ActionMarkovSummary {
    let mut counts = [[0u64; 5]; 5];
    let mut freqs_cnt = [0u64; 5];
    for &a in actions {
        let idx = (a as usize).min(4);
        freqs_cnt[idx] += 1;
    }
    for pair in actions.windows(2) {
        let prev = (pair[0] as usize).min(4);
        let next = (pair[1] as usize).min(4);
        counts[prev][next] += 1;
    }

    let n = actions.len().max(1) as f64;
    let freqs = freqs_cnt.map(|c| (c as f64) / n);
    let none_share = freqs[Action::None.to_u8() as usize];

    ActionMarkovSummary {
        total_transitions: actions.len().saturating_sub(1),
        transition_counts: counts,
        action_frequencies: freqs,
        stationary_none_share: none_share,
        active_maneuver_rate: (1.0 - none_share).clamp(0.0, 1.0),
    }
}

/// Queries `ReplayBundle` events and Markov transitions over inclusive tick span `[start_tick, end_tick]`.
pub fn query_replay_window(
    bundle: &ReplayBundle,
    start_tick: u64,
    end_tick: u64,
) -> ReplayWindowQueryReport {
    let lo = (start_tick as usize).min(bundle.actions.len());
    let hi = ((end_tick as usize) + 1).min(bundle.actions.len());
    let slice = if lo < hi { &bundle.actions[lo..hi] } else { &[] };

    let mut coins = 0usize;
    let mut peak_streak = 0u64;
    let mut cur_streak = 0u64;
    let mut prev_coin_tick = None;

    for &(t, _, val) in &bundle.coin_events {
        if t >= start_tick && t <= end_tick {
            coins += 1;
            if prev_coin_tick.is_some_and(|pt| t <= pt + 24) {
                cur_streak += val as u64;
            } else {
                cur_streak = val as u64;
            }
            if cur_streak > peak_streak {
                peak_streak = cur_streak;
            }
            prev_coin_tick = Some(t);
        }
    }

    let near_misses = bundle
        .near_miss_events
        .iter()
        .filter(|(t, _, _)| *t >= start_tick && *t <= end_tick)
        .count();
    let deaths = bundle
        .death_events
        .iter()
        .filter(|d| d.tick >= start_tick && d.tick <= end_tick)
        .count();

    ReplayWindowQueryReport {
        run_id: bundle.run_id.clone(),
        start_tick,
        end_tick,
        window_ticks: slice.len(),
        coins_in_window: coins,
        near_misses_in_window: near_misses,
        deaths_in_window: deaths,
        action_markov: compute_action_markov_summary(slice),
        peak_coin_streak_value: peak_streak,
    }
}
