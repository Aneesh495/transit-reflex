use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::actions::Action;
use crate::config::DifficultyStratum;
use crate::world::{CrashReason, StepOutcome, TickEvent, WorldState};

/// Per-episode aggregated statistics compiled across a multi-seed evaluation run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EpisodeKpiSummary {
    pub seed: u64,
    pub stratum: DifficultyStratum,
    pub total_ticks: u64,
    pub distance_m: f64,
    pub coins_collected: u64,
    pub near_misses: u64,
    pub fork_blocks: u64,
    pub crash_reason: Option<CrashReason>,
    pub mean_clearance_m: f64,
    pub min_clearance_m: f64,
    pub lane_changes: u64,
    pub jumps: u64,
    pub rolls: u64,
}

/// Cohort-level aggregation across multiple seeds or policies with hazard distributions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CohortTelemetrySummary {
    pub episodes: Vec<EpisodeKpiSummary>,
    pub total_episodes: usize,
    pub survival_rate: f64,
    pub mean_distance_m: f64,
    pub mean_coins: f64,
    pub crash_reason_counts: BTreeMap<String, usize>,
}

/// Stateful per-tick episode telemetry collector building exact KPI summaries cleanly.
#[derive(Debug, Clone)]
pub struct EpisodeKpiCollector {
    seed: u64,
    stratum: DifficultyStratum,
    fork_blocks: u64,
    clearance_sum: f64,
    clearance_cnt: u64,
    min_clearance: f64,
    lane_changes: u64,
    jumps: u64,
    rolls: u64,
}

impl EpisodeKpiCollector {
    /// Initializes collector tracking episode `world`.
    pub fn new(world: &WorldState) -> Self {
        Self {
            seed: world.seed,
            stratum: world.stratum,
            fork_blocks: 0,
            clearance_sum: 0.0,
            clearance_cnt: 0,
            min_clearance: f64::INFINITY,
            lane_changes: 0,
            jumps: 0,
            rolls: 0,
        }
    }

    /// Accumulates action counters and outcome events from one simulation step.
    pub fn record_step(&mut self, applied: Action, outcome: &StepOutcome) {
        match applied {
            Action::LaneLeft | Action::LaneRight => self.lane_changes += 1,
            Action::Jump => self.jumps += 1,
            Action::Roll => self.rolls += 1,
            Action::None => {}
        }
        if outcome.min_obstacle_clearance.is_finite() {
            self.clearance_sum += outcome.min_obstacle_clearance;
            self.clearance_cnt += 1;
            if outcome.min_obstacle_clearance < self.min_clearance {
                self.min_clearance = outcome.min_obstacle_clearance;
            }
        }
        for ev in &outcome.events {
            if let TickEvent::ForkTransitionBlocked { .. } = ev {
                self.fork_blocks += 1;
            }
        }
    }

    /// Finalizes KPI record once episode finishes.
    pub fn finalize(&self, world: &WorldState) -> EpisodeKpiSummary {
        let mean_clr = if self.clearance_cnt > 0 {
            self.clearance_sum / (self.clearance_cnt as f64)
        } else {
            0.0
        };
        let min_clr = if self.min_clearance.is_finite() {
            self.min_clearance
        } else {
            0.0
        };

        EpisodeKpiSummary {
            seed: self.seed,
            stratum: self.stratum,
            total_ticks: world.clock.tick,
            distance_m: world.player.distance_m,
            coins_collected: world.player.coins_collected,
            near_misses: world.player.near_misses,
            fork_blocks: self.fork_blocks,
            crash_reason: world.player.crash.as_ref().map(|c| c.reason),
            mean_clearance_m: mean_clr,
            min_clearance_m: min_clr,
            lane_changes: self.lane_changes,
            jumps: self.jumps,
            rolls: self.rolls,
        }
    }
}

/// Aggregates a vector of `EpisodeKpiSummary` records into cohort metrics and crash taxonomy counts.
pub fn summarize_episode_cohort(episodes: Vec<EpisodeKpiSummary>) -> CohortTelemetrySummary {
    let n = episodes.len();
    if n == 0 {
        return CohortTelemetrySummary {
            episodes,
            total_episodes: 0,
            survival_rate: 0.0,
            mean_distance_m: 0.0,
            mean_coins: 0.0,
            crash_reason_counts: BTreeMap::new(),
        };
    }

    let mut survived = 0usize;
    let mut dist_sum = 0.0f64;
    let mut coin_sum = 0u64;
    let mut crash_map: BTreeMap<String, usize> = BTreeMap::new();

    for ep in &episodes {
        if ep.crash_reason.is_none() {
            survived += 1;
        } else if let Some(r) = ep.crash_reason {
            let key = format!("{:?}", r);
            *crash_map.entry(key).or_insert(0) += 1;
        }
        dist_sum += ep.distance_m;
        coin_sum += ep.coins_collected;
    }

    let nf = n as f64;
    CohortTelemetrySummary {
        episodes,
        total_episodes: n,
        survival_rate: (survived as f64) / nf,
        mean_distance_m: dist_sum / nf,
        mean_coins: (coin_sum as f64) / nf,
        crash_reason_counts: crash_map,
    }
}
