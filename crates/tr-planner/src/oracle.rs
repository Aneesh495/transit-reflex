use serde::{Deserialize, Serialize};
use tr_obs::{ObservedCoin, ObservedObstacle, StructuredObs};
use tr_world::WorldState;

use crate::policy::{ObservationAgent, OracleEvaluator, PlannerDecision, PolicyMode};
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Full-information zero-latency oracle strictly reserved for regret measurement.
/// Cannot score as an observation-limited agent (`PolicyMode::PrivilegedOracle.is_scoring_eligible() == false`).
pub struct PrivilegedOracle {
    inner: SafeTimedPlanner,
}

impl Default for PrivilegedOracle {
    fn default() -> Self {
        Self {
            inner: SafeTimedPlanner::new(PlannerConfig {
                avoid_coins: false,
                horizon_ticks: 64,
                macro_step_ticks: 3,
                beam_width: 20,
                safety_clearance_floor: 0.11,
            }),
        }
    }
}

impl OracleEvaluator for PrivilegedOracle {
    fn decide_oracle(&mut self, world: &WorldState) -> PlannerDecision {
        let p = &world.player;
        let horizon = world.config.observation_horizon_m * 1.5;

        // Privileged un-occluded extraction directly from true `WorldState`.
        let obstacles = world
            .obstacles
            .iter()
            .filter(|o| o.active && o.bounds.max.z >= p.pos.z - 1.5 && o.bounds.min.z <= p.pos.z + horizon)
            .map(|o| ObservedObstacle {
                id: o.id,
                kind: o.kind,
                lane: o.lane,
                bounds: o.bounds,
                velocity: o.velocity,
                visibility_fraction: 1.0,
            })
            .collect();

        let coins = world
            .coins
            .iter()
            .filter(|c| !c.collected && c.pos.z >= p.pos.z - 0.5 && c.pos.z <= p.pos.z + horizon)
            .map(|c| ObservedCoin {
                id: c.id,
                lane: c.lane,
                pos: c.pos,
                radius: c.radius,
                placement: c.placement,
                visibility_fraction: 1.0,
            })
            .collect();

        let obs = StructuredObs {
            tick: world.clock.tick,
            player_pos: p.pos,
            player_vel: p.vel,
            current_lane: p.current_lane,
            target_lane: p.target_lane,
            switch_start_x: p.switch_start_x,
            lane_transition_ticks_rem: p.lane_transition_ticks_rem,
            posture: p.posture,
            roll_ticks_rem: p.roll_ticks_rem,
            grounded: p.grounded,
            coyote_ticks_rem: p.coyote_ticks_rem,
            pending_actions: Vec::new(),
            horizon_m: horizon,
            obstacles,
            occluded_count: 0,
            surfaces: world.surfaces.clone(),
            forks: world.forks.clone(),
            coins,
        };

        let mut decision = self.inner.decide(&obs, &world.config);
        decision.mode = PolicyMode::PrivilegedOracle;
        decision
    }
}

/// Side-by-side comparison summary between Collector and Zero-Coin Avoidance on the same seed.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RouteComparisonReport {
    pub seed: u64,
    pub chunks: u64,
    pub collect_survived: bool,
    pub avoid_survived: bool,
    pub collect_coins: u64,
    pub avoid_coins: u64,
    pub collect_min_slack_secs: f64,
    pub avoid_min_slack_secs: f64,
    pub divergence_ticks: Vec<u64>,
    pub avoid_conflicts_detected: usize,
}
