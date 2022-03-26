use std::collections::VecDeque;

use serde::{Deserialize, Serialize};
use tr_math::{Aabb3, FrustumSensor, Vec3};
use tr_world::{
    Action, CoinPlacementKind, Lane, ObstacleKind, OneWayFork, Posture, SurfaceSegment, WorldConfig,
    WorldState,
};

/// Observation extraction error flagging invalid harness inputs.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ObsError {
    NonFinitePlayerState,
    OutOfBoundsHorizon,
    CorruptedLatencyQueue,
    NegativeBoundingExtent,
}

/// Fixed-delay sensor and control latency buffer enforcing identical action contract.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LatencyBuffer {
    pub declared_delay_ticks: u16,
    queue: VecDeque<Action>,
}

impl LatencyBuffer {
    /// Creates a latency buffer initialized with `Action::None` padding.
    pub fn new(delay_ticks: u16) -> Self {
        let mut queue = VecDeque::with_capacity(delay_ticks as usize + 1);
        for _ in 0..delay_ticks {
            queue.push_back(Action::None);
        }
        Self {
            declared_delay_ticks: delay_ticks,
            queue,
        }
    }

    /// Enqueues the controller's newly selected action and pops the action taking effect this tick.
    pub fn push_and_pop(&mut self, action: Action) -> Action {
        self.queue.push_back(action);
        self.queue.pop_front().unwrap_or(Action::None)
    }

    /// Peeks all pending queued actions (oldest first).
    pub fn pending(&self) -> Vec<Action> {
        self.queue.iter().copied().collect()
    }
}

/// Visible obstacle tracklet exposed in `StructuredObs`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ObservedObstacle {
    pub id: u64,
    pub kind: ObstacleKind,
    pub lane: Lane,
    pub bounds: Aabb3,
    pub velocity: Vec3,
    pub visibility_fraction: f64,
}

/// Visible collectible coin exposed in `StructuredObs`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ObservedCoin {
    pub id: u64,
    pub lane: Lane,
    pub pos: Vec3,
    pub radius: f64,
    pub placement: CoinPlacementKind,
    pub visibility_fraction: f64,
}

/// Finite-horizon, occlusion-filtered structured observation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StructuredObs {
    pub tick: u64,
    pub player_pos: Vec3,
    pub player_vel: Vec3,
    pub current_lane: Lane,
    pub target_lane: Lane,
    pub switch_start_x: f64,
    pub lane_transition_ticks_rem: u16,
    pub posture: Posture,
    pub roll_ticks_rem: u16,
    pub grounded: bool,
    pub coyote_ticks_rem: u16,
    pub pending_actions: Vec<Action>,
    pub horizon_m: f64,
    pub obstacles: Vec<ObservedObstacle>,
    pub occluded_count: usize,
    pub surfaces: Vec<SurfaceSegment>,
    pub forks: Vec<OneWayFork>,
    pub coins: Vec<ObservedCoin>,
}

impl StructuredObs {
    /// Extracts an occlusion-limited observation from `world`.
    /// Completely occluded obstacles behind tall foreground trams/pillars are withheld.
    pub fn extract(world: &WorldState, pending_actions: Vec<Action>) -> Result<Self, ObsError> {
        let p = &world.player;
        if !p.pos.is_finite() || !p.vel.is_finite() {
            return Err(ObsError::NonFinitePlayerState);
        }

        let horizon_m = world.config.observation_horizon_m;
        if horizon_m <= 0.0 || !horizon_m.is_finite() {
            return Err(ObsError::OutOfBoundsHorizon);
        }

        let sensor = FrustumSensor {
            eye: Vec3::new(p.pos.x, p.pos.y + 1.55, p.pos.z + 0.1),
            max_range: horizon_m,
            min_visibility_threshold: 0.2,
        };

        // Collect all active occluders in range.
        let mut occluders: Vec<(u64, Aabb3)> = Vec::new();
        for obs in &world.obstacles {
            if !obs.active || !obs.kind.is_occluder() {
                continue;
            }
            if obs.bounds.max.z >= p.pos.z - 0.5 && obs.bounds.min.z <= p.pos.z + horizon_m {
                occluders.push((obs.id, obs.bounds));
            }
        }

        let mut visible_obstacles = Vec::new();
        let mut occluded_count = 0usize;

        for obs in &world.obstacles {
            if !obs.active {
                continue;
            }
            if obs.bounds.max.z < p.pos.z - 1.5 || obs.bounds.min.z > p.pos.z + horizon_m {
                continue;
            }
            let other_occluders: Vec<Aabb3> = occluders
                .iter()
                .filter(|(id, _)| *id != obs.id)
                .map(|(_, b)| *b)
                .collect();
            let vis = sensor.evaluate_visibility(obs.bounds, &other_occluders);
            if vis.detected {
                visible_obstacles.push(ObservedObstacle {
                    id: obs.id,
                    kind: obs.kind,
                    lane: obs.lane,
                    bounds: obs.bounds,
                    velocity: obs.velocity,
                    visibility_fraction: vis.visible_fraction,
                });
            } else if obs.bounds.min.z > p.pos.z && obs.bounds.min.z <= p.pos.z + horizon_m {
                occluded_count += 1;
            }
        }

        let occ_boxes: Vec<Aabb3> = occluders.iter().map(|(_, b)| *b).collect();
        let mut visible_coins = Vec::new();
        for coin in &world.coins {
            if coin.collected {
                continue;
            }
            if coin.pos.z < p.pos.z - 0.5 || coin.pos.z > p.pos.z + horizon_m {
                continue;
            }
            let cbox = Aabb3::from_center_half_extents(
                coin.pos,
                Vec3::new(coin.radius, coin.radius, coin.radius),
            );
            let vis = sensor.evaluate_visibility(cbox, &occ_boxes);
            if vis.detected {
                visible_coins.push(ObservedCoin {
                    id: coin.id,
                    lane: coin.lane,
                    pos: coin.pos,
                    radius: coin.radius,
                    placement: coin.placement,
                    visibility_fraction: vis.visible_fraction,
                });
            }
        }

        let surfaces = world
            .surfaces
            .iter()
            .filter(|s| s.z_end >= p.pos.z - 2.0 && s.z_start <= p.pos.z + horizon_m)
            .cloned()
            .collect();

        let forks = world
            .forks
            .iter()
            .filter(|f| f.z_end >= p.pos.z - 2.0 && f.z_start <= p.pos.z + horizon_m)
            .cloned()
            .collect();

        Ok(Self {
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
            pending_actions,
            horizon_m,
            obstacles: visible_obstacles,
            occluded_count,
            surfaces,
            forks,
            coins: visible_coins,
        })
    }

    /// Validates an incoming observation packet from an external or test harness.
    pub fn validate(&self, config: &WorldConfig) -> Result<(), ObsError> {
        if !self.player_pos.is_finite() || !self.player_vel.is_finite() {
            return Err(ObsError::NonFinitePlayerState);
        }
        if self.horizon_m <= 0.0 || self.horizon_m > config.observation_horizon_m + 1e-6 {
            return Err(ObsError::OutOfBoundsHorizon);
        }
        if self.pending_actions.len() != config.control_latency_ticks as usize {
            return Err(ObsError::CorruptedLatencyQueue);
        }
        for obs in &self.obstacles {
            if !obs.bounds.min.is_finite()
                || !obs.bounds.max.is_finite()
                || obs.bounds.max.x < obs.bounds.min.x
                || obs.bounds.max.y < obs.bounds.min.y
                || obs.bounds.max.z < obs.bounds.min.z
            {
                return Err(ObsError::NegativeBoundingExtent);
            }
        }
        Ok(())
    }
}
