use std::collections::VecDeque;

use serde::{Deserialize, Serialize};
use tr_math::Vec3;

use crate::actions::{Action, Posture};
use crate::entities::Lane;
use crate::world::{CrashInfo, StepOutcome, WorldState};

/// Compact per-tick frame recorded inside the collision-review ring buffer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReviewFrame {
    pub tick: u64,
    pub sim_secs: f64,
    pub player_pos: Vec3,
    pub player_vel: Vec3,
    pub current_lane: Lane,
    pub target_lane: Lane,
    pub posture: Posture,
    pub applied_action: Action,
    pub min_obstacle_clearance_m: f64,
    pub coins_collected: u64,
    pub near_misses: u64,
    pub alive: bool,
    pub state_hash: String,
}

/// Bounded ring buffer retaining the trailing `capacity` ticks for instant operator collision review.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CollisionReviewBuffer {
    pub capacity: usize,
    frames: VecDeque<ReviewFrame>,
    pub captured_crash: Option<CrashInfo>,
}

impl CollisionReviewBuffer {
    pub fn new(capacity: usize) -> Self {
        let cap = capacity.max(16);
        Self {
            capacity: cap,
            frames: VecDeque::with_capacity(cap),
            captured_crash: None,
        }
    }

    /// Appends a frame after `step_world`, clamping memory strictly to `self.capacity`.
    pub fn push_step(&mut self, world: &WorldState, action: Action, out: &StepOutcome) {
        if self.frames.len() >= self.capacity {
            self.frames.pop_front();
        }
        self.frames.push_back(ReviewFrame {
            tick: out.tick,
            sim_secs: world.clock.elapsed_secs(),
            player_pos: world.player.pos,
            player_vel: world.player.vel,
            current_lane: world.player.current_lane,
            target_lane: world.player.target_lane,
            posture: world.player.posture,
            applied_action: action,
            min_obstacle_clearance_m: out.min_obstacle_clearance,
            coins_collected: world.player.coins_collected,
            near_misses: world.player.near_misses,
            alive: world.player.alive,
            state_hash: out.state_hash.clone(),
        });
        if !out.alive {
            self.captured_crash = world.player.crash.clone();
        }
    }

    pub fn frames(&self) -> Vec<ReviewFrame> {
        self.frames.iter().cloned().collect()
    }

    pub fn clear(&mut self) {
        self.frames.clear();
        self.captured_crash = None;
    }
}
