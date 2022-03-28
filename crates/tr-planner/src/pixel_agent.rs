use tr_math::{Aabb3, Vec3};
use tr_obs::{ObservedObstacle, PixelFrame, PixelVisionDecoder, StructuredObs};
use tr_world::{Action, Lane, ObstacleKind, Posture, WorldConfig};

use crate::policy::{PlannerDecision, PolicyMode};
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};
use crate::ObservationAgent;

/// Pure pixel-observation controller that reads rendered `PixelFrame` buffers
/// and issues only the same legal player actions (`None`, `LaneLeft`, `LaneRight`, `Jump`, `Roll`),
/// with zero access to structured ground-truth obstacle lists.
pub struct PixelFrameAgent {
    pub decoder: PixelVisionDecoder,
    planner: SafeTimedPlanner,
}

impl Default for PixelFrameAgent {
    fn default() -> Self {
        Self {
            decoder: PixelVisionDecoder::default(),
            planner: SafeTimedPlanner::new(PlannerConfig::survive_collect()),
        }
    }
}

impl PixelFrameAgent {
    /// Decodes `frame` purely from pixels + depth and computes a safe legal player action.
    pub fn decide_from_pixels(
        &mut self,
        frame: &PixelFrame,
        player_pos: Vec3,
        player_vel: Vec3,
        current_lane: Lane,
        target_lane: Lane,
        switch_start_x: f64,
        lane_transition_ticks_rem: u16,
        posture: Posture,
        roll_ticks_rem: u16,
        grounded: bool,
        coyote_ticks_rem: u16,
        pending_actions: Vec<Action>,
        config: &WorldConfig,
    ) -> PlannerDecision {
        let summary = self.decoder.decode(frame, config.dt_secs);

        // Reconstruct approximate local obstacles solely from pixel detections.
        let mut approx_obs = Vec::with_capacity(summary.detections.len());
        for (idx, det) in summary.detections.iter().enumerate() {
            let z0 = player_pos.z + det.estimated_distance_m;
            let (y0, y1, z_len) = match det.estimated_kind {
                ObstacleKind::LowHurdle => (0.0, 1.05, 0.70),
                ObstacleKind::HighGantry => (0.95, 3.25, 0.90),
                ObstacleKind::ExpressTram => (0.0, 2.45, 11.0),
                _ => {
                    let len = if det.estimated_distance_m < 3.0 { 12.0 } else { 4.5 };
                    (0.0, 3.30, len)
                }
            };
            // Only treat closure excess above `player_vel.z + 4.0` as oncoming motion to avoid depth-step jitter.
            let excess_rel = det.estimated_rel_speed - player_vel.z;
            let rel_vz = if excess_rel > 4.0 { -excess_rel } else { 0.0 };
            approx_obs.push(ObservedObstacle {
                id: 900_000 + idx as u64,
                kind: det.estimated_kind,
                lane: det.lane,
                bounds: Aabb3::new(
                    Vec3::new(det.lane.x_center() - 1.02, y0, z0 - 0.15),
                    Vec3::new(det.lane.x_center() + 1.02, y1, z0 + z_len),
                ),
                velocity: Vec3::new(0.0, 0.0, rel_vz),
                visibility_fraction: det.occlusion_confidence,
            });
        }

        // If visual confidence drops below threshold, prefer the lane with maximum forward clearance
        // and never cross an imminently blocked adjacent lane.
        if summary.fallback_triggered {
            let mut lane_clear_dist = [config.observation_horizon_m; 3];
            for d in &summary.detections {
                let idx = d.lane.index();
                lane_clear_dist[idx] = lane_clear_dist[idx].min(d.estimated_distance_m);
            }
            let cur_dist = lane_clear_dist[target_lane.index()];
            let mut fallback_act = Action::None;
            if cur_dist < 14.0 {
                let mut best_lane = target_lane;
                let mut best_dist = cur_dist;
                for dir in [-1i8, 1i8] {
                    if let Some(adj) = target_lane.shift(dir) {
                        let d = lane_clear_dist[adj.index()];
                        if d > best_dist + 2.0 {
                            best_dist = d;
                            best_lane = adj;
                        }
                    }
                }
                if best_lane.0 < target_lane.0 {
                    fallback_act = Action::LaneLeft;
                } else if best_lane.0 > target_lane.0 {
                    fallback_act = Action::LaneRight;
                }
            }
            let occupied_mask = summary
                .detections
                .iter()
                .filter(|d| d.estimated_distance_m < 14.0)
                .fold(0u8, |acc, d| acc | (1u8 << d.lane.0));
            return PlannerDecision {
                action: fallback_act,
                mode: PolicyMode::PixelPlanner,
                safe_action_slack_secs: summary.min_confidence * 0.25,
                min_clearance_m: summary.min_confidence,
                reachable_lanes_mask: (!occupied_mask) & 0b111,
                predicted_trajectory: Vec::new(),
                expected_coins: 0,
                coin_conflict_detected: false,
                used_fallback: true,
            };
        }

        let obs_from_pixels = StructuredObs {
            tick: frame.tick,
            player_pos,
            player_vel,
            current_lane,
            target_lane,
            switch_start_x,
            lane_transition_ticks_rem,
            posture,
            roll_ticks_rem,
            grounded,
            coyote_ticks_rem,
            pending_actions,
            horizon_m: config.observation_horizon_m,
            obstacles: approx_obs,
            occluded_count: 0,
            surfaces: Vec::new(),
            forks: Vec::new(),
            coins: Vec::new(),
        };

        let mut dec = self.planner.decide(&obs_from_pixels, config);
        dec.mode = PolicyMode::PixelPlanner;
        dec
    }
}
