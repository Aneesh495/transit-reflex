use serde::{Deserialize, Serialize};

use crate::config::WorldConfig;
use crate::entities::{Lane, Obstacle};

/// Projected longitudinal encounter interval of a single moving vehicle (`ExpressTram`, `FreightCar`, `SweepDrone`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RailTimetableWindow {
    pub obstacle_id: u64,
    pub lane: Lane,
    pub speed_mps: f64,
    pub entry_time_secs: f64,
    pub exit_time_secs: f64,
    pub z_front_m: f64,
    pub z_rear_m: f64,
}

/// Global conflict matrix across 3 lanes verifying at least one open escape window at every sample instant.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ScheduleConflictMatrix {
    pub moving_vehicle_count: usize,
    pub simultaneous_three_lane_blocks: usize,
    pub min_headway_m: f64,
    pub windows: Vec<RailTimetableWindow>,
    pub schedule_valid: bool,
}

/// Computes time intervals `[t_enter, t_exit]` at corridor slice `z_ref` for all moving hazards.
pub fn predict_tram_arrival_slots(
    obstacles: &[Obstacle],
    z_ref: f64,
    config: &WorldConfig,
) -> Vec<RailTimetableWindow> {
    let mut windows = Vec::new();
    let v_player = config.v_fwd_min.max(1.0);

    for obs in obstacles {
        if !obs.active || !obs.kind.is_moving() {
            continue;
        }
        let closing = (v_player - obs.velocity.z).max(1.0);
        let t_enter = ((obs.bounds.min.z - z_ref) / closing).max(0.0);
        let t_exit = ((obs.bounds.max.z - z_ref) / closing).max(t_enter);
        windows.push(RailTimetableWindow {
            obstacle_id: obs.id,
            lane: obs.lane,
            speed_mps: obs.velocity.z.abs(),
            entry_time_secs: t_enter,
            exit_time_secs: t_exit,
            z_front_m: obs.bounds.min.z,
            z_rear_m: obs.bounds.max.z,
        });
    }

    windows.sort_by(|a, b| a.entry_time_secs.total_cmp(&b.entry_time_secs));
    windows
}

/// Audits same-lane longitudinal headway separation and verifies no 3-lane simultaneous trap occurs.
pub fn audit_opposing_vehicle_spacing(
    obstacles: &[Obstacle],
    z_ref: f64,
    horizon_secs: f64,
    config: &WorldConfig,
) -> ScheduleConflictMatrix {
    let windows = predict_tram_arrival_slots(obstacles, z_ref, config);
    let mut min_headway = f64::INFINITY;

    for lane in Lane::ALL {
        let mut lane_obs: Vec<&Obstacle> = obstacles
            .iter()
            .filter(|o| o.active && o.kind.is_moving() && o.lane == lane)
            .collect();
        lane_obs.sort_by(|a, b| a.bounds.min.z.total_cmp(&b.bounds.min.z));
        for pair in lane_obs.windows(2) {
            let gap = pair[1].bounds.min.z - pair[0].bounds.max.z;
            if gap < min_headway {
                min_headway = gap;
            }
        }
    }

    let sample_steps = 40usize;
    let dt_sample = horizon_secs.max(0.5) / (sample_steps as f64);
    let mut three_lane_blocks = 0usize;

    for s in 0..=sample_steps {
        let t = (s as f64) * dt_sample;
        let mut blocked = [false; 3];
        for w in &windows {
            if t >= w.entry_time_secs && t <= w.exit_time_secs {
                blocked[w.lane.index()] = true;
            }
        }
        if blocked.iter().all(|b| *b) {
            three_lane_blocks += 1;
        }
    }

    ScheduleConflictMatrix {
        moving_vehicle_count: windows.len(),
        simultaneous_three_lane_blocks: three_lane_blocks,
        min_headway_m: if min_headway.is_finite() { min_headway } else { 999.0 },
        windows,
        schedule_valid: three_lane_blocks == 0,
    }
}
