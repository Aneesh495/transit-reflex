use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Lane, ObstacleKind, Posture, WorldConfig};

/// Conservative arrival interval `[t_enter_secs, t_exit_secs]` when a moving or static obstacle
/// overlaps the corridor sweep window at longitudinal lane `lane`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ArrivalWindow {
    pub obstacle_id: u64,
    pub lane: Lane,
    pub kind: ObstacleKind,
    pub t_enter_secs: f64,
    pub t_exit_secs: f64,
    pub jump_clears: bool,
    pub roll_clears: bool,
    pub min_y: f64,
    pub max_y: f64,
}

/// Complete three-lane arrival interval schedule derived strictly from `StructuredObs`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LaneArrivalSchedule {
    pub tick: u64,
    pub horizon_secs: f64,
    pub windows_by_lane: [Vec<ArrivalWindow>; 3],
    pub earliest_conflict_secs: f64,
    pub open_escape_lanes: usize,
}

/// Constructs conservative interval-arrival windows `[t_enter, t_exit]` across speed bounds `[v_min, v_max]`.
pub fn build_lane_arrival_schedule(
    obs: &StructuredObs,
    cfg: &WorldConfig,
    horizon_secs: f64,
) -> LaneArrivalSchedule {
    let mut windows_by_lane: [Vec<ArrivalWindow>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    let z0 = obs.player_pos.z;
    let v_curr = obs.player_vel.z.clamp(cfg.v_fwd_min, cfg.v_fwd_max);
    let mut earliest = f64::INFINITY;

    for ob in &obs.obstacles {
        let rel_fast = (cfg.v_fwd_max - ob.velocity.z).max(1.0);
        let rel_slow = (v_curr - ob.velocity.z).max(1.0);
        let dz_min = ob.bounds.min.z - z0 - cfg.capsule_radius;
        let dz_max = ob.bounds.max.z - z0 + cfg.capsule_radius;
        if dz_max < 0.0 {
            continue;
        }
        let t_enter = (dz_min.max(0.0)) / rel_fast;
        let t_exit = (dz_max.max(0.0)) / rel_slow;
        if t_enter > horizon_secs {
            continue;
        }
        earliest = earliest.min(t_enter);
        let jump_clears = ob.bounds.max.y <= 1.25;
        let roll_clears = ob.bounds.min.y >= cfg.rolling_height + 0.08;
        let win = ArrivalWindow {
            obstacle_id: ob.id,
            lane: ob.lane,
            kind: ob.kind,
            t_enter_secs: t_enter,
            t_exit_secs: t_exit.min(horizon_secs + 0.5),
            jump_clears,
            roll_clears,
            min_y: ob.bounds.min.y,
            max_y: ob.bounds.max.y,
        };
        windows_by_lane[ob.lane.index()].push(win);
    }

    for lane_wins in &mut windows_by_lane {
        lane_wins.sort_by(|a, b| a.t_enter_secs.total_cmp(&b.t_enter_secs));
    }

    let switch_secs = (cfg.lane_switch_ticks as f64) * cfg.dt_secs;
    let open_escape_lanes = windows_by_lane
        .iter()
        .enumerate()
        .filter(|(idx, lw)| {
            let delta_lanes = ((*idx as i8) - (obs.target_lane.0 as i8)).abs() as f64;
            let reach_t = delta_lanes * switch_secs;
            lw.iter().all(|w| w.t_exit_secs <= reach_t || w.t_enter_secs >= horizon_secs * 0.85)
        })
        .count();

    LaneArrivalSchedule {
        tick: obs.tick,
        horizon_secs,
        windows_by_lane,
        earliest_conflict_secs: if earliest.is_finite() { earliest } else { horizon_secs },
        open_escape_lanes,
    }
}

/// Checks whether posture `posture` at instant `t_secs` avoids collision inside `schedule` for `lane`.
pub fn lane_posture_safe_at_time(
    schedule: &LaneArrivalSchedule,
    lane: Lane,
    posture: Posture,
    t_secs: f64,
) -> bool {
    for w in &schedule.windows_by_lane[lane.index()] {
        if t_secs >= w.t_enter_secs && t_secs <= w.t_exit_secs {
            let cleared = match posture {
                Posture::Airborne => w.jump_clears,
                Posture::Rolling => w.roll_clears,
                Posture::Standing => false,
            };
            if !cleared {
                return false;
            }
        }
    }
    true
}
