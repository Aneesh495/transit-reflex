use serde::{Deserialize, Serialize};
use tr_obs::{ObservedCoin, ObservedObstacle, StructuredObs};
use tr_world::{Action, Lane, OneWayFork, Posture, WorldConfig};

/// Analytical minimum reaction distance certificate for a single observed hazard.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReactionBoundCertificate {
    pub obstacle_id: u64,
    pub lane: Lane,
    pub closing_speed_mps: f64,
    pub latency_travel_m: f64,
    pub maneuver_travel_m: f64,
    pub required_clearance_m: f64,
    pub actual_clearance_m: f64,
    pub time_to_contact_secs: f64,
    pub is_evasion_feasible: bool,
}

/// Directed reachability window imposed by an upcoming one-way fork segment.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ForkFeasibilityWindow {
    pub fork_id: u64,
    pub z_start: f64,
    pub z_end: f64,
    pub seam: u8,
    pub allowed_dir: i8,
    pub time_until_entry_secs: f64,
    pub reachable_exit_lanes_mask: u8,
    pub trap_risk: bool,
}

/// Conservative dual-feasibility conflict certificate for an observed collectible coin.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CoinConflictLowerBound {
    pub coin_id: u64,
    pub lane: Lane,
    pub time_to_coin_secs: f64,
    pub nearest_hazard_margin_m: f64,
    pub bypass_lanes_available: u8,
    pub avoid_conflict_detected: bool,
    pub collect_safe_under_latency: bool,
}

/// Complete receding-horizon closed-form feasibility certificate for the current observation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CorridorHorizonCertificate {
    pub tick: u64,
    pub speed_mps: f64,
    pub latency_secs: f64,
    pub min_reaction_distance_m: f64,
    pub lane_min_time_to_hazard_secs: [f64; 3],
    pub lane_blocked_count: [usize; 3],
    pub reaction_certificates: Vec<ReactionBoundCertificate>,
    pub fork_windows: Vec<ForkFeasibilityWindow>,
    pub coin_bounds: Vec<CoinConflictLowerBound>,
    pub recommended_escape_lane: Lane,
}

/// Computes required maneuver duration in seconds for jumping, rolling, or shifting one lane.
pub fn minimum_maneuver_duration_secs(obs: &ObservedObstacle, config: &WorldConfig) -> f64 {
    let dt = config.dt_secs.max(1.0 / 240.0);
    let lane_switch_secs = (config.lane_switch_ticks as f64) * dt;
    let roll_secs = (config.roll_duration_ticks as f64) * dt;
    // Time for a vertical jump to rise above obstacle top height.
    let target_clear_y = (obs.bounds.max.y + 0.08 - 0.0).max(0.0);
    let g = (-config.gravity).max(1.0);
    let v0 = config.jump_velocity;
    let jump_rise_secs = if 2.0 * g * target_clear_y <= v0 * v0 {
        let disc = (v0 * v0 - 2.0 * g * target_clear_y).sqrt();
        ((v0 - disc) / g).max(dt)
    } else {
        f64::INFINITY
    };

    match obs.kind {
        tr_world::ObstacleKind::LowHurdle => jump_rise_secs.min(lane_switch_secs),
        tr_world::ObstacleKind::HighGantry => {
            // Either trigger roll instantaneously or slide to neighboring lane.
            let crouch_enter_secs = dt * 2.0;
            crouch_enter_secs.min(roll_secs).min(lane_switch_secs)
        }
        tr_world::ObstacleKind::FullPillar
        | tr_world::ObstacleKind::ForkDivider
        | tr_world::ObstacleKind::ExpressTram
        | tr_world::ObstacleKind::FreightCar
        | tr_world::ObstacleKind::SweepDrone => lane_switch_secs,
    }
}

/// Audits whether an evasion maneuver completes before `obs` sweeps past the runner capsule.
pub fn certify_obstacle_reaction_bound(
    player_z: f64,
    player_vz: f64,
    latency_secs: f64,
    obs: &ObservedObstacle,
    config: &WorldConfig,
) -> ReactionBoundCertificate {
    let closing_speed = (player_vz - obs.velocity.z).max(1.0);
    let raw_gap_m = (obs.bounds.min.z - (player_z + config.capsule_radius)).max(0.0);
    let maneuver_secs = minimum_maneuver_duration_secs(obs, config);
    let latency_travel_m = closing_speed * latency_secs;
    let maneuver_travel_m = if maneuver_secs.is_finite() {
        closing_speed * maneuver_secs
    } else {
        closing_speed * (config.lane_switch_ticks as f64) * config.dt_secs
    };
    let safety_pad_m = 0.25;
    let required_clearance_m = latency_travel_m + maneuver_travel_m + safety_pad_m;
    let ttc = raw_gap_m / closing_speed;

    ReactionBoundCertificate {
        obstacle_id: obs.id,
        lane: obs.lane,
        closing_speed_mps: closing_speed,
        latency_travel_m,
        maneuver_travel_m,
        required_clearance_m,
        actual_clearance_m: raw_gap_m,
        time_to_contact_secs: ttc,
        is_evasion_feasible: raw_gap_m >= required_clearance_m,
    }
}

/// Computes reachable lane subset mask (`bit i = 1` iff lane `i` stays unblocked across `fork`).
pub fn analyze_fork_feasibility(
    player_z: f64,
    player_vz: f64,
    current_lane: Lane,
    fork: &OneWayFork,
    config: &WorldConfig,
) -> ForkFeasibilityWindow {
    let dt = config.dt_secs.max(1.0 / 240.0);
    let latency_secs = (config.control_latency_ticks as f64) * dt;
    let lead_z = player_z + player_vz.max(1.0) * latency_secs;
    let time_until_entry = ((fork.z_start - player_z) / player_vz.max(1.0)).max(0.0);

    let mut mask = 0u8;
    for candidate in Lane::ALL {
        let delta = (candidate.0 as i8) - (current_lane.0 as i8);
        if delta == 0 {
            mask |= 1 << candidate.0;
            continue;
        }
        let step_dir = delta.signum();
        let blocked_at_fork = fork.blocks_transition(fork.z_start + 0.1, current_lane, step_dir)
            || fork.blocks_transition(lead_z, current_lane, step_dir);
        if !blocked_at_fork {
            mask |= 1 << candidate.0;
        }
    }

    let trap_risk = mask.count_ones() <= 1;
    ForkFeasibilityWindow {
        fork_id: fork.id,
        z_start: fork.z_start,
        z_end: fork.z_end,
        seam: fork.seam,
        allowed_dir: fork.allowed_dir,
        time_until_entry_secs: time_until_entry,
        reachable_exit_lanes_mask: mask,
        trap_risk,
    }
}

/// Evaluates lower-bound conflict margin between collecting `coin` and adjacent lane hazards.
pub fn prove_coin_conflict_lower_bound(
    obs: &StructuredObs,
    coin: &ObservedCoin,
    config: &WorldConfig,
) -> CoinConflictLowerBound {
    let vz = obs.player_vel.z.max(1.0);
    let latency_secs = (config.control_latency_ticks as f64) * config.dt_secs;
    let time_to_coin = ((coin.pos.z - obs.player_pos.z) / vz).max(0.0);
    let maneuver_dist = vz * (latency_secs + (config.lane_switch_ticks as f64) * config.dt_secs);

    let mut nearest_hazard_margin = f64::INFINITY;
    let mut lane_safe = [true; 3];

    for ob in &obs.obstacles {
        let closing = (vz - ob.velocity.z).max(1.0);
        let z_at_coin = ob.bounds.min.z + ob.velocity.z * time_to_coin;
        let z_rear_at_coin = ob.bounds.max.z + ob.velocity.z * time_to_coin;
        let dz = if coin.pos.z < z_at_coin {
            z_at_coin - coin.pos.z
        } else if coin.pos.z > z_rear_at_coin {
            coin.pos.z - z_rear_at_coin
        } else {
            0.0
        };
        if ob.lane == coin.lane {
            let scaled_margin = dz.min((ob.bounds.min.z - obs.player_pos.z).abs()) * (vz / closing);
            if scaled_margin < nearest_hazard_margin {
                nearest_hazard_margin = scaled_margin;
            }
        }
        // Check whether obstacle overlaps the temporal window `[t_coin - tau, t_coin + tau]`.
        let half_window = maneuver_dist + config.capsule_radius;
        if dz < half_window {
            lane_safe[ob.lane.index()] = false;
        }
    }

    let bypass_lanes = lane_safe
        .iter()
        .enumerate()
        .filter(|(idx, ok)| **ok && *idx != coin.lane.index())
        .count() as u8;

    let collect_safe = lane_safe[coin.lane.index()] && nearest_hazard_margin > 1.25;
    let avoid_conflict = bypass_lanes == 0 || nearest_hazard_margin <= maneuver_dist * 0.65;

    CoinConflictLowerBound {
        coin_id: coin.id,
        lane: coin.lane,
        time_to_coin_secs: time_to_coin,
        nearest_hazard_margin_m: if nearest_hazard_margin.is_finite() {
            nearest_hazard_margin
        } else {
            obs.horizon_m
        },
        bypass_lanes_available: bypass_lanes,
        avoid_conflict_detected: avoid_conflict,
        collect_safe_under_latency: collect_safe,
    }
}

/// Computes the consolidated receding-horizon feasibility certificate for `obs`.
pub fn compute_corridor_horizon_certificate(
    obs: &StructuredObs,
    config: &WorldConfig,
) -> CorridorHorizonCertificate {
    let dt = config.dt_secs.max(1.0 / 240.0);
    let latency_secs = (obs.pending_actions.len().max(config.control_latency_ticks as usize) as f64) * dt;
    let vz = obs.player_vel.z.max(config.v_fwd_min);

    let mut lane_min_ttc = [f64::INFINITY; 3];
    let mut lane_blocked_count = [0usize; 3];
    let mut reaction_certs = Vec::with_capacity(obs.obstacles.len());

    for ob in &obs.obstacles {
        let cert = certify_obstacle_reaction_bound(obs.player_pos.z, vz, latency_secs, ob, config);
        let li = ob.lane.index();
        if ob.bounds.max.z >= obs.player_pos.z - config.capsule_radius {
            lane_blocked_count[li] += 1;
            if cert.time_to_contact_secs < lane_min_ttc[li] {
                lane_min_ttc[li] = cert.time_to_contact_secs;
            }
        }
        reaction_certs.push(cert);
    }

    let fork_windows: Vec<ForkFeasibilityWindow> = obs
        .forks
        .iter()
        .filter(|f| f.z_end >= obs.player_pos.z)
        .map(|f| analyze_fork_feasibility(obs.player_pos.z, vz, obs.target_lane, f, config))
        .collect();

    let coin_bounds: Vec<CoinConflictLowerBound> = obs
        .coins
        .iter()
        .filter(|c| c.pos.z >= obs.player_pos.z)
        .map(|c| prove_coin_conflict_lower_bound(obs, c, config))
        .collect();

    // Pick the lane maximizing time-to-contact (tie-breaking toward current target lane).
    let mut best_lane = obs.target_lane;
    let mut best_score = -1.0f64;
    for l in Lane::ALL {
        let li = l.index();
        let ttc = if lane_min_ttc[li].is_finite() {
            lane_min_ttc[li]
        } else {
            (obs.horizon_m / vz) + 1.0
        };
        let stay_bonus = if l == obs.target_lane { 0.05 } else { 0.0 };
        let posture_bonus = if obs.posture == Posture::Rolling { -0.01 } else { 0.0 };
        let score = ttc + stay_bonus + posture_bonus - (lane_blocked_count[li] as f64) * 0.02;
        if score > best_score {
            best_score = score;
            best_lane = l;
        }
    }

    let min_reaction_distance_m =
        vz * (latency_secs + (config.lane_switch_ticks as f64) * dt) + config.capsule_radius * 2.0;

    CorridorHorizonCertificate {
        tick: obs.tick,
        speed_mps: vz,
        latency_secs,
        min_reaction_distance_m,
        lane_min_time_to_hazard_secs: lane_min_ttc.map(|t| if t.is_finite() { t } else { 99.9 }),
        lane_blocked_count,
        reaction_certificates: reaction_certs,
        fork_windows,
        coin_bounds,
        recommended_escape_lane: best_lane,
    }
}

/// Checks whether a discrete root `action` aligns with `cert.recommended_escape_lane`.
pub fn action_matches_escape_lane(
    action: Action,
    current_target: Lane,
    recommended_lane: Lane,
) -> bool {
    let target_after = match action {
        Action::LaneLeft => current_target.shift(-1).unwrap_or(current_target),
        Action::LaneRight => current_target.shift(1).unwrap_or(current_target),
        _ => current_target,
    };
    target_after == recommended_lane
}
