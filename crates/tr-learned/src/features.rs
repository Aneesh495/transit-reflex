use tr_obs::StructuredObs;
use tr_world::{Action, Lane, Posture, SurfaceKind, WorldConfig};

/// Fixed dimension of the observation-limited feature vector.
pub const FEATURE_DIM: usize = 36;

/// Extracts a normalized `FEATURE_DIM` feature vector strictly from `StructuredObs`.
/// Never accesses occluded or out-of-horizon world state.
pub fn extract_features(obs: &StructuredObs, cfg: &WorldConfig) -> [f32; FEATURE_DIM] {
    let mut f = [0.0_f32; FEATURE_DIM];
    let z = obs.player_pos.z;
    let inv_h = (1.0 / obs.horizon_m.max(1.0)) as f32;

    // 0..8: Player kinematics & posture
    f[0] = (obs.player_pos.x / 3.75) as f32;
    f[1] = (obs.player_pos.y / 3.5) as f32;
    f[2] = (obs.player_vel.y / 15.0) as f32;
    f[3] = ((obs.player_vel.z - cfg.v_fwd_min) / (cfg.v_fwd_max - cfg.v_fwd_min).max(1.0)) as f32;
    f[4] = (obs.target_lane.0 as f32) * 0.5;
    f[5] = if obs.posture == Posture::Standing { 1.0 } else { 0.0 };
    f[6] = if obs.posture == Posture::Airborne { 1.0 } else { 0.0 };
    f[7] = if obs.posture == Posture::Rolling { 1.0 } else { 0.0 };

    // 8..11: Pending latency action summary and transition ticks
    f[8] = (obs.lane_transition_ticks_rem as f32) / (cfg.lane_switch_ticks.max(1) as f32);
    f[9] = (obs.roll_ticks_rem as f32) / (cfg.roll_duration_ticks.max(1) as f32);
    f[10] = if obs.grounded { 1.0 } else { 0.0 };

    // 11..29: Per-lane closest visible obstacle features (3 lanes * 6 features = 18)
    for lane_idx in 0..3 {
        let lane = Lane(lane_idx as u8);
        let mut best_dist = obs.horizon_m;
        let mut min_y = 0.0_f64;
        let mut max_y = 0.0_f64;
        let mut rel_v = 0.0_f64;
        let mut has_obs = 0.0_f32;
        let mut is_moving = 0.0_f32;

        for ob in &obs.obstacles {
            if ob.lane != lane {
                continue;
            }
            let d = ob.bounds.min.z - z;
            if ob.bounds.max.z >= z && d < best_dist {
                best_dist = d.max(0.0);
                min_y = ob.bounds.min.y;
                max_y = ob.bounds.max.y;
                rel_v = obs.player_vel.z - ob.velocity.z;
                has_obs = 1.0;
                is_moving = if ob.kind.is_moving() { 1.0 } else { 0.0 };
            }
        }

        let base = 11 + lane_idx * 6;
        f[base] = has_obs;
        f[base + 1] = 1.0 - (best_dist as f32) * inv_h;
        f[base + 2] = (min_y / 3.5) as f32;
        f[base + 3] = (max_y / 3.5) as f32;
        f[base + 4] = (rel_v / 50.0) as f32;
        f[base + 5] = is_moving;
    }

    // 29..32: Per-lane closest visible coin proximity
    for lane_idx in 0..3 {
        let lane = Lane(lane_idx as u8);
        let mut best_coin_d = obs.horizon_m;
        for c in &obs.coins {
            if c.lane == lane && c.pos.z >= z {
                best_coin_d = best_coin_d.min(c.pos.z - z);
            }
        }
        f[29 + lane_idx] = 1.0 - (best_coin_d as f32) * inv_h;
    }

    // 32..36: Fork blocks & ramp/gap indicators
    let cur = obs.target_lane;
    let block_left = obs.forks.iter().any(|fk| fk.blocks_transition(z, cur, -1));
    let block_right = obs.forks.iter().any(|fk| fk.blocks_transition(z, cur, 1));
    let near_ramp = obs
        .surfaces
        .iter()
        .any(|s| s.kind == SurfaceKind::Ramp && s.lane == cur && s.z_start >= z && s.z_start - z < 24.0);
    let near_gap = obs
        .surfaces
        .iter()
        .any(|s| s.kind == SurfaceKind::DeckGap && s.lane == cur && s.z_start >= z && s.z_start - z < 20.0);

    f[32] = if block_left { 1.0 } else { 0.0 };
    f[33] = if block_right { 1.0 } else { 0.0 };
    f[34] = if near_ramp { 1.0 } else { 0.0 };
    f[35] = if near_gap { 1.0 } else { 0.0 };

    // Incorporate pending action signature subtly into feature slot 10? Already represented via position/posture + fork.
    let _ = Action::None;
    f
}
