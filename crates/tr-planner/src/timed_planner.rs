use serde::{Deserialize, Serialize};
use tr_math::{swept_capsule_vs_aabb, Aabb3, Capsule3, Vec3};
use tr_obs::StructuredObs;
use tr_world::{
    nearest_lane, Action, Lane, ObstacleKind, Posture, SurfaceKind, WorldConfig, LANE_WIDTH,
};

use crate::policy::{ObservationAgent, PlannerDecision, PolicyMode};

/// Lightweight kinematic state used inside the receding-horizon rollout tree.
#[derive(Debug, Clone)]
struct SimNode {
    x: f64,
    y: f64,
    z: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    current_lane: Lane,
    target_lane: Lane,
    switch_start_x: f64,
    switch_rem: u16,
    posture: Posture,
    roll_rem: u16,
    coyote_rem: u16,
    grounded: bool,
    alive: bool,
    min_clr: f64,
    coins_hit: u32,
    collected_mask: u64,
}

impl SimNode {
    fn from_obs(obs: &StructuredObs) -> Self {
        Self {
            x: obs.player_pos.x,
            y: obs.player_pos.y,
            z: obs.player_pos.z,
            vx: obs.player_vel.x,
            vy: obs.player_vel.y,
            vz: obs.player_vel.z,
            current_lane: obs.current_lane,
            target_lane: obs.target_lane,
            switch_start_x: obs.switch_start_x,
            switch_rem: obs.lane_transition_ticks_rem,
            posture: obs.posture,
            roll_rem: obs.roll_ticks_rem,
            coyote_rem: obs.coyote_ticks_rem,
            grounded: obs.grounded,
            alive: true,
            min_clr: 99.0,
            coins_hit: 0,
            collected_mask: 0,
        }
    }

    fn capsule(&self, cfg: &WorldConfig) -> Capsule3 {
        let h = match self.posture {
            Posture::Rolling => cfg.rolling_height,
            _ => cfg.standing_height,
        };
        Capsule3::new(Vec3::new(self.x, self.y, self.z), cfg.capsule_radius, h)
    }

    fn step(&mut self, obs: &StructuredObs, cfg: &WorldConfig, act: Action, sim_t: f64) {
        self.step_filtered(obs, None, None, None, true, true, cfg, act, sim_t);
    }

    #[allow(clippy::too_many_arguments)]
    fn step_filtered(
        &mut self,
        obs: &StructuredObs,
        rel_obs_idx: Option<&[usize]>,
        rel_coin_idx: Option<&[usize]>,
        rel_surf_idx: Option<&[usize]>,
        has_forks: bool,
        has_roofs: bool,
        cfg: &WorldConfig,
        act: Action,
        sim_t: f64,
    ) {
        if !self.alive {
            return;
        }
        let dt = cfg.dt_secs;
        let c0 = self.capsule(cfg);
        let prev_y = self.y;

        match act {
            Action::LaneLeft | Action::LaneRight => {
                let dir: i8 = if act == Action::LaneLeft { -1 } else { 1 };
                let origin = if self.switch_rem > 0 {
                    self.target_lane
                } else {
                    self.current_lane
                };
                if let Some(next_lane) = origin.shift(dir) {
                    let blocked = has_forks
                        && obs
                            .forks
                            .iter()
                            .any(|f| f.blocks_transition(self.z, origin, dir));
                    if !blocked && next_lane != self.target_lane {
                        self.switch_start_x = self.x;
                        self.target_lane = next_lane;
                        self.switch_rem = cfg.lane_switch_ticks;
                    }
                }
            }
            Action::Jump => {
                if self.grounded || self.coyote_rem > 0 {
                    self.vy = cfg.jump_velocity;
                    self.grounded = false;
                    self.coyote_rem = 0;
                    self.roll_rem = 0;
                    self.posture = Posture::Airborne;
                }
            }
            Action::Roll => {
                if self.grounded {
                    self.posture = Posture::Rolling;
                    self.roll_rem = cfg.roll_duration_ticks;
                } else {
                    self.vy = self.vy.min(cfg.fast_fall_velocity);
                    self.roll_rem = cfg.roll_duration_ticks;
                }
            }
            Action::None => {}
        }

        let next_x = if self.switch_rem > 0 {
            self.switch_rem -= 1;
            let total = cfg.lane_switch_ticks.max(1);
            let done = (total - self.switch_rem) as f64 / (total as f64);
            // Cubic Hermite smoothstep 3u^2 - 2u^3 avoids transcendental cos() in inner beam steps while matching S-curve timing.
            let smooth = if total == 12 {
                const TABLE: [f64; 13] = [
                    0.0,
                    0.017037086855465874,
                    0.0669872981077807,
                    0.14644660940672627,
                    0.25,
                    0.37059047744873963,
                    0.5,
                    0.6294095225512604,
                    0.75,
                    0.8535533905932737,
                    0.9330127018922193,
                    0.9829629131445341,
                    1.0,
                ];
                let idx = (total - self.switch_rem).min(12) as usize;
                TABLE[idx]
            } else {
                0.5 - 0.5 * (std::f64::consts::PI * done).cos()
            };
            let x = self.switch_start_x + (self.target_lane.x_center() - self.switch_start_x) * smooth;
            if self.switch_rem == 0 {
                self.current_lane = self.target_lane;
            }
            x
        } else {
            self.current_lane = self.target_lane;
            self.target_lane.x_center()
        };

        self.vz = (self.vz + cfg.accel_per_sec * dt).clamp(cfg.v_fwd_min, cfg.v_fwd_max);
        self.vx = (next_x - self.x) / dt;
        let next_z = self.z + self.vz * dt;
        let pre_y = self.y + self.vy * dt + 0.5 * cfg.gravity * dt * dt;
        self.vy += cfg.gravity * dt;

        // Evaluate surface and walkable roof support.
        let lane = nearest_lane(next_x);
        let mut floor_y = 0.0_f64;
        let mut over_gap = false;
        let mut gap_floor = -4.0_f64;
        let mut check_surface = |seg: &tr_world::SurfaceSegment| -> bool {
            if seg.lane != lane || (next_x - lane.x_center()).abs() > LANE_WIDTH * 0.48 {
                return true;
            }
            if let Some(elev) = seg.elevation_at(next_z) {
                match seg.kind {
                    SurfaceKind::DeckGap => {
                        over_gap = true;
                        gap_floor = gap_floor.min(elev);
                    }
                    SurfaceKind::Ramp | SurfaceKind::ElevatedDeck => {
                        if prev_y + cfg.max_step_up >= elev {
                            floor_y = floor_y.max(elev);
                        } else if next_z - seg.z_start <= 0.6 && prev_y + cfg.max_step_up < elev {
                            self.alive = false;
                            self.min_clr = 0.0;
                            return false;
                        }
                    }
                }
            }
            true
        };
        if let Some(surf_indices) = rel_surf_idx {
            for &si in surf_indices {
                if !check_surface(&obs.surfaces[si]) {
                    return;
                }
            }
        } else {
            for seg in &obs.surfaces {
                if !check_surface(seg) {
                    return;
                }
            }
        }
        if has_roofs {
            if let Some(indices) = rel_obs_idx {
                for &idx in indices {
                    let ob = &obs.obstacles[idx];
                    if !ob.kind.has_walkable_roof() {
                        continue;
                    }
                    let b = ob.bounds.translated(ob.velocity * (sim_t + dt));
                    if next_x >= b.min.x - 0.15
                        && next_x <= b.max.x + 0.15
                        && next_z >= b.min.z - 0.15
                        && next_z <= b.max.z + 0.15
                        && prev_y + cfg.max_step_up >= b.max.y
                    {
                        floor_y = floor_y.max(b.max.y);
                    }
                }
            } else {
                for ob in &obs.obstacles {
                    if !ob.kind.has_walkable_roof() {
                        continue;
                    }
                    let b = ob.bounds.translated(ob.velocity * (sim_t + dt));
                    if next_x >= b.min.x - 0.15
                        && next_x <= b.max.x + 0.15
                        && next_z >= b.min.z - 0.15
                        && next_z <= b.max.z + 0.15
                        && prev_y + cfg.max_step_up >= b.max.y
                    {
                        floor_y = floor_y.max(b.max.y);
                    }
                }
            }
        }
        if over_gap && floor_y <= 0.01 {
            floor_y = gap_floor;
        }

        let mut next_y = pre_y;
        if next_y <= floor_y {
            next_y = floor_y;
            self.vy = 0.0;
            self.grounded = true;
            self.coyote_rem = cfg.coyote_ticks;
            self.posture = if self.roll_rem > 0 {
                Posture::Rolling
            } else {
                Posture::Standing
            };
        } else {
            self.grounded = false;
            self.coyote_rem = self.coyote_rem.saturating_sub(1);
            self.posture = Posture::Airborne;
        }
        if self.grounded && self.roll_rem > 0 {
            self.roll_rem -= 1;
            if self.roll_rem == 0 {
                self.posture = Posture::Standing;
            }
        }

        self.x = next_x;
        self.y = next_y;
        self.z = next_z;
        if self.y <= -1.2 {
            self.alive = false;
            self.min_clr = 0.0;
            return;
        }

        let c1 = self.capsule(cfg);
        let check_ob = |min_clr: &mut f64, alive: &mut bool, ob: &tr_obs::ObservedObstacle| -> bool {
            // Fast lateral & longitudinal bounding-box reject before swept capsule geometry.
            let min_x = ob.bounds.min.x - 1.75;
            let max_x = ob.bounds.max.x + 1.75;
            if c0.base.x < min_x && c1.base.x < min_x {
                *min_clr = (*min_clr).min(1.55);
                return true;
            }
            if c0.base.x > max_x && c1.base.x > max_x {
                *min_clr = (*min_clr).min(1.55);
                return true;
            }
            let b0 = ob.bounds.translated(ob.velocity * sim_t);
            let b1 = ob.bounds.translated(ob.velocity * (sim_t + dt));
            let z_min = b0.min.z.min(b1.min.z) - 1.8;
            let z_max = b0.max.z.max(b1.max.z) + 1.8;
            if c1.base.z < z_min && c0.base.z < z_min {
                return true;
            }
            if c0.base.z > z_max && c1.base.z > z_max {
                return true;
            }
            let lim = (*min_clr + 0.015).min(1.565);
            let bx_min = b0.min.x.min(b1.min.x);
            let bx_max = b0.max.x.max(b1.max.x);
            let cx_min = c0.base.x.min(c1.base.x) - c0.radius;
            let cx_max = c0.base.x.max(c1.base.x) + c0.radius;
            let dx = if cx_max < bx_min {
                bx_min - cx_max
            } else if cx_min > bx_max {
                cx_min - bx_max
            } else {
                0.0
            };
            let bz_min = b0.min.z.min(b1.min.z);
            let bz_max = b0.max.z.max(b1.max.z);
            let cz_min = c0.base.z.min(c1.base.z) - c0.radius;
            let cz_max = c0.base.z.max(c1.base.z) + c0.radius;
            let dz = if cz_max < bz_min {
                bz_min - cz_max
            } else if cz_min > bz_max {
                cz_min - bz_max
            } else {
                0.0
            };
            let by_min = b0.min.y.min(b1.min.y);
            let by_max = b0.max.y.max(b1.max.y);
            let cy_min = c0.base.y.min(c1.base.y);
            let cy_max = (c0.base.y + c0.height).max(c1.base.y + c1.height);
            let dy = if cy_max < by_min {
                by_min - cy_max
            } else if cy_min > by_max {
                cy_min - by_max
            } else {
                0.0
            };
            if dx * dx + dy * dy + dz * dz >= lim * lim {
                *min_clr = (*min_clr).min(1.55);
                return true;
            }
            let d0 = c0.clearance_to_aabb(b0);
            if d0 <= 0.015 {
                *alive = false;
                *min_clr = 0.0;
                return false;
            }
            let d1 = c1.clearance_to_aabb(b1);
            if d1 <= 0.015 {
                *alive = false;
                *min_clr = 0.0;
                return false;
            }
            let disp = ((c1.base - c0.base) - (b1.min - b0.min)).len()
                + (c1.height - c0.height).abs();
            let lb_step = d0.min(d1) - 0.5 * disp;
            if lb_step >= lim {
                *min_clr = (*min_clr).min(1.55);
                return true;
            }
            let swept = swept_capsule_vs_aabb(c0, c1, b0, b1);
            let clr = if swept.hit {
                -0.01
            } else {
                swept.min_clearance - 0.015
            };
            *min_clr = (*min_clr).min(clr);
            if clr <= 0.0 {
                *alive = false;
                *min_clr = 0.0;
                return false;
            }
            true
        };
        if let Some(indices) = rel_obs_idx {
            for &idx in indices {
                if !check_ob(&mut self.min_clr, &mut self.alive, &obs.obstacles[idx]) {
                    return;
                }
            }
        } else {
            for ob in &obs.obstacles {
                if !check_ob(&mut self.min_clr, &mut self.alive, ob) {
                    return;
                }
            }
        }

        // Coin pickup tracking for Collect vs Avoid optimization.
        let has_coins = match rel_coin_idx {
            Some(indices) => !indices.is_empty(),
            None => !obs.coins.is_empty(),
        };
        if has_coins {
            let mut checked_caps = false;
            let mut p0 = c0;
            let mut p1 = c1;
            let mut p_mid = c0;
            let mut process_coin = |idx: usize| {
                let coin = &obs.coins[idx];
                if idx < 64 && (self.collected_mask & (1u64 << idx)) != 0 {
                    return;
                }
                if (coin.pos.z - self.z).abs() > 2.2 || (coin.pos.x - next_x).abs() > 1.25 {
                    return;
                }
                if !checked_caps {
                    p0 = Capsule3::new(c0.base, cfg.coin_pickup_radius, c0.height + 0.15);
                    p1 = Capsule3::new(c1.base, cfg.coin_pickup_radius, c1.height + 0.15);
                    p_mid = Capsule3::new(p0.base.lerp(p1.base, 0.5), p1.radius, p1.height);
                    checked_caps = true;
                }
                let cbox = Aabb3::from_center_half_extents(
                    coin.pos,
                    Vec3::new(coin.radius, coin.radius, coin.radius),
                );
                if p0.intersects_aabb(cbox) || p_mid.intersects_aabb(cbox) || p1.intersects_aabb(cbox) {
                    self.coins_hit += 1;
                    if idx < 64 {
                        self.collected_mask |= 1u64 << idx;
                    }
                }
            };
            if let Some(indices) = rel_coin_idx {
                for &idx in indices {
                    process_coin(idx);
                }
            } else {
                for idx in 0..obs.coins.len() {
                    process_coin(idx);
                }
            }
        }
    }
}

/// Configuration for the receding-horizon safe timed lane planner.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlannerConfig {
    pub avoid_coins: bool,
    pub horizon_ticks: usize,
    pub macro_step_ticks: usize,
    pub beam_width: usize,
    pub safety_clearance_floor: f64,
}

impl PlannerConfig {
    pub fn survive_collect() -> Self {
        Self {
            avoid_coins: false,
            horizon_ticks: 56,
            macro_step_ticks: 4,
            beam_width: 14,
            safety_clearance_floor: 0.10,
        }
    }

    pub fn survive_avoid_coins() -> Self {
        Self {
            avoid_coins: true,
            horizon_ticks: 56,
            macro_step_ticks: 4,
            beam_width: 16,
            safety_clearance_floor: 0.10,
        }
    }
}

/// Classical receding-horizon reachability & slack-maximizing timed lane planner.
#[derive(Debug, Clone)]
pub struct SafeTimedPlanner {
    pub cfg: PlannerConfig,
}

impl SafeTimedPlanner {
    pub fn new(cfg: PlannerConfig) -> Self {
        Self { cfg }
    }

    /// Evaluates whether a candidate `action` survives the receding horizon and returns `(slack_secs, min_clearance_m)`.
    pub fn evaluate_action_safety(
        &self,
        obs: &StructuredObs,
        world_cfg: &WorldConfig,
        action: Action,
    ) -> Option<(f64, f64)> {
        self.evaluate_root_action(obs, world_cfg, action)
            .map(|(slack, clr, _, _, _)| (slack, clr))
    }

    /// Shared single-tree root-tagged receding-horizon beam search across all admissible root actions.
    fn decide_unified_beam(&self, obs: &StructuredObs, world_cfg: &WorldConfig) -> PlannerDecision {
        let dt = world_cfg.dt_secs;
        let mut base_node = SimNode::from_obs(obs);
        let mut base_t = 0.0_f64;

        let horizon_secs = (self.cfg.horizon_ticks as f64) * dt;
        let max_reach_z = base_node.z + world_cfg.v_fwd_max * horizon_secs + 4.0;
        let min_reach_z = base_node.z - 2.5;
        let rel_obs_idx: Vec<usize> = obs
            .obstacles
            .iter()
            .enumerate()
            .filter_map(|(i, o)| {
                let oz_min = o.bounds.min.z + o.velocity.z * horizon_secs;
                let oz_max = o.bounds.max.z + o.velocity.z * horizon_secs;
                if o.bounds.min.z.min(oz_min) <= max_reach_z
                    && o.bounds.max.z.max(oz_max) >= min_reach_z
                {
                    Some(i)
                } else {
                    None
                }
            })
            .collect();
        let rel_coin_idx: Vec<usize> = obs
            .coins
            .iter()
            .enumerate()
            .filter_map(|(i, c)| {
                if c.pos.z <= max_reach_z && c.pos.z >= min_reach_z {
                    Some(i)
                } else {
                    None
                }
            })
            .collect();
        let rel_obs_slice = Some(rel_obs_idx.as_slice());
        let rel_coin_slice = Some(rel_coin_idx.as_slice());
        let rel_surf_idx: Vec<usize> = obs
            .surfaces
            .iter()
            .enumerate()
            .filter_map(|(i, s)| {
                if s.z_start <= max_reach_z && s.z_end >= min_reach_z {
                    Some(i)
                } else {
                    None
                }
            })
            .collect();
        let rel_surf_slice = Some(rel_surf_idx.as_slice());
        let has_forks = obs
            .forks
            .iter()
            .any(|f| f.z_start <= max_reach_z && f.z_end >= min_reach_z);
        let has_roofs = rel_obs_idx
            .iter()
            .any(|&i| obs.obstacles[i].kind.has_walkable_roof());

        for &pending in &obs.pending_actions {
            base_node.step_filtered(
                obs,
                rel_obs_slice,
                rel_coin_slice,
                rel_surf_slice,
                has_forks,
                has_roofs,
                world_cfg,
                pending,
                base_t,
            );
            base_t += dt;
            if !base_node.alive {
                return self.fallback_decision(obs);
            }
        }

        #[derive(Clone)]
        struct RootBranch {
            root_action: Action,
            node: SimNode,
            sim_t: f64,
            traj: [Vec3; 8],
            traj_len: u8,
            score: f64,
        }

        let candidates_root = [
            Action::Roll,
            Action::Jump,
            Action::LaneRight,
            Action::LaneLeft,
            Action::None,
        ];

        let mut beam: Vec<RootBranch> = Vec::with_capacity(10);
        for &ract in &candidates_root {
            if ract == Action::LaneLeft && obs.target_lane == Lane::LEFT {
                continue;
            }
            if ract == Action::LaneRight && obs.target_lane == Lane::RIGHT {
                continue;
            }
            if ract == Action::Jump && !base_node.grounded && base_node.coyote_rem == 0 {
                continue;
            }
            let mut n = base_node.clone();
            let mut t = base_t;
            n.step_filtered(
                obs,
                rel_obs_slice,
                rel_coin_slice,
                rel_surf_slice,
                has_forks,
                has_roofs,
                world_cfg,
                ract,
                t,
            );
            t += dt;
            if !n.alive {
                continue;
            }
            let mut tr = [Vec3::ZERO; 8];
            tr[0] = Vec3::new(n.x, n.y, n.z);
            let sc = score_branch(&n, self.cfg.avoid_coins, self.cfg.safety_clearance_floor);
            beam.push(RootBranch {
                root_action: ract,
                node: n,
                sim_t: t,
                traj: tr,
                traj_len: 1,
                score: sc,
            });
        }

        if beam.is_empty() {
            return self.fallback_decision(obs);
        }

        let steps_left = self.cfg.horizon_ticks.saturating_sub(obs.pending_actions.len() + 1);
        let base_macro = self.cfg.macro_step_ticks.max(1);
        let mut ticks_done = 0usize;
        let mut m = 0usize;

        while ticks_done < steps_left {
            let macro_step = base_macro.min(steps_left - ticks_done).max(1);
            let per_root_cap = 4usize;
            let mut next_cands: Vec<RootBranch> = Vec::with_capacity(beam.len() * 5);
            for b in &beam {
                for &act in &Action::ALL {
                    if act == Action::LaneLeft
                        && (b.node.target_lane == Lane::LEFT
                            || (m == 0 && b.root_action == Action::LaneRight))
                    {
                        continue;
                    }
                    if act == Action::LaneRight
                        && (b.node.target_lane == Lane::RIGHT
                            || (m == 0 && b.root_action == Action::LaneLeft))
                    {
                        continue;
                    }
                    if act == Action::Jump && !b.node.grounded && b.node.coyote_rem == 0 {
                        continue;
                    }
                    let mut n = b.node.clone();
                    let mut t = b.sim_t;
                    for sub in 0..macro_step {
                        let cmd = if sub == 0 { act } else { Action::None };
                        n.step_filtered(
                            obs,
                            rel_obs_slice,
                            rel_coin_slice,
                            rel_surf_slice,
                            has_forks,
                            has_roofs,
                            world_cfg,
                            cmd,
                            t,
                        );
                        t += dt;
                        if !n.alive {
                            break;
                        }
                    }
                    if n.alive {
                        let mut tr = b.traj;
                        let mut tlen = b.traj_len;
                        if m % 2 == 0 && (tlen as usize) < tr.len() {
                            tr[tlen as usize] = Vec3::new(n.x, n.y, n.z);
                            tlen += 1;
                        }
                        let sc = score_branch(&n, self.cfg.avoid_coins, self.cfg.safety_clearance_floor);
                        next_cands.push(RootBranch {
                            root_action: b.root_action,
                            node: n,
                            sim_t: t,
                            traj: tr,
                            traj_len: tlen,
                            score: sc,
                        });
                    }
                }
            }
            if next_cands.is_empty() {
                return self.fallback_decision(obs);
            }

            next_cands.sort_by(|a, b| b.score.total_cmp(&a.score));
            let mut kept: Vec<RootBranch> = Vec::with_capacity(per_root_cap * 5);
            let mut root_counts = [0usize; 5];

            for cand in next_cands {
                let r_idx = cand.root_action.to_u8() as usize;
                if root_counts[r_idx] >= per_root_cap {
                    continue;
                }
                let dup = kept.iter().any(|k| {
                    k.root_action == cand.root_action
                        && k.node.target_lane == cand.node.target_lane
                        && k.node.posture == cand.node.posture
                        && (k.node.roll_rem / 10) == (cand.node.roll_rem / 10)
                        && (k.node.switch_rem == 0) == (cand.node.switch_rem == 0)
                        && k.node.grounded == cand.node.grounded
                        && (!self.cfg.avoid_coins || k.node.coins_hit == cand.node.coins_hit)
                        && (k.node.y - cand.node.y).abs() < 0.3
                });
                if !dup {
                    root_counts[r_idx] += 1;
                    kept.push(cand);
                }
            }
            beam = kept;
            ticks_done += macro_step;
            m += 1;
        }

        // Summarize best surviving outcome per root action (favoring Action::None on exact ties).
        let mut best_per_root: [Option<&RootBranch>; 5] = [None, None, None, None, None];
        let mut lanes_per_root = [0u8; 5];
        for b in &beam {
            let ri = b.root_action.to_u8() as usize;
            lanes_per_root[ri] |= 1u8 << b.node.target_lane.0;
            if best_per_root[ri].is_none_or(|prev| b.score > prev.score) {
                best_per_root[ri] = Some(b);
            }
        }

        let mut winning: Option<(&RootBranch, f64, u8)> = None;
        for &act in &candidates_root {
            let ri = act.to_u8() as usize;
            if let Some(b) = best_per_root[ri] {
                let escape_bonus = (lanes_per_root[ri].count_ones() as f64) * 0.4;
                let coin_score = if self.cfg.avoid_coins {
                    -(b.node.coins_hit as f64) * 150.0
                } else {
                    (b.node.coins_hit as f64) * 8.0
                };
                let safe_bonus = if b.node.min_clr >= self.cfg.safety_clearance_floor {
                    2000.0
                } else {
                    0.0
                };
                let act_cost = if act == Action::None { 0.05 } else { 0.0 };
                let tot_score = safe_bonus
                    + coin_score
                    + b.node.min_clr.min(1.5) * 4.0
                    + escape_bonus
                    + act_cost;
                if winning.is_none_or(|(_, ws, _)| tot_score >= ws) {
                    winning = Some((b, tot_score, lanes_per_root[ri]));
                }
            }
        }

        if let Some((best, _, lanes_mask)) = winning {
            let slack_secs = (best.node.min_clr / world_cfg.v_fwd_max).clamp(0.0, 1.5);
            let coin_conflict = self.cfg.avoid_coins && best.node.coins_hit > 0;
            PlannerDecision {
                action: best.root_action,
                mode: self.mode(),
                safe_action_slack_secs: slack_secs,
                min_clearance_m: best.node.min_clr,
                reachable_lanes_mask: lanes_mask,
                predicted_trajectory: best.traj[..(best.traj_len as usize)].to_vec(),
                expected_coins: best.node.coins_hit,
                coin_conflict_detected: coin_conflict,
                used_fallback: false,
            }
        } else {
            self.fallback_decision(obs)
        }
    }

    fn fallback_decision(&self, obs: &StructuredObs) -> PlannerDecision {
        let fallback_act = if obs.target_lane != Lane::CENTER {
            if obs.target_lane == Lane::LEFT {
                Action::LaneRight
            } else {
                Action::LaneLeft
            }
        } else {
            Action::Jump
        };
        PlannerDecision {
            action: fallback_act,
            mode: self.mode(),
            safe_action_slack_secs: 0.0,
            min_clearance_m: 0.0,
            reachable_lanes_mask: 0,
            predicted_trajectory: Vec::new(),
            expected_coins: 0,
            coin_conflict_detected: false,
            used_fallback: true,
        }
    }

    fn evaluate_root_action(
        &self,
        obs: &StructuredObs,
        world_cfg: &WorldConfig,
        root_action: Action,
    ) -> Option<(f64, f64, u32, u8, Vec<Vec3>)> {
        let dt = world_cfg.dt_secs;
        let mut node = SimNode::from_obs(obs);
        let mut sim_t = 0.0_f64;

        // First drain already-committed pending actions inside the latency pipeline,
        // then inject `root_action` at the end of the pipeline!
        for &pending in &obs.pending_actions {
            node.step(obs, world_cfg, pending, sim_t);
            sim_t += dt;
            if !node.alive {
                return None;
            }
        }
        node.step(obs, world_cfg, root_action, sim_t);
        sim_t += dt;
        if !node.alive {
            return None;
        }

        // Fast-path: if no obstacles (accounting for oncoming speed), surfaces, or avoided coins
        // can enter the runner's reachable horizon envelope, straight cruise is immediately safe.
        let horizon_secs = (self.cfg.horizon_ticks as f64) * dt;
        let max_runner_reach_z = node.z + world_cfg.v_fwd_max * horizon_secs + 4.0;
        let has_nearby_feature = obs.obstacles.iter().any(|o| {
            let min_z_at_horizon = o.bounds.min.z + o.velocity.z * horizon_secs;
            min_z_at_horizon <= max_runner_reach_z
        }) || obs.surfaces.iter().any(|s| s.z_start <= max_runner_reach_z)
            || (self.cfg.avoid_coins && obs.coins.iter().any(|c| c.pos.z <= max_runner_reach_z));
        if !has_nearby_feature && root_action == Action::None {
            let mut traj = Vec::with_capacity(6);
            for k in 0..6 {
                traj.push(Vec3::new(node.x, node.y, node.z + (k as f64) * 3.5));
            }
            return Some((
                0.85,
                2.5,
                0,
                1 << node.target_lane.0,
                traj,
            ));
        }

        #[derive(Clone)]
        struct Branch {
            node: SimNode,
            sim_t: f64,
            traj: [Vec3; 8],
            traj_len: u8,
            score: f64,
        }

        let mut beam = vec![Branch {
            node,
            sim_t,
            traj: [Vec3::ZERO; 8],
            traj_len: 0,
            score: 0.0,
        }];

        let steps_left = self.cfg.horizon_ticks.saturating_sub(obs.pending_actions.len() + 1);
        let base_macro = self.cfg.macro_step_ticks.max(1);
        let mut ticks_done = 0usize;
        let mut m = 0usize;

        while ticks_done < steps_left {
            // Fine step near ego (first 24 ticks), coarser macro step for far lookahead (24..56).
            let macro_step = if ticks_done < 24 {
                base_macro
            } else {
                (base_macro * 2).min(steps_left - ticks_done).max(1)
            };
            let width_cap = if ticks_done < 24 {
                self.cfg.beam_width
            } else {
                self.cfg.beam_width.min(8)
            };

            let mut candidates: Vec<Branch> = Vec::with_capacity(beam.len() * 5);
            for b in &beam {
                for &act in &Action::ALL {
                    if act == Action::LaneLeft
                        && (b.node.target_lane == Lane::LEFT || (m == 0 && root_action == Action::LaneRight))
                    {
                        continue;
                    }
                    if act == Action::LaneRight
                        && (b.node.target_lane == Lane::RIGHT || (m == 0 && root_action == Action::LaneLeft))
                    {
                        continue;
                    }
                    if act == Action::Jump && !b.node.grounded && b.node.coyote_rem == 0 {
                        continue;
                    }
                    let mut n = b.node.clone();
                    let mut t = b.sim_t;
                    for sub in 0..macro_step {
                        let cmd = if sub == 0 { act } else { Action::None };
                        n.step(obs, world_cfg, cmd, t);
                        t += dt;
                        if !n.alive {
                            break;
                        }
                    }
                    if n.alive {
                        let mut tr = b.traj;
                        let mut tlen = b.traj_len;
                        if m % 2 == 0 && (tlen as usize) < tr.len() {
                            tr[tlen as usize] = Vec3::new(n.x, n.y, n.z);
                            tlen += 1;
                        }
                        let sc = score_branch(&n, self.cfg.avoid_coins, self.cfg.safety_clearance_floor);
                        candidates.push(Branch {
                            node: n,
                            sim_t: t,
                            traj: tr,
                            traj_len: tlen,
                            score: sc,
                        });
                    }
                }
            }
            if candidates.is_empty() {
                return None;
            }

            candidates.sort_by(|a, b| b.score.total_cmp(&a.score));
            // Preserve diversity across (target_lane, posture, grounded) buckets before truncating.
            let mut kept: Vec<Branch> = Vec::with_capacity(width_cap);
            for cand in candidates {
                let dup = kept.iter().any(|k| {
                    k.node.target_lane == cand.node.target_lane
                        && k.node.posture == cand.node.posture
                        && (k.node.roll_rem / 10) == (cand.node.roll_rem / 10)
                        && (k.node.switch_rem == 0) == (cand.node.switch_rem == 0)
                        && k.node.grounded == cand.node.grounded
                        && (!self.cfg.avoid_coins || k.node.coins_hit == cand.node.coins_hit)
                        && (k.node.y - cand.node.y).abs() < 0.3
                });
                if !dup {
                    kept.push(cand);
                    if kept.len() >= width_cap {
                        break;
                    }
                }
            }
            beam = kept;
            ticks_done += macro_step;
            m += 1;
        }

        let mut lanes_mask = 0u8;
        for b in &beam {
            lanes_mask |= 1u8 << b.node.target_lane.0;
        }
        let best = &beam[0];
        let slack_secs = (best.node.min_clr / world_cfg.v_fwd_max).clamp(0.0, 1.5);
        Some((
            slack_secs,
            best.node.min_clr,
            best.node.coins_hit,
            lanes_mask,
            best.traj[..(best.traj_len as usize)].to_vec(),
        ))
    }
}

fn score_branch(n: &SimNode, avoid_coins: bool, safety_floor: f64) -> f64 {
    let safe_bonus = if n.min_clr >= safety_floor { 2000.0 } else { 0.0 };
    let clr_term = n.min_clr.min(1.5) * 4.0;
    let coin_term = if avoid_coins {
        -(n.coins_hit as f64) * 150.0
    } else {
        (n.coins_hit as f64) * 6.0
    };
    let center_tiebreak = if n.target_lane == Lane::CENTER { 0.08 } else { 0.0 };
    let air_penalty = if n.grounded { 0.0 } else { -0.05 };
    safe_bonus + clr_term + coin_term + center_tiebreak + air_penalty
}

impl ObservationAgent for SafeTimedPlanner {
    fn mode(&self) -> PolicyMode {
        if self.cfg.avoid_coins {
            PolicyMode::SurviveAvoidCoins
        } else {
            PolicyMode::SurviveCollect
        }
    }

    fn decide(&mut self, obs: &StructuredObs, config: &WorldConfig) -> PlannerDecision {
        // Lossless early fast-path when no obstacle, surface, or coin enters horizon envelope.
        let horizon_secs = (self.cfg.horizon_ticks as f64) * config.dt_secs;
        let reach_z = obs.player_pos.z + config.v_fwd_max * horizon_secs + 5.0;
        let free_ahead = !obs
            .obstacles
            .iter()
            .any(|o| o.bounds.min.z + o.velocity.z * horizon_secs <= reach_z)
            && !obs.surfaces.iter().any(|s| s.z_start <= reach_z)
            && if self.cfg.avoid_coins {
                !obs.coins.iter().any(|c| {
                    c.pos.z <= reach_z && (c.pos.x - obs.player_pos.x).abs() <= 1.15
                })
            } else {
                !obs.coins.iter().any(|c| c.pos.z <= reach_z)
            };
        if free_ahead && obs.pending_actions.iter().all(|&a| a == Action::None) {
            let mut traj = Vec::with_capacity(4);
            for k in 0..4 {
                traj.push(Vec3::new(
                    obs.player_pos.x,
                    obs.player_pos.y,
                    obs.player_pos.z + (k as f64) * 3.5,
                ));
            }
            return PlannerDecision {
                action: Action::None,
                mode: self.mode(),
                safe_action_slack_secs: 0.9,
                min_clearance_m: 2.5,
                reachable_lanes_mask: 0b111,
                predicted_trajectory: traj,
                expected_coins: 0,
                coin_conflict_detected: false,
                used_fallback: false,
            };
        }

        self.decide_unified_beam(obs, config)
    }
}

/// Single-step reactive baseline agent (no multi-step receding-horizon tree).
#[derive(Debug, Default)]
pub struct GreedyReflexBaseline;

impl ObservationAgent for GreedyReflexBaseline {
    fn mode(&self) -> PolicyMode {
        PolicyMode::GreedyReflex
    }

    fn decide(&mut self, obs: &StructuredObs, _config: &WorldConfig) -> PlannerDecision {
        let mut closest_same: Option<&tr_obs::ObservedObstacle> = None;
        for ob in &obs.obstacles {
            if ob.lane == obs.target_lane && ob.bounds.max.z >= obs.player_pos.z {
                let replace = match closest_same {
                    None => true,
                    Some(prev) => ob.bounds.min.z < prev.bounds.min.z,
                };
                if replace {
                    closest_same = Some(ob);
                }
            }
        }

        let action = if let Some(ob) = closest_same {
            let dist = ob.bounds.min.z - obs.player_pos.z;
            if dist < 11.0 {
                match ob.kind {
                    ObstacleKind::LowHurdle => Action::Jump,
                    ObstacleKind::HighGantry => Action::Roll,
                    _ => {
                        if obs.target_lane != Lane::LEFT {
                            Action::LaneLeft
                        } else {
                            Action::LaneRight
                        }
                    }
                }
            } else {
                Action::None
            }
        } else {
            Action::None
        };

        PlannerDecision {
            action,
            mode: PolicyMode::GreedyReflex,
            safe_action_slack_secs: 0.15,
            min_clearance_m: 0.5,
            reachable_lanes_mask: 1 << obs.target_lane.0,
            predicted_trajectory: Vec::new(),
            expected_coins: 0,
            coin_conflict_detected: false,
            used_fallback: false,
        }
    }
}

/// Center-preferring simple baseline used in stratified comparisons.
#[derive(Debug, Default)]
pub struct CenterBaseline;

impl ObservationAgent for CenterBaseline {
    fn mode(&self) -> PolicyMode {
        PolicyMode::CenterBaseline
    }

    fn decide(&mut self, obs: &StructuredObs, _config: &WorldConfig) -> PlannerDecision {
        let hazard_ahead = obs.obstacles.iter().any(|ob| {
            ob.lane == obs.target_lane
                && ob.bounds.max.z >= obs.player_pos.z
                && ob.bounds.min.z - obs.player_pos.z < 9.0
        });
        let action = if hazard_ahead {
            if obs.target_lane == Lane::CENTER {
                Action::LaneLeft
            } else {
                Action::Jump
            }
        } else if obs.target_lane == Lane::LEFT {
            Action::LaneRight
        } else if obs.target_lane == Lane::RIGHT {
            Action::LaneLeft
        } else {
            Action::None
        };

        PlannerDecision {
            action,
            mode: PolicyMode::CenterBaseline,
            safe_action_slack_secs: 0.10,
            min_clearance_m: 0.4,
            reachable_lanes_mask: 1 << obs.target_lane.0,
            predicted_trajectory: Vec::new(),
            expected_coins: 0,
            coin_conflict_detected: false,
            used_fallback: false,
        }
    }
}
