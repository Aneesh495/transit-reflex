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
                    let blocked = obs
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
            let total = cfg.lane_switch_ticks as f64;
            let done = (total - self.switch_rem as f64) / total;
            let smooth = 0.5 - 0.5 * (std::f64::consts::PI * done).cos();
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
        for seg in &obs.surfaces {
            if seg.lane != lane || (next_x - lane.x_center()).abs() > LANE_WIDTH * 0.48 {
                continue;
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
                            return;
                        }
                    }
                }
            }
        }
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
        for ob in &obs.obstacles {
            let b0 = ob.bounds.translated(ob.velocity * sim_t);
            let b1 = ob.bounds.translated(ob.velocity * (sim_t + dt));
            let z_min = b0.min.z.min(b1.min.z) - 2.0;
            let z_max = b0.max.z.max(b1.max.z) + 2.0;
            if c1.base.z < z_min && c0.base.z < z_min {
                continue;
            }
            if c0.base.z > z_max && c1.base.z > z_max {
                continue;
            }
            let swept = swept_capsule_vs_aabb(c0, c1, b0, b1);
            let clr = if swept.hit {
                -0.01
            } else {
                swept.min_clearance - 0.015
            };
            self.min_clr = self.min_clr.min(clr);
            if clr <= 0.0 {
                self.alive = false;
                self.min_clr = 0.0;
                return;
            }
        }

        // Coin pickup tracking for Collect vs Avoid optimization.
        let p0 = Capsule3::new(c0.base, cfg.coin_pickup_radius, c0.height + 0.15);
        let p1 = Capsule3::new(c1.base, cfg.coin_pickup_radius, c1.height + 0.15);
        let p_mid = Capsule3::new(p0.base.lerp(p1.base, 0.5), p1.radius, p1.height);
        for (idx, coin) in obs.coins.iter().enumerate() {
            if idx < 64 && (self.collected_mask & (1u64 << idx)) != 0 {
                continue;
            }
            if (coin.pos.z - self.z).abs() > 2.5 {
                continue;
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
            traj: Vec<Vec3>,
        }

        let mut beam = vec![Branch {
            node,
            sim_t,
            traj: Vec::new(),
        }];

        let steps_left = self.cfg.horizon_ticks.saturating_sub(obs.pending_actions.len() + 1);
        let macro_step = self.cfg.macro_step_ticks.max(1);
        let num_macros = (steps_left + macro_step - 1) / macro_step;

        for m in 0..num_macros {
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
                        let mut tr = b.traj.clone();
                        if m % 2 == 0 {
                            tr.push(Vec3::new(n.x, n.y, n.z));
                        }
                        candidates.push(Branch {
                            node: n,
                            sim_t: t,
                            traj: tr,
                        });
                    }
                }
            }
            if candidates.is_empty() {
                return None;
            }

            candidates.sort_by(|a, b| {
                let sa = score_branch(&a.node, self.cfg.avoid_coins, self.cfg.safety_clearance_floor);
                let sb = score_branch(&b.node, self.cfg.avoid_coins, self.cfg.safety_clearance_floor);
                sb.total_cmp(&sa)
            });
            // Preserve diversity across (target_lane, posture, grounded) buckets before truncating.
            let mut kept: Vec<Branch> = Vec::with_capacity(self.cfg.beam_width);
            for cand in candidates {
                let dup = kept.iter().any(|k| {
                    k.node.target_lane == cand.node.target_lane
                        && k.node.posture == cand.node.posture
                        && (k.node.roll_rem / 10) == (cand.node.roll_rem / 10)
                        && (k.node.switch_rem == 0) == (cand.node.switch_rem == 0)
                        && k.node.grounded == cand.node.grounded
                        && k.node.coins_hit == cand.node.coins_hit
                        && (k.node.y - cand.node.y).abs() < 0.3
                });
                if !dup {
                    kept.push(cand);
                    if kept.len() >= self.cfg.beam_width {
                        break;
                    }
                }
            }
            beam = kept;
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
            best.traj.clone(),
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
        // Note: Iterator::max_by returns the LAST element on ties, so put preferred actions last.
        let candidates = [
            Action::Roll,
            Action::Jump,
            Action::LaneRight,
            Action::LaneLeft,
            Action::None,
        ];

        struct Eval {
            action: Action,
            slack: f64,
            clr: f64,
            coins: u32,
            lanes_mask: u8,
            traj: Vec<Vec3>,
            score: f64,
        }

        let mut valid: Vec<Eval> = Vec::with_capacity(5);
        for &act in &candidates {
            if act == Action::LaneLeft && obs.target_lane == Lane::LEFT {
                continue;
            }
            if act == Action::LaneRight && obs.target_lane == Lane::RIGHT {
                continue;
            }
            if let Some((slack, clr, coins, lanes_mask, traj)) =
                self.evaluate_root_action(obs, config, act)
            {
                let escape_bonus = (lanes_mask.count_ones() as f64) * 0.4;
                let coin_score = if self.cfg.avoid_coins {
                    -(coins as f64) * 150.0
                } else {
                    (coins as f64) * 8.0
                };
                let safe_bonus = if clr >= self.cfg.safety_clearance_floor {
                    2000.0
                } else {
                    0.0
                };
                let act_cost = if act == Action::None { 0.05 } else { 0.0 };
                let score = safe_bonus + coin_score + clr.min(1.5) * 4.0 + escape_bonus + act_cost;
                valid.push(Eval {
                    action: act,
                    slack,
                    clr,
                    coins,
                    lanes_mask,
                    traj,
                    score,
                });
            }
        }

        if let Some(best) = valid
            .into_iter()
            .max_by(|a, b| a.score.total_cmp(&b.score))
        {
            let coin_conflict = self.cfg.avoid_coins && best.coins > 0;
            PlannerDecision {
                action: best.action,
                mode: self.mode(),
                safe_action_slack_secs: best.slack,
                min_clearance_m: best.clr,
                reachable_lanes_mask: best.lanes_mask,
                predicted_trajectory: best.traj,
                expected_coins: best.coins,
                coin_conflict_detected: coin_conflict,
                used_fallback: false,
            }
        } else {
            // Emergency fallback if all evaluated horizon branches died (e.g., sudden newly unoccluded wall).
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
