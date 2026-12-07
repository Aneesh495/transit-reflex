use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use tr_math::{swept_capsule_vs_aabb, Aabb3, Capsule3, TickClock, Vec3};

use crate::actions::{Action, Posture};
use crate::config::{DifficultyStratum, ThemeVariant, WorldConfig, LANE_WIDTH};
use crate::entities::{FluxCoin, Lane, Obstacle, OneWayFork, SurfaceKind, SurfaceSegment};

/// Explicit failure taxonomy distinguishing collision causes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CrashReason {
    ObstacleImpact,
    ForkWallImpact,
    RampFrontWallImpact,
    DeckGapFall,
}

/// Detailed record of a collision or fatal fall event.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CrashInfo {
    pub tick: u64,
    pub reason: CrashReason,
    pub obstacle_id: Option<u64>,
    pub toi: f64,
    pub player_pos: Vec3,
    pub normal: Vec3,
}

/// Observable per-tick simulation events retained for replay and verification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum TickEvent {
    CoinCollected {
        tick: u64,
        coin_id: u64,
        value: u32,
        pos: Vec3,
    },
    NearMiss {
        tick: u64,
        obstacle_id: u64,
        clearance_m: f64,
    },
    ForkTransitionBlocked {
        tick: u64,
        fork_id: u64,
        from_lane: u8,
        attempted_dir: i8,
    },
    Crash(CrashInfo),
}

/// Runner kinematic and scoring state.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlayerState {
    pub pos: Vec3,
    pub vel: Vec3,
    pub current_lane: Lane,
    pub target_lane: Lane,
    pub switch_start_x: f64,
    pub lane_transition_ticks_rem: u16,
    pub lane_transition_total_ticks: u16,
    pub posture: Posture,
    pub roll_ticks_rem: u16,
    pub coyote_ticks_rem: u16,
    pub grounded: bool,
    pub alive: bool,
    pub crash: Option<CrashInfo>,
    pub coins_collected: u64,
    pub score_tokens: u64,
    pub near_misses: u64,
    pub survival_ticks: u64,
    pub distance_m: f64,
    /// IDs of obstacles that already triggered a near-miss event to prevent double-counting.
    pub near_missed_ids: Vec<u64>,
}

impl PlayerState {
    /// Initializes runner at the origin in the center lane.
    pub fn initial(config: &WorldConfig) -> Self {
        Self {
            pos: Vec3::new(Lane::CENTER.x_center(), 0.0, 0.0),
            vel: Vec3::new(0.0, 0.0, config.v_fwd_min),
            current_lane: Lane::CENTER,
            target_lane: Lane::CENTER,
            switch_start_x: Lane::CENTER.x_center(),
            lane_transition_ticks_rem: 0,
            lane_transition_total_ticks: config.lane_switch_ticks,
            posture: Posture::Standing,
            roll_ticks_rem: 0,
            coyote_ticks_rem: config.coyote_ticks,
            grounded: true,
            alive: true,
            crash: None,
            coins_collected: 0,
            score_tokens: 0,
            near_misses: 0,
            survival_ticks: 0,
            distance_m: 0.0,
            near_missed_ids: Vec::new(),
        }
    }

    /// Current capsule height based on posture.
    #[inline]
    pub fn capsule_height(&self, config: &WorldConfig) -> f64 {
        match self.posture {
            Posture::Rolling => config.rolling_height,
            Posture::Standing | Posture::Airborne => config.standing_height,
        }
    }

    /// Returns the runner's clipped collision capsule at the current position.
    #[inline]
    pub fn capsule(&self, config: &WorldConfig) -> Capsule3 {
        Capsule3::new(self.pos, config.capsule_radius, self.capsule_height(config))
    }
}

/// Complete deterministic world snapshot.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorldState {
    pub config: WorldConfig,
    pub clock: TickClock,
    pub seed: u64,
    pub stratum: DifficultyStratum,
    pub theme: ThemeVariant,
    pub player: PlayerState,
    pub obstacles: Vec<Obstacle>,
    pub surfaces: Vec<SurfaceSegment>,
    pub forks: Vec<OneWayFork>,
    pub coins: Vec<FluxCoin>,
    pub next_chunk_index: u64,
    pub active_chunk_z_end: f64,
    pub events: Vec<TickEvent>,
    pub last_action: Action,
}

/// Outcome returned by a single fixed-step simulation transition.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepOutcome {
    pub tick: u64,
    pub alive: bool,
    pub coins_delta: u64,
    pub near_miss_delta: u64,
    pub min_obstacle_clearance: f64,
    pub state_hash: String,
    pub events: Vec<TickEvent>,
}

impl WorldState {
    /// Creates an empty initialized world with the given seed, difficulty, and theme.
    pub fn new(
        seed: u64,
        stratum: DifficultyStratum,
        theme: ThemeVariant,
        config: WorldConfig,
    ) -> Self {
        let player = PlayerState::initial(&config);
        Self {
            config,
            clock: TickClock::default(),
            seed,
            stratum,
            theme,
            player,
            obstacles: Vec::new(),
            surfaces: Vec::new(),
            forks: Vec::new(),
            coins: Vec::new(),
            next_chunk_index: 0,
            active_chunk_z_end: 0.0,
            events: Vec::new(),
            last_action: Action::None,
        }
    }

    /// Prunes expired entities far behind the runner (`z < player.pos.z - 25.0`)
    /// to maintain bounded memory during multi-million-tick soaks.
    pub fn prune_behind(&mut self) {
        let cutoff = self.player.pos.z - 25.0;
        self.obstacles.retain(|o| o.bounds.max.z >= cutoff);
        self.surfaces.retain(|s| s.z_end >= cutoff);
        self.forks.retain(|f| f.z_end >= cutoff);
        self.coins.retain(|c| !c.collected && c.pos.z >= cutoff);
        if self.player.near_missed_ids.len() > 128 {
            let drain_count = self.player.near_missed_ids.len() - 64;
            self.player.near_missed_ids.drain(0..drain_count);
        }
    }

    /// Computes canonical SHA-256 hash of the simulation state for deterministic replay verification.
    pub fn state_hash_hex(&self) -> String {
        let mut h = Sha256::new();
        h.update(self.clock.tick.to_le_bytes());
        h.update(self.seed.to_le_bytes());
        h.update(self.player.pos.x.to_bits().to_le_bytes());
        h.update(self.player.pos.y.to_bits().to_le_bytes());
        h.update(self.player.pos.z.to_bits().to_le_bytes());
        h.update(self.player.vel.x.to_bits().to_le_bytes());
        h.update(self.player.vel.y.to_bits().to_le_bytes());
        h.update(self.player.vel.z.to_bits().to_le_bytes());
        h.update([
            self.player.current_lane.0,
            self.player.target_lane.0,
            self.player.alive as u8,
            self.player.grounded as u8,
        ]);
        h.update(self.player.coins_collected.to_le_bytes());
        h.update(self.player.near_misses.to_le_bytes());
        h.update(self.player.survival_ticks.to_le_bytes());
        let digest = h.finalize();
        hex_encode(&digest)
    }

    /// Evaluates supporting floor elevation beneath `(x, z)` given previous elevation `prev_y`.
    /// Returns `(floor_y, hit_ramp_front_wall)`.
    pub fn evaluate_support(&self, x: f64, z: f64, prev_y: f64) -> (f64, bool) {
        let lane = nearest_lane(x);
        let mut best_floor = 0.0_f64;
        let mut over_gap = false;
        let mut gap_floor = -4.0_f64;

        for seg in &self.surfaces {
            if seg.lane != lane {
                continue;
            }
            if (x - lane.x_center()).abs() > LANE_WIDTH * 0.48 {
                continue;
            }
            if let Some(elev) = seg.elevation_at(z) {
                match seg.kind {
                    SurfaceKind::DeckGap => {
                        over_gap = true;
                        gap_floor = gap_floor.min(elev);
                    }
                    SurfaceKind::Ramp | SurfaceKind::ElevatedDeck => {
                        if prev_y + self.config.max_step_up >= elev {
                            best_floor = best_floor.max(elev);
                        } else if z - seg.z_start <= 0.6 && prev_y + self.config.max_step_up < elev {
                            // Runner impacted the solid vertical abutment at the front/side of an elevated deck.
                            return (best_floor, true);
                        }
                    }
                }
            }
        }

        // Check walkable roofs on moving ExpressTrams and FreightCars.
        for obs in &self.obstacles {
            if !obs.active || !obs.kind.has_walkable_roof() {
                continue;
            }
            if x >= obs.bounds.min.x - 0.15
                && x <= obs.bounds.max.x + 0.15
                && z >= obs.bounds.min.z - 0.15
                && z <= obs.bounds.max.z + 0.15
            {
                let roof_y = obs.bounds.max.y;
                if prev_y + self.config.max_step_up >= roof_y {
                    best_floor = best_floor.max(roof_y);
                }
            }
        }

        if over_gap && best_floor <= 0.01 {
            return (gap_floor, false);
        }
        (best_floor, false)
    }
}

/// Advances the deterministic fixed-step simulation by one tick (`DT_SECS`).
pub fn step_world(world: &mut WorldState, action: Action) -> StepOutcome {
    let tick = world.clock.advance();
    world.last_action = action;

    if !world.player.alive {
        return StepOutcome {
            tick,
            alive: false,
            coins_delta: 0,
            near_miss_delta: 0,
            min_obstacle_clearance: 0.0,
            state_hash: world.state_hash_hex(),
            events: Vec::new(),
        };
    }

    let dt = world.config.dt_secs;
    let mut tick_events: Vec<TickEvent> = Vec::new();
    let coins_before = world.player.coins_collected;
    let near_misses_before = world.player.near_misses;

    let c0 = world.player.capsule(&world.config);
    let prev_pos = world.player.pos;

    // 1. Process discrete action inputs with fork & posture constraints.
    match action {
        Action::LaneLeft | Action::LaneRight => {
            let dir: i8 = if action == Action::LaneLeft { -1 } else { 1 };
            let origin_lane = if world.player.lane_transition_ticks_rem > 0 {
                world.player.target_lane
            } else {
                world.player.current_lane
            };
            if let Some(next_lane) = origin_lane.shift(dir) {
                let mut blocked_by_fork = None;
                for fork in &world.forks {
                    if fork.blocks_transition(world.player.pos.z, origin_lane, dir) {
                        blocked_by_fork = Some(fork.id);
                        break;
                    }
                }
                if let Some(fork_id) = blocked_by_fork {
                    tick_events.push(TickEvent::ForkTransitionBlocked {
                        tick,
                        fork_id,
                        from_lane: origin_lane.0,
                        attempted_dir: dir,
                    });
                } else if next_lane != world.player.target_lane {
                    world.player.switch_start_x = world.player.pos.x;
                    world.player.target_lane = next_lane;
                    world.player.lane_transition_ticks_rem = world.config.lane_switch_ticks;
                    world.player.lane_transition_total_ticks = world.config.lane_switch_ticks;
                }
            }
        }
        Action::Jump => {
            let can_jump = world.player.grounded || world.player.coyote_ticks_rem > 0;
            if can_jump {
                world.player.vel.y = world.config.jump_velocity;
                world.player.grounded = false;
                world.player.coyote_ticks_rem = 0;
                world.player.roll_ticks_rem = 0;
                world.player.posture = Posture::Airborne;
            }
        }
        Action::Roll => {
            if world.player.grounded {
                world.player.posture = Posture::Rolling;
                world.player.roll_ticks_rem = world.config.roll_duration_ticks;
            } else {
                // Mid-air roll initiates fast-fall and prepares immediate roll on touchdown.
                world.player.vel.y = world.player.vel.y.min(world.config.fast_fall_velocity);
                world.player.roll_ticks_rem = world.config.roll_duration_ticks;
            }
        }
        Action::None => {}
    }

    // 2. Advance lateral lane transition smoothly using deterministic cosine ease.
    let next_x = if world.player.lane_transition_ticks_rem > 0 {
        world.player.lane_transition_ticks_rem -= 1;
        let total = world.player.lane_transition_total_ticks.max(1) as f64;
        let done = (total - world.player.lane_transition_ticks_rem as f64) / total;
        let smooth = 0.5 - 0.5 * (std::f64::consts::PI * done).cos();
        let target_x = world.player.target_lane.x_center();
        let x = world.player.switch_start_x + (target_x - world.player.switch_start_x) * smooth;
        if world.player.lane_transition_ticks_rem == 0 {
            world.player.current_lane = world.player.target_lane;
        }
        x
    } else {
        world.player.current_lane = world.player.target_lane;
        world.player.target_lane.x_center()
    };

    // 3. Advance longitudinal velocity & coordinate within declared bounded speed interval.
    let target_vz = (world.config.v_fwd_min + world.config.accel_per_sec * (tick as f64 * dt))
        .clamp(world.config.v_fwd_min, world.config.v_fwd_max);
    world.player.vel.z = target_vz;
    world.player.vel.x = (next_x - prev_pos.x) / dt;
    let next_z = prev_pos.z + target_vz * dt;

    // 4. Advance vertical motion and clip to track/ramp/roof support elevation.
    let pre_y = prev_pos.y + world.player.vel.y * dt + 0.5 * world.config.gravity * dt * dt;
    world.player.vel.y += world.config.gravity * dt;

    let (floor_y, ramp_wall_hit) = world.evaluate_support(next_x, next_z, prev_pos.y);

    if ramp_wall_hit {
        let crash = CrashInfo {
            tick,
            reason: CrashReason::RampFrontWallImpact,
            obstacle_id: None,
            toi: 0.5,
            player_pos: Vec3::new(next_x, prev_pos.y, next_z),
            normal: -Vec3::UNIT_Z,
        };
        world.player.alive = false;
        world.player.crash = Some(crash.clone());
        tick_events.push(TickEvent::Crash(crash));
        world.events.extend(tick_events.clone());
        return StepOutcome {
            tick,
            alive: false,
            coins_delta: 0,
            near_miss_delta: 0,
            min_obstacle_clearance: 0.0,
            state_hash: world.state_hash_hex(),
            events: tick_events,
        };
    }

    let mut next_y = pre_y;
    if next_y <= floor_y {
        next_y = floor_y;
        world.player.vel.y = 0.0;
        world.player.grounded = true;
        world.player.coyote_ticks_rem = world.config.coyote_ticks;
        if world.player.roll_ticks_rem > 0 {
            world.player.posture = Posture::Rolling;
        } else {
            world.player.posture = Posture::Standing;
        }
    } else {
        world.player.grounded = false;
        world.player.coyote_ticks_rem = world.player.coyote_ticks_rem.saturating_sub(1);
        world.player.posture = Posture::Airborne;
    }

    if world.player.grounded && world.player.roll_ticks_rem > 0 {
        world.player.roll_ticks_rem -= 1;
        if world.player.roll_ticks_rem == 0 {
            world.player.posture = Posture::Standing;
        }
    }

    world.player.pos = Vec3::new(next_x, next_y, next_z);
    world.player.distance_m = next_z;

    if next_y <= -1.2 {
        let crash = CrashInfo {
            tick,
            reason: CrashReason::DeckGapFall,
            obstacle_id: None,
            toi: 1.0,
            player_pos: world.player.pos,
            normal: Vec3::UNIT_Y,
        };
        world.player.alive = false;
        world.player.crash = Some(crash.clone());
        tick_events.push(TickEvent::Crash(crash));
        world.events.extend(tick_events.clone());
        return StepOutcome {
            tick,
            alive: false,
            coins_delta: 0,
            near_miss_delta: 0,
            min_obstacle_clearance: 0.0,
            state_hash: world.state_hash_hex(),
            events: tick_events,
        };
    }

    let c1 = world.player.capsule(&world.config);

    // 5. Advance moving obstacles and evaluate swept capsule-vs-AABB collisions.
    let mut min_clearance = f64::INFINITY;
    let mut hit_record: Option<CrashInfo> = None;

    for obs in &mut world.obstacles {
        if !obs.active {
            continue;
        }
        let b0 = obs.bounds;
        let b1 = obs.bounds_after(dt);
        obs.bounds = b1;

        // Fast broad-phase Z filter before full continuous swept test.
        let z_min = b0.min.z.min(b1.min.z) - 2.0;
        let z_max = b0.max.z.max(b1.max.z) + 2.0;
        if c1.base.z < z_min && c0.base.z < z_min {
            continue;
        }
        if c0.base.z > z_max && c1.base.z > z_max {
            continue;
        }

        let swept = swept_capsule_vs_aabb(c0, c1, b0, b1);
        min_clearance = min_clearance.min(swept.min_clearance);

        if swept.hit {
            let reason = if obs.kind == crate::entities::ObstacleKind::ForkDivider {
                CrashReason::ForkWallImpact
            } else {
                CrashReason::ObstacleImpact
            };
            let cand = CrashInfo {
                tick,
                reason,
                obstacle_id: Some(obs.id),
                toi: swept.toi,
                player_pos: c0.base.lerp(c1.base, swept.toi),
                normal: swept.normal,
            };
            let replace = match &hit_record {
                None => true,
                Some(prev) => cand.toi < prev.toi,
            };
            if replace {
                hit_record = Some(cand);
            }
        } else if swept.min_clearance <= world.config.near_miss_threshold
            && !world.player.near_missed_ids.contains(&obs.id)
        {
            world.player.near_missed_ids.push(obs.id);
            world.player.near_misses += 1;
            tick_events.push(TickEvent::NearMiss {
                tick,
                obstacle_id: obs.id,
                clearance_m: swept.min_clearance.max(0.0),
            });
        }
    }

    if let Some(crash) = hit_record {
        world.player.alive = false;
        world.player.pos = crash.player_pos;
        world.player.crash = Some(crash.clone());
        tick_events.push(TickEvent::Crash(crash));
        world.events.extend(tick_events.clone());
        return StepOutcome {
            tick,
            alive: false,
            coins_delta: 0,
            near_miss_delta: world.player.near_misses - near_misses_before,
            min_obstacle_clearance: 0.0,
            state_hash: world.state_hash_hex(),
            events: tick_events,
        };
    }

    // 6. Check swept Flux Token (coin) pickups using pickup radius.
    let pickup_cap0 = Capsule3::new(
        c0.base,
        world.config.coin_pickup_radius,
        c0.height + 0.15,
    );
    let pickup_cap1 = Capsule3::new(
        c1.base,
        world.config.coin_pickup_radius,
        c1.height + 0.15,
    );
    for coin in &mut world.coins {
        if coin.collected {
            continue;
        }
        if (coin.pos.z - c0.base.z).abs() > 3.5 && (coin.pos.z - c1.base.z).abs() > 3.5 {
            continue;
        }
        let coin_box = Aabb3::from_center_half_extents(
            coin.pos,
            Vec3::new(coin.radius, coin.radius, coin.radius),
        );
        if swept_capsule_vs_aabb(pickup_cap0, pickup_cap1, coin_box, coin_box).hit {
            coin.collected = true;
            world.player.coins_collected += 1;
            world.player.score_tokens += coin.value as u64;
            tick_events.push(TickEvent::CoinCollected {
                tick,
                coin_id: coin.id,
                value: coin.value,
                pos: coin.pos,
            });
        }
    }

    world.player.survival_ticks += 1;
    world.events.extend(tick_events.clone());

    StepOutcome {
        tick,
        alive: true,
        coins_delta: world.player.coins_collected - coins_before,
        near_miss_delta: world.player.near_misses - near_misses_before,
        min_obstacle_clearance: if min_clearance.is_finite() {
            min_clearance
        } else {
            99.0
        },
        state_hash: world.state_hash_hex(),
        events: tick_events,
    }
}

/// Maps lateral `x` coordinate to nearest discrete lane.
pub fn nearest_lane(x: f64) -> Lane {
    if x < -1.25 {
        Lane::LEFT
    } else if x > 1.25 {
        Lane::RIGHT
    } else {
        Lane::CENTER
    }
}

fn hex_encode(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut s = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        s.push(HEX[(b >> 4) as usize] as char);
        s.push(HEX[(b & 0x0f) as usize] as char);
    }
    s
}
