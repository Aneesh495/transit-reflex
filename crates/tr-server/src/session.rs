use std::collections::VecDeque;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_learned::{LearnedPolicyAgent, LearnedScorerNet};
use tr_math::Vec3;
use tr_obs::{render_pixel_frame, LatencyBuffer, PixelObsSummary, PixelVisionDecoder, StructuredObs};
use tr_planner::{
    compare_collect_vs_avoid, GreedyReflexBaseline, ObservationAgent, PixelFrameAgent,
    PlannerConfig, PlannerDecision, PolicyMode, RouteComparisonReport, SafeTimedPlanner,
};
use tr_replay::{ReplayBundle, ReplayCheckpointRef, SessionLifecycleCounters};
use tr_world::{
    step_world, Action, CoinOpportunityAudit, CollisionReviewBuffer, CrashInfo, DifficultyStratum,
    FluxCoin, Lane, Obstacle, OneWayFork, Posture, ReviewFrame, RunnerPose, SurfaceSegment,
    ThemeLightingProfile, ThemeVariant, TickEvent, WorldCheckpoint, WorldConfig, WorldState,
};

/// Live telemetry frame streamed at 60 Hz over WebSocket and `/api/state`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BroadcastFrame {
    pub tick: u64,
    pub real_elapsed_secs: f64,
    pub sim_duration_secs: f64,
    pub speed_ratio: f64,
    pub fps_measured: f64,
    pub seed: u64,
    pub stratum: DifficultyStratum,
    pub theme: ThemeVariant,
    pub lighting: ThemeLightingProfile,
    pub agent_enabled: bool,
    pub policy_mode: PolicyMode,
    pub paused: bool,
    pub alive: bool,
    pub crash: Option<CrashInfo>,
    pub player_pos: Vec3,
    pub player_vel: Vec3,
    pub current_lane: Lane,
    pub target_lane: Lane,
    pub posture: Posture,
    pub runner_pose: RunnerPose,
    pub distance_m: f64,
    pub coins_collected: u64,
    pub reachable_coin_opportunities: u64,
    pub collection_opportunity_fraction: f64,
    pub near_misses: u64,
    pub survival_ticks: u64,
    pub applied_action: Action,
    pub pending_actions: Vec<Action>,
    pub counters: SessionLifecycleCounters,
    pub decision: Option<PlannerDecision>,
    pub pixel_summary: Option<PixelObsSummary>,
    pub obstacles: Vec<Obstacle>,
    pub surfaces: Vec<SurfaceSegment>,
    pub forks: Vec<OneWayFork>,
    pub coins: Vec<FluxCoin>,
    pub state_hash: String,
}

/// Interactive command sent by the UI or automated browser harness.
#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "type")]
pub enum SessionCommand {
    #[serde(rename = "input")]
    Input { action: String },
    #[serde(rename = "toggle_agent")]
    ToggleAgent { enabled: Option<bool> },
    #[serde(rename = "set_policy")]
    SetPolicy { policy: String },
    #[serde(rename = "set_seed")]
    SetSeed {
        seed: u64,
        stratum: Option<String>,
        theme: Option<String>,
    },
    #[serde(rename = "pause")]
    Pause,
    #[serde(rename = "resume")]
    Resume,
    #[serde(rename = "restart")]
    Restart,
    #[serde(rename = "disconnect_notice")]
    DisconnectNotice,
}

/// Stateful live game & agent runtime serving both Arena (interactive) and Live (autonomous broadcast) modes.
pub struct LiveSession {
    pub config: WorldConfig,
    pub world: WorldState,
    pub generator: ChunkGenerator,
    pub latency: LatencyBuffer,
    pub agent_enabled: bool,
    pub policy_mode: PolicyMode,
    pub paused: bool,
    pub counters: SessionLifecycleCounters,
    pub review_buffer: CollisionReviewBuffer,
    pub trace_recorder: crate::session_recorder::SessionTraceRecorder,
    pub rate_limiter: crate::rate_limiter::CommandRateLimiter,
    pub last_applied_action: Action,
    pub last_decision: Option<PlannerDecision>,
    pub last_pixel_summary: Option<PixelObsSummary>,
    pub queued_human_actions: VecDeque<Action>,
    pub recorded_actions: Vec<u8>,
    pub recorded_checkpoints: Vec<ReplayCheckpointRef>,
    pub death_events: Vec<CrashInfo>,
    pub coin_events: Vec<(u64, u64, u32)>,
    pub near_miss_events: Vec<(u64, u64, f64)>,
    pub reachable_opportunities: u64,
    pub avoidable_coins: u64,
    pub last_chunk_audited: u64,
    pub wall_start_unix_ms: u64,
    pub session_start: Instant,
    pub last_tick_instant: Instant,
    pub fps_smoothed: f64,
    pub source_sha: String,

    planner_collect: SafeTimedPlanner,
    planner_avoid: SafeTimedPlanner,
    pixel_agent: PixelFrameAgent,
    pixel_preview_decoder: PixelVisionDecoder,
    learned_agent: LearnedPolicyAgent,
    greedy_agent: GreedyReflexBaseline,
}

impl LiveSession {
    /// Initializes a new live session.
    pub fn new(
        seed: u64,
        stratum: DifficultyStratum,
        theme: ThemeVariant,
        agent_enabled: bool,
        policy_mode: PolicyMode,
        source_sha: impl Into<String>,
    ) -> Self {
        let config = WorldConfig::default();
        let generator = ChunkGenerator::new(seed, stratum, config.clone());
        let mut world = WorldState::new(seed, stratum, theme, config.clone());
        generator.ensure_horizon(&mut world);
        let now = Instant::now();
        let unix_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0);

        let mut sess = Self {
            config: config.clone(),
            world,
            generator,
            latency: LatencyBuffer::new(config.control_latency_ticks),
            agent_enabled,
            policy_mode,
            paused: false,
            counters: SessionLifecycleCounters::default(),
            review_buffer: CollisionReviewBuffer::new(180),
            trace_recorder: crate::session_recorder::SessionTraceRecorder::new(1800),
            rate_limiter: crate::rate_limiter::CommandRateLimiter::default(),
            last_applied_action: Action::None,
            last_decision: None,
            last_pixel_summary: None,
            queued_human_actions: VecDeque::with_capacity(8),
            recorded_actions: Vec::new(),
            recorded_checkpoints: Vec::new(),
            death_events: Vec::new(),
            coin_events: Vec::new(),
            near_miss_events: Vec::new(),
            reachable_opportunities: 0,
            avoidable_coins: 0,
            last_chunk_audited: 0,
            wall_start_unix_ms: unix_ms,
            session_start: now,
            last_tick_instant: now,
            fps_smoothed: 60.0,
            source_sha: source_sha.into(),
            planner_collect: SafeTimedPlanner::new(PlannerConfig::survive_collect()),
            planner_avoid: SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins()),
            pixel_agent: PixelFrameAgent::default(),
            pixel_preview_decoder: PixelVisionDecoder::default(),
            learned_agent: LearnedPolicyAgent::new(LearnedScorerNet::init(42)),
            greedy_agent: GreedyReflexBaseline,
        };
        sess.audit_new_chunks();
        sess
    }

    fn audit_new_chunks(&mut self) {
        while self.last_chunk_audited < self.world.next_chunk_index {
            let idx = self.last_chunk_audited;
            let ch = self
                .generator
                .next_certified_chunk(idx, (idx as f64) * self.config.chunk_length_m);
            let a = CoinOpportunityAudit::audit_coins(&ch.coins, &ch.obstacles);
            self.reachable_opportunities += a.safely_reachable_coins;
            self.avoidable_coins += a.avoidable_coins;
            self.last_chunk_audited += 1;
        }
    }

    /// Processes a command from the UI or REST/WS endpoint.
    pub fn apply_command(&mut self, cmd: SessionCommand) -> Result<(), String> {
        self.trace_recorder.record_command(
            self.world.clock.tick,
            self.wall_start_unix_ms,
            format!("{:?}", cmd),
        );
        match cmd {
            SessionCommand::Input { action } => {
                let parsed = match action.as_str() {
                    "none" => Action::None,
                    "lane-left" | "left" => Action::LaneLeft,
                    "lane-right" | "right" => Action::LaneRight,
                    "jump" => Action::Jump,
                    "roll" => Action::Roll,
                    other => return Err(format!("unknown action: {}", other)),
                };
                if self.queued_human_actions.len() < 8 {
                    self.queued_human_actions.push_back(parsed);
                }
            }
            SessionCommand::ToggleAgent { enabled } => {
                self.agent_enabled = enabled.unwrap_or(!self.agent_enabled);
            }
            SessionCommand::SetPolicy { policy } => {
                let mode = PolicyMode::from_str_name(&policy)
                    .ok_or_else(|| format!("unknown policy mode: {}", policy))?;
                if !mode.is_scoring_eligible() {
                    return Err("privileged-oracle cannot be used as interactive scoring agent".into());
                }
                self.policy_mode = mode;
            }
            SessionCommand::SetSeed {
                seed,
                stratum,
                theme,
            } => {
                let st = match stratum.as_deref() {
                    Some("calm") => DifficultyStratum::Calm,
                    Some("standard") => DifficultyStratum::Standard,
                    Some("adversarial") => DifficultyStratum::Adversarial,
                    Some("dual-feasible") => DifficultyStratum::DualFeasible,
                    None => self.world.stratum,
                    Some(other) => return Err(format!("unknown stratum: {}", other)),
                };
                let th = match theme.as_deref() {
                    Some("magrail-sector9") => ThemeVariant::MagRailSector9,
                    Some("copper-viaduct") => ThemeVariant::CopperViaduct,
                    Some("frost-conduit") => ThemeVariant::FrostConduit,
                    Some("amber-yard") => ThemeVariant::AmberYard,
                    None => self.world.theme,
                    Some(other) => return Err(format!("unknown theme: {}", other)),
                };
                self.reset_run(seed, st, th);
            }
            SessionCommand::Pause => {
                if !self.paused {
                    self.paused = true;
                    self.counters.pauses += 1;
                }
            }
            SessionCommand::Resume => {
                if self.paused {
                    self.paused = false;
                    self.counters.resumes += 1;
                    self.last_tick_instant = Instant::now();
                }
            }
            SessionCommand::Restart => {
                self.reset_run(self.world.seed, self.world.stratum, self.world.theme);
            }
            SessionCommand::DisconnectNotice => {
                self.counters.disconnects += 1;
            }
        }
        Ok(())
    }

    fn reset_run(&mut self, seed: u64, stratum: DifficultyStratum, theme: ThemeVariant) {
        self.counters.restarts += 1;
        self.generator = ChunkGenerator::new(seed, stratum, self.config.clone());
        self.world = WorldState::new(seed, stratum, theme, self.config.clone());
        self.generator.ensure_horizon(&mut self.world);
        self.latency = LatencyBuffer::new(self.config.control_latency_ticks);
        self.queued_human_actions.clear();
        self.review_buffer.clear();
        self.trace_recorder.clear();
        self.recorded_actions.clear();
        self.recorded_checkpoints.clear();
        self.death_events.clear();
        self.coin_events.clear();
        self.near_miss_events.clear();
        self.reachable_opportunities = 0;
        self.avoidable_coins = 0;
        self.last_chunk_audited = 0;
        self.paused = false;
        self.last_applied_action = Action::None;
        self.last_decision = None;
        self.audit_new_chunks();
    }

    /// Advances the live simulation by one fixed step when unpaused and alive.
    pub fn step_tick(&mut self) {
        let now = Instant::now();
        let dt_wall = now.duration_since(self.last_tick_instant).as_secs_f64();
        self.last_tick_instant = now;
        if dt_wall > 1e-4 && dt_wall < 0.5 {
            let inst_fps = 1.0 / dt_wall;
            self.fps_smoothed = self.fps_smoothed * 0.9 + inst_fps * 0.1;
        }

        if self.paused || !self.world.player.alive {
            return;
        }

        self.generator.ensure_horizon(&mut self.world);
        self.audit_new_chunks();

        let (selected_action, decision, pix_summary) = if self.agent_enabled {
            if self.policy_mode == PolicyMode::PixelPlanner {
                let frame = render_pixel_frame(&self.world);
                let dec = self.pixel_agent.decide_from_pixels(
                    &frame,
                    self.world.player.pos,
                    self.world.player.vel,
                    self.world.player.current_lane,
                    self.world.player.target_lane,
                    self.world.player.switch_start_x,
                    self.world.player.lane_transition_ticks_rem,
                    self.world.player.posture,
                    self.world.player.roll_ticks_rem,
                    self.world.player.grounded,
                    self.world.player.coyote_ticks_rem,
                    self.latency.pending(),
                    &self.config,
                );
                let sum = self.pixel_preview_decoder.decode(&frame, self.config.dt_secs);
                (dec.action, Some(dec), Some(sum))
            } else {
                let obs = StructuredObs::extract(&self.world, self.latency.pending())
                    .expect("world state finite");
                let dec = match self.policy_mode {
                    PolicyMode::SurviveAvoidCoins => self.planner_avoid.decide(&obs, &self.config),
                    PolicyMode::GreedyReflex => self.greedy_agent.decide(&obs, &self.config),
                    PolicyMode::LearnedScorer => self.learned_agent.decide(&obs, &self.config),
                    _ => self.planner_collect.decide(&obs, &self.config),
                };
                (dec.action, Some(dec), None)
            }
        } else {
            let act = self.queued_human_actions.pop_front().unwrap_or(Action::None);
            (act, None, None)
        };

        self.recorded_actions.push(selected_action.to_u8());
        let applied = self.latency.push_and_pop(selected_action);
        self.last_applied_action = applied;
        self.last_decision = decision;
        self.last_pixel_summary = pix_summary;

        let out = step_world(&mut self.world, applied);
        self.rate_limiter.advance_ticks(1);
        self.review_buffer.push_step(&self.world, applied, &out);
        let wall_secs = self.session_start.elapsed().as_secs_f64();
        self.trace_recorder.record_step(
            &self.world,
            wall_secs,
            applied,
            out.min_obstacle_clearance,
            out.state_hash.clone(),
        );

        for ev in &out.events {
            match ev {
                TickEvent::CoinCollected {
                    tick,
                    coin_id,
                    value,
                    ..
                } => {
                    self.coin_events.push((*tick, *coin_id, *value));
                }
                TickEvent::NearMiss {
                    tick,
                    obstacle_id,
                    clearance_m,
                } => {
                    self.near_miss_events.push((*tick, *obstacle_id, *clearance_m));
                }
                TickEvent::Crash(info) => {
                    self.counters.deaths += 1;
                    self.death_events.push(info.clone());
                }
                TickEvent::ForkTransitionBlocked { .. } => {}
            }
        }

        if out.tick % 120 == 0 {
            self.recorded_checkpoints.push(ReplayCheckpointRef {
                tick: out.tick,
                state_hash: out.state_hash,
                distance_m: self.world.player.distance_m,
            });
        }

        self.world.prune_behind();
    }

    /// Exports an atomic verified checkpoint for exact next-tick resume.
    pub fn export_checkpoint(&self) -> Result<WorldCheckpoint, String> {
        WorldCheckpoint::capture(&self.world, self.source_sha.clone())
    }

    /// Restores session from a verified `WorldCheckpoint` at its exact `next_tick`.
    pub fn restore_checkpoint(&mut self, cp: WorldCheckpoint) -> Result<(), String> {
        cp.verify_integrity()?;
        self.world = cp.world;
        self.generator = ChunkGenerator::new(
            self.world.seed,
            self.world.stratum,
            self.world.config.clone(),
        );
        self.config = self.world.config.clone();
        self.latency = LatencyBuffer::new(self.config.control_latency_ticks);
        self.queued_human_actions.clear();
        self.counters.restores += 1;
        self.paused = false;
        Ok(())
    }

    /// Exports a sealed `ReplayBundle` representing the current session run.
    pub fn export_replay_bundle(&self) -> ReplayBundle {
        let now_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(self.wall_start_unix_ms);
        let wall_secs = self.session_start.elapsed().as_secs_f64().max(1e-3);
        let sim_secs = self.world.clock.elapsed_secs();
        let mut b = ReplayBundle {
            format_version: 1,
            run_id: format!("live-seed-{}", self.world.seed),
            source_sha: self.source_sha.clone(),
            seed: self.world.seed,
            stratum: self.world.stratum,
            theme: self.world.theme,
            policy_mode: self.policy_mode,
            config: self.config.clone(),
            wall_start_unix_ms: self.wall_start_unix_ms,
            wall_end_unix_ms: now_ms.max(self.wall_start_unix_ms),
            wall_elapsed_secs: wall_secs,
            sim_duration_secs: sim_secs,
            speed_ratio: sim_secs / wall_secs,
            total_ticks: self.recorded_actions.len() as u64,
            resets_count: self.counters.restarts,
            pause_count: self.counters.pauses,
            resume_count: self.counters.resumes,
            disconnect_count: self.counters.disconnects,
            restart_count: self.counters.restarts,
            restore_count: self.counters.restores,
            segmented_run: self.counters.restores > 0 || self.counters.pauses > 0,
            segment_index: self.counters.restores,
            deaths_count: self.death_events.len() as u64,
            coins_collected: self.coin_events.len() as u64,
            reachable_coin_opportunities: self.reachable_opportunities.max(self.coin_events.len() as u64),
            collection_opportunity_fraction: CoinOpportunityAudit::collection_fraction(
                self.coin_events.len() as u64,
                self.reachable_opportunities.max(self.coin_events.len() as u64),
            ),
            avoidable_coins_on_route: self.avoidable_coins,
            near_misses: self.near_miss_events.len() as u64,
            actions: self.recorded_actions.clone(),
            checkpoints: self.recorded_checkpoints.clone(),
            death_events: self.death_events.clone(),
            coin_events: self.coin_events.clone(),
            near_miss_events: self.near_miss_events.clone(),
            final_state_hash: self.world.state_hash_hex(),
            bundle_sha256: String::new(),
        };
        b.seal();
        b
    }

    /// Snapshots current state as a `BroadcastFrame` for WebGL2 rendering & HUD telemetry.
    pub fn snapshot(&self) -> BroadcastFrame {
        let wall_secs = self.session_start.elapsed().as_secs_f64();
        let sim_secs = self.world.clock.elapsed_secs();
        let z_min = self.world.player.pos.z - 8.0;
        let z_max = self.world.player.pos.z + 95.0;

        BroadcastFrame {
            tick: self.world.clock.tick,
            real_elapsed_secs: wall_secs,
            sim_duration_secs: sim_secs,
            speed_ratio: if wall_secs > 1e-4 { sim_secs / wall_secs } else { 1.0 },
            fps_measured: self.fps_smoothed,
            seed: self.world.seed,
            stratum: self.world.stratum,
            theme: self.world.theme,
            lighting: ThemeLightingProfile::for_theme(self.world.theme),
            agent_enabled: self.agent_enabled,
            policy_mode: self.policy_mode,
            paused: self.paused,
            alive: self.world.player.alive,
            crash: self.world.player.crash.clone(),
            player_pos: self.world.player.pos,
            player_vel: self.world.player.vel,
            current_lane: self.world.player.current_lane,
            target_lane: self.world.player.target_lane,
            posture: self.world.player.posture,
            runner_pose: RunnerPose::from_player(&self.world.player),
            distance_m: self.world.player.distance_m,
            coins_collected: self.world.player.coins_collected,
            reachable_coin_opportunities: self.reachable_opportunities,
            collection_opportunity_fraction: CoinOpportunityAudit::collection_fraction(
                self.world.player.coins_collected,
                self.reachable_opportunities.max(self.world.player.coins_collected),
            ),
            near_misses: self.world.player.near_misses,
            survival_ticks: self.world.player.survival_ticks,
            applied_action: self.last_applied_action,
            pending_actions: self.latency.pending(),
            counters: self.counters.clone(),
            decision: self.last_decision.clone(),
            pixel_summary: self.last_pixel_summary.clone(),
            obstacles: self
                .world
                .obstacles
                .iter()
                .filter(|o| o.active && o.bounds.max.z >= z_min && o.bounds.min.z <= z_max)
                .cloned()
                .collect(),
            surfaces: self
                .world
                .surfaces
                .iter()
                .filter(|s| s.z_end >= z_min && s.z_start <= z_max)
                .cloned()
                .collect(),
            forks: self
                .world
                .forks
                .iter()
                .filter(|f| f.z_end >= z_min && f.z_start <= z_max)
                .cloned()
                .collect(),
            coins: self
                .world
                .coins
                .iter()
                .filter(|c| !c.collected && c.pos.z >= z_min && c.pos.z <= z_max)
                .cloned()
                .collect(),
            state_hash: self.world.state_hash_hex(),
        }
    }

    /// Returns buffered pre-crash/near-miss review frames.
    pub fn review_frames(&self) -> Vec<ReviewFrame> {
        self.review_buffer.frames()
    }

    /// Runs side-by-side Collect vs Avoid comparison for the requested seed.
    pub fn run_route_comparison(&self, seed: u64, stratum: DifficultyStratum, chunks: u64) -> RouteComparisonReport {
        compare_collect_vs_avoid(seed, stratum, chunks.clamp(1, 20), &self.config)
    }
}
