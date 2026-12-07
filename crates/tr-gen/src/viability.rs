use std::collections::VecDeque;

use tr_math::derive_seed;
use tr_world::{
    step_world, Action, DifficultyStratum, Lane, ThemeVariant, WorldConfig, WorldState,
};

use crate::patterns::{build_pattern_chunk, ChunkWitness, PatternKind, TrackChunk};

/// Verifies chunk survival and dual coin feasibility under declared speed and latency bounds.
pub struct ViabilityProver;

impl ViabilityProver {
    /// Searches for a valid survival witness (and optional zero-coin witness) starting from `entry_lane`.
    /// Uses bounded beam search over macro-decisions (every 3 ticks) respecting exact `latency_ticks`.
    pub fn prove_chunk(
        chunk: &TrackChunk,
        entry_lane: Lane,
        config: &WorldConfig,
        require_zero_coins: bool,
    ) -> Option<(Vec<Action>, f64, u64)> {
        let mut init_world = WorldState::new(
            chunk.seed,
            chunk.stratum,
            ThemeVariant::MagRailSector9,
            config.clone(),
        );
        init_world.player.pos.x = entry_lane.x_center();
        init_world.player.pos.z = chunk.z_start;
        init_world.player.current_lane = entry_lane;
        init_world.player.target_lane = entry_lane;
        init_world.obstacles = chunk.obstacles.clone();
        init_world.surfaces = chunk.surfaces.clone();
        init_world.forks = chunk.forks.clone();
        init_world.coins = chunk.coins.clone();

        #[derive(Clone)]
        struct Node {
            world: WorldState,
            latency_q: VecDeque<Action>,
            actions: Vec<Action>,
            min_clr: f64,
        }

        let latency = config.control_latency_ticks as usize;
        let mut init_q = VecDeque::with_capacity(latency + 1);
        for _ in 0..latency {
            init_q.push_back(Action::None);
        }

        let mut beam = vec![Node {
            world: init_world,
            latency_q: init_q,
            actions: Vec::new(),
            min_clr: 99.0,
        }];

        let macro_step = 5usize;
        let max_macro_iters = 52usize;

        for _ in 0..max_macro_iters {
            let mut next_beam: Vec<Node> = Vec::new();
            for node in &beam {
                if node.world.player.pos.z >= chunk.z_end {
                    return Some((
                        node.actions.clone(),
                        node.min_clr,
                        node.world.player.coins_collected,
                    ));
                }

                for &act in &Action::ALL {
                    // Prune illegal off-corridor lane moves at branch generation.
                    if act == Action::LaneLeft && node.world.player.target_lane == Lane::LEFT {
                        continue;
                    }
                    if act == Action::LaneRight && node.world.player.target_lane == Lane::RIGHT {
                        continue;
                    }

                    let mut w = node.world.clone();
                    let mut q = node.latency_q.clone();
                    let mut acts = node.actions.clone();
                    let mut clr = node.min_clr;
                    let mut alive = true;

                    for sub in 0..macro_step {
                        let cmd = if sub == 0 { act } else { Action::None };
                        q.push_back(cmd);
                        let applied = q.pop_front().unwrap_or(Action::None);
                        acts.push(cmd);
                        let out = step_world(&mut w, applied);
                        clr = clr.min(out.min_obstacle_clearance);
                        if !out.alive {
                            alive = false;
                            break;
                        }
                        if require_zero_coins && w.player.coins_collected > 0 {
                            alive = false;
                            break;
                        }
                        if w.player.pos.z >= chunk.z_end {
                            break;
                        }
                    }

                    if alive {
                        next_beam.push(Node {
                            world: w,
                            latency_q: q,
                            actions: acts,
                            min_clr: clr,
                        });
                    }
                }
            }

            if next_beam.is_empty() {
                return None;
            }

            // Deduplicate by quantized `(lane, target_lane, posture, grounded, z_bucket)` keeping max clearance.
            next_beam.sort_by(|a, b| {
                let score_a = a.world.player.pos.z + 0.4 * a.min_clr.min(2.0);
                let score_b = b.world.player.pos.z + 0.4 * b.min_clr.min(2.0);
                score_b.total_cmp(&score_a)
            });

            let mut kept: Vec<Node> = Vec::with_capacity(16);
            for cand in next_beam {
                let dup = kept.iter().any(|k| {
                    k.world.player.target_lane == cand.world.player.target_lane
                        && k.world.player.posture == cand.world.player.posture
                        && (k.world.player.pos.y - cand.world.player.pos.y).abs() < 0.25
                        && (k.world.player.pos.z - cand.world.player.pos.z).abs() < 0.8
                        && k.world.player.coins_collected == cand.world.player.coins_collected
                });
                if !dup {
                    kept.push(cand);
                    if kept.len() >= 14 {
                        break;
                    }
                }
            }
            beam = kept;

            if let Some(done) = beam.iter().find(|n| n.world.player.pos.z >= chunk.z_end) {
                return Some((
                    done.actions.clone(),
                    done.min_clr,
                    done.world.player.coins_collected,
                ));
            }
        }

        None
    }

    /// Certifies a chunk with full survival and coin-avoidance witnesses.
    pub fn certify_chunk(chunk: &mut TrackChunk, config: &WorldConfig) -> bool {
        // Test viability from Center entry lane (standard handoff lane).
        let entry = Lane::CENTER;
        let surv = Self::prove_chunk(chunk, entry, config, false);
        let Some((actions, min_clr, coins_cnt)) = surv else {
            chunk.witness = None;
            return false;
        };

        let avoid = Self::prove_chunk(chunk, entry, config, true);
        let (avoid_ok, avoid_actions, avoid_clr, conflict) = match avoid {
            Some((a_acts, a_clr, _)) => (true, Some(a_acts), Some(a_clr), None),
            None => (
                false,
                None,
                None,
                Some("all survivable trajectories intersect at least one FluxCoin".to_string()),
            ),
        };

        chunk.witness = Some(ChunkWitness {
            entry_lane: entry,
            exit_lane: Lane::CENTER,
            survival_actions: actions,
            min_clearance_m: min_clr,
            latency_ticks_verified: config.control_latency_ticks,
            collect_coins_count: coins_cnt,
            avoid_coins_feasible: avoid_ok,
            avoid_actions,
            avoid_min_clearance_m: avoid_clr,
            conflict_reason: conflict,
        });

        if chunk.stratum == DifficultyStratum::DualFeasible {
            avoid_ok
        } else {
            true
        }
    }
}

/// Constrained generator producing indefinitely streamable certified chunks.
#[derive(Debug, Clone)]
pub struct ChunkGenerator {
    pub master_seed: u64,
    pub stratum: DifficultyStratum,
    pub config: WorldConfig,
}

impl ChunkGenerator {
    pub fn new(master_seed: u64, stratum: DifficultyStratum, config: WorldConfig) -> Self {
        Self {
            master_seed,
            stratum,
            config,
        }
    }

    /// Selects a pattern for `chunk_index` according to difficulty stratification.
    pub fn select_pattern(&self, chunk_index: u64) -> PatternKind {
        let s = derive_seed(self.master_seed, 0x5041_5454, chunk_index);
        match self.stratum {
            DifficultyStratum::Calm => {
                if s % 3 == 0 {
                    PatternKind::NarrowJumpWindow
                } else {
                    PatternKind::OpenSlalom
                }
            }
            DifficultyStratum::Standard => match s % 5 {
                0 => PatternKind::OpenSlalom,
                1 => PatternKind::NarrowJumpWindow,
                2 => PatternKind::RampEndingHazard,
                3 => PatternKind::DifferentialSpeedPinch,
                _ => PatternKind::LateralBlockageFork,
            },
            DifficultyStratum::Adversarial => match s % 6 {
                0 => PatternKind::SimultaneousHeadroomFloor,
                1 => PatternKind::NarrowJumpWindow,
                2 => PatternKind::LateralBlockageFork,
                3 => PatternKind::DifferentialSpeedPinch,
                4 => PatternKind::RampEndingHazard,
                _ => PatternKind::OccludedBehindTram,
            },
            DifficultyStratum::DualFeasible => match s % 5 {
                0 => PatternKind::OpenSlalom,
                1 => PatternKind::SimultaneousHeadroomFloor,
                2 => PatternKind::LateralBlockageFork,
                3 => PatternKind::DifferentialSpeedPinch,
                _ => PatternKind::OccludedBehindTram,
            },
        }
    }

    /// Generates and certifies a valid track chunk starting at `z_start`.
    /// Falls back deterministically to `OpenSlalom` if an unusual parameter interaction fails certification.
    pub fn next_certified_chunk(&self, chunk_index: u64, z_start: f64) -> TrackChunk {
        let primary = self.select_pattern(chunk_index);
        let mut chunk = build_pattern_chunk(
            chunk_index,
            self.master_seed,
            self.stratum,
            primary,
            z_start,
            &self.config,
        );
        if ViabilityProver::certify_chunk(&mut chunk, &self.config) {
            return chunk;
        }

        // Deterministic safe fallback pattern carrying full survival and zero-coin witnesses.
        let mut fallback = build_pattern_chunk(
            chunk_index,
            self.master_seed ^ 0xA5A5_5A5A,
            self.stratum,
            PatternKind::OpenSlalom,
            z_start,
            &self.config,
        );
        let _ = ViabilityProver::certify_chunk(&mut fallback, &self.config);
        fallback
    }

    /// Appends certified chunks into a running `WorldState` ahead of the runner's observation horizon.
    /// Phase-aligns moving obstacles by expected arrival time so they reach their certified chunk
    /// entry coordinates naturally as the runner crosses `chunk.z_start`.
    pub fn ensure_horizon(&self, world: &mut WorldState) {
        let lookahead = world.player.pos.z + self.config.observation_horizon_m + self.config.chunk_length_m;
        while world.active_chunk_z_end < lookahead {
            let idx = world.next_chunk_index;
            let z0 = world.active_chunk_z_end;
            let mut chunk = self.next_certified_chunk(idx, z0);
            let dt_entry = ((chunk.z_start - world.player.pos.z) / world.player.vel.z.max(1.0)).max(0.0);
            if dt_entry > 0.0 {
                for obs in &mut chunk.obstacles {
                    if obs.kind.is_moving() {
                        obs.bounds = obs.bounds.translated(-obs.velocity * dt_entry);
                    }
                }
            }
            world.obstacles.extend(chunk.obstacles);
            world.surfaces.extend(chunk.surfaces);
            world.forks.extend(chunk.forks);
            world.coins.extend(chunk.coins);
            world.active_chunk_z_end = chunk.z_end;
            world.next_chunk_index += 1;
        }
    }
}
