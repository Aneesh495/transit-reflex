use serde::{Deserialize, Serialize};
use tr_math::{derive_seed, Aabb3, SplitMix64, Vec3};
use tr_world::{
    CoinPlacementKind, DifficultyStratum, FluxCoin, Lane, Obstacle, ObstacleKind, OneWayFork,
    SurfaceKind, SurfaceSegment, WorldConfig,
};

use crate::patterns::{PatternKind, TrackChunk};
use crate::viability::ViabilityProver;

/// Composite multi-constraint adversarial scenario family beyond basic single-pattern chunks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CompositeScenarioKind {
    DoubleTramWeave,
    SplitRampOverpass,
    ForkForcedJumpRoll,
    VerticalDronePincer,
    BlindRampExit,
    CoinBaitGauntlet,
    OpposingSpeedStagger,
    DualElevatedBridge,
}

impl CompositeScenarioKind {
    pub const ALL: [Self; 8] = [
        Self::DoubleTramWeave,
        Self::SplitRampOverpass,
        Self::ForkForcedJumpRoll,
        Self::VerticalDronePincer,
        Self::BlindRampExit,
        Self::CoinBaitGauntlet,
        Self::OpposingSpeedStagger,
        Self::DualElevatedBridge,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::DoubleTramWeave => "double-tram-weave",
            Self::SplitRampOverpass => "split-ramp-overpass",
            Self::ForkForcedJumpRoll => "fork-forced-jump-roll",
            Self::VerticalDronePincer => "vertical-drone-pincer",
            Self::BlindRampExit => "blind-ramp-exit",
            Self::CoinBaitGauntlet => "coin-bait-gauntlet",
            Self::OpposingSpeedStagger => "opposing-speed-stagger",
            Self::DualElevatedBridge => "dual-elevated-bridge",
        }
    }
}

/// Certification result for one composite adversarial scenario.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CompositeScenarioAudit {
    pub scenario: CompositeScenarioKind,
    pub seed: u64,
    pub survival_certified: bool,
    pub avoid_coins_feasible: bool,
    pub min_survival_clearance_m: f64,
    pub collect_coins: u64,
    pub conflict_reason: Option<String>,
}

/// Summary report across all 8 composite scenarios.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CompositeSuiteReport {
    pub master_seed: u64,
    pub scenarios: Vec<CompositeScenarioAudit>,
    pub certified_count: usize,
    pub dual_feasible_count: usize,
}

fn lane_perm(rng: &mut SplitMix64, idx: usize) -> Lane {
    let shift = (rng.next_u64() % 3) as usize;
    Lane::ALL[(idx + shift) % 3]
}

fn hurdle(id: u64, lane: Lane, z: f64, tag: u16) -> Obstacle {
    Obstacle {
        id,
        kind: ObstacleKind::LowHurdle,
        lane,
        bounds: Aabb3::new(
            Vec3::new(lane.x_center() - 0.9, 0.0, z),
            Vec3::new(lane.x_center() + 0.9, 1.02, z + 0.65),
        ),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: tag,
    }
}

fn gantry(id: u64, lane: Lane, z: f64, tag: u16) -> Obstacle {
    Obstacle {
        id,
        kind: ObstacleKind::HighGantry,
        lane,
        bounds: Aabb3::new(
            Vec3::new(lane.x_center() - 1.0, 0.96, z),
            Vec3::new(lane.x_center() + 1.0, 3.20, z + 0.85),
        ),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: tag,
    }
}

fn pillar(id: u64, lane: Lane, z: f64, len_z: f64, tag: u16) -> Obstacle {
    Obstacle {
        id,
        kind: ObstacleKind::FullPillar,
        lane,
        bounds: Aabb3::new(
            Vec3::new(lane.x_center() - 0.95, 0.0, z),
            Vec3::new(lane.x_center() + 0.95, 3.25, z + len_z),
        ),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: tag,
    }
}

fn coin(id: u64, lane: Lane, z: f64, y: f64, kind: CoinPlacementKind) -> FluxCoin {
    FluxCoin {
        id,
        lane,
        pos: Vec3::new(lane.x_center(), y, z),
        radius: 0.34,
        value: 10,
        collected: false,
        placement: kind,
    }
}

/// Builds a rich multi-hazard chunk for `scenario` compatible with the full viability prover.
pub fn build_composite_scenario(
    chunk_index: u64,
    master_seed: u64,
    scenario: CompositeScenarioKind,
    z_start: f64,
    config: &WorldConfig,
) -> TrackChunk {
    let chunk_seed = derive_seed(master_seed, 0x434D_5053, chunk_index ^ (scenario as u64));
    let mut rng = SplitMix64::new(chunk_seed);
    let z_end = z_start + config.chunk_length_m;
    let id_base = (chunk_index + 10) * 1000 + (scenario as u64) * 40;

    let mut obstacles = Vec::new();
    let mut surfaces = Vec::new();
    let mut forks = Vec::new();
    let mut coins = Vec::new();

    match scenario {
        CompositeScenarioKind::DoubleTramWeave => {
            let l0 = lane_perm(&mut rng, 0);
            let l1 = lane_perm(&mut rng, 1);
            let l2 = lane_perm(&mut rng, 2);
            obstacles.push(Obstacle {
                id: id_base + 1,
                kind: ObstacleKind::ExpressTram,
                lane: l0,
                bounds: Aabb3::new(
                    Vec3::new(l0.x_center() - 0.95, 0.0, z_start + 16.0),
                    Vec3::new(l0.x_center() + 0.95, 2.40, z_start + 26.0),
                ),
                velocity: Vec3::new(0.0, 0.0, -9.0),
                active: true,
                pattern_tag: 101,
            });
            obstacles.push(Obstacle {
                id: id_base + 2,
                kind: ObstacleKind::FreightCar,
                lane: l1,
                bounds: Aabb3::new(
                    Vec3::new(l1.x_center() - 0.95, 0.0, z_start + 24.0),
                    Vec3::new(l1.x_center() + 0.95, 2.20, z_start + 33.0),
                ),
                velocity: Vec3::new(0.0, 0.0, -7.0),
                active: true,
                pattern_tag: 101,
            });
            obstacles.push(hurdle(id_base + 3, l2, z_start + 36.0, 101));
            obstacles.push(gantry(id_base + 4, l1, z_start + 41.0, 101));
            coins.push(coin(id_base + 20, l2, z_start + 36.3, 1.55, CoinPlacementKind::OptionalSafe));
            coins.push(coin(id_base + 21, l1, z_start + 41.3, 0.45, CoinPlacementKind::RiskReward));
        }

        CompositeScenarioKind::SplitRampOverpass => {
            surfaces.push(SurfaceSegment {
                id: id_base + 1,
                lane: Lane::LEFT,
                kind: SurfaceKind::Ramp,
                z_start: z_start + 10.0,
                z_end: z_start + 20.0,
                y_start: 0.0,
                y_end: 2.30,
                gap_floor_y: 0.0,
            });
            surfaces.push(SurfaceSegment {
                id: id_base + 2,
                lane: Lane::LEFT,
                kind: SurfaceKind::ElevatedDeck,
                z_start: z_start + 20.0,
                z_end: z_start + 35.0,
                y_start: 2.30,
                y_end: 2.30,
                gap_floor_y: 0.0,
            });
            surfaces.push(SurfaceSegment {
                id: id_base + 3,
                lane: Lane::RIGHT,
                kind: SurfaceKind::DeckGap,
                z_start: z_start + 22.0,
                z_end: z_start + 29.0,
                y_start: 0.0,
                y_end: 0.0,
                gap_floor_y: -4.0,
            });
            obstacles.push(pillar(id_base + 4, Lane::CENTER, z_start + 14.0, 12.0, 102));
            obstacles.push(gantry(id_base + 5, Lane::RIGHT, z_start + 36.0, 102));
            coins.push(coin(id_base + 20, Lane::LEFT, z_start + 27.0, 2.85, CoinPlacementKind::OptionalSafe));
            coins.push(coin(id_base + 21, Lane::CENTER, z_start + 38.0, 0.70, CoinPlacementKind::OptionalSafe));
        }

        CompositeScenarioKind::ForkForcedJumpRoll => {
            forks.push(OneWayFork {
                id: id_base + 1,
                z_start: z_start + 11.0,
                z_end: z_start + 33.0,
                seam: 1,
                allowed_dir: -1,
            });
            obstacles.push(pillar(id_base + 2, Lane::RIGHT, z_start + 16.0, 10.0, 103));
            obstacles.push(hurdle(id_base + 3, Lane::CENTER, z_start + 18.0, 103));
            obstacles.push(gantry(id_base + 4, Lane::CENTER, z_start + 29.0, 103));
            obstacles.push(pillar(id_base + 5, Lane::LEFT, z_start + 28.0, 5.0, 103));
            coins.push(coin(id_base + 20, Lane::CENTER, z_start + 18.3, 1.55, CoinPlacementKind::RiskReward));
            coins.push(coin(id_base + 21, Lane::LEFT, z_start + 19.0, 0.70, CoinPlacementKind::OptionalSafe));
        }

        CompositeScenarioKind::VerticalDronePincer => {
            let l_main = Lane::CENTER;
            obstacles.push(hurdle(id_base + 1, l_main, z_start + 15.0, 104));
            obstacles.push(Obstacle {
                id: id_base + 2,
                kind: ObstacleKind::SweepDrone,
                lane: Lane::LEFT,
                bounds: Aabb3::new(
                    Vec3::new(Lane::LEFT.x_center() - 0.75, 0.85, z_start + 34.0),
                    Vec3::new(Lane::LEFT.x_center() + 0.75, 1.85, z_start + 36.2),
                ),
                velocity: Vec3::new(0.0, 0.0, -14.0),
                active: true,
                pattern_tag: 104,
            });
            obstacles.push(Obstacle {
                id: id_base + 3,
                kind: ObstacleKind::SweepDrone,
                lane: Lane::RIGHT,
                bounds: Aabb3::new(
                    Vec3::new(Lane::RIGHT.x_center() - 0.75, 0.85, z_start + 40.0),
                    Vec3::new(Lane::RIGHT.x_center() + 0.75, 1.85, z_start + 42.2),
                ),
                velocity: Vec3::new(0.0, 0.0, -18.0),
                active: true,
                pattern_tag: 104,
            });
            obstacles.push(gantry(id_base + 4, l_main, z_start + 35.0, 104));
            coins.push(coin(id_base + 20, l_main, z_start + 15.3, 1.60, CoinPlacementKind::OptionalSafe));
            coins.push(coin(id_base + 21, Lane::LEFT, z_start + 42.0, 0.70, CoinPlacementKind::OptionalSafe));
        }

        CompositeScenarioKind::BlindRampExit => {
            surfaces.push(SurfaceSegment {
                id: id_base + 1,
                lane: Lane::RIGHT,
                kind: SurfaceKind::Ramp,
                z_start: z_start + 9.0,
                z_end: z_start + 18.0,
                y_start: 0.0,
                y_end: 2.15,
                gap_floor_y: 0.0,
            });
            surfaces.push(SurfaceSegment {
                id: id_base + 2,
                lane: Lane::RIGHT,
                kind: SurfaceKind::ElevatedDeck,
                z_start: z_start + 18.0,
                z_end: z_start + 30.0,
                y_start: 2.15,
                y_end: 2.15,
                gap_floor_y: 0.0,
            });
            obstacles.push(pillar(id_base + 3, Lane::CENTER, z_start + 21.0, 8.0, 105));
            obstacles.push(hurdle(id_base + 4, Lane::LEFT, z_start + 35.0, 105));
            obstacles.push(gantry(id_base + 5, Lane::RIGHT, z_start + 37.0, 105));
            coins.push(coin(id_base + 20, Lane::RIGHT, z_start + 24.0, 2.75, CoinPlacementKind::OptionalSafe));
            coins.push(coin(id_base + 21, Lane::LEFT, z_start + 41.0, 0.70, CoinPlacementKind::OptionalSafe));
        }

        CompositeScenarioKind::CoinBaitGauntlet => {
            obstacles.push(pillar(id_base + 1, Lane::LEFT, z_start + 14.0, 4.0, 106));
            obstacles.push(hurdle(id_base + 2, Lane::CENTER, z_start + 24.0, 106));
            obstacles.push(gantry(id_base + 3, Lane::RIGHT, z_start + 33.0, 106));
            obstacles.push(pillar(id_base + 4, Lane::CENTER, z_start + 40.0, 3.0, 106));
            coins.push(coin(id_base + 20, Lane::RIGHT, z_start + 16.0, 0.70, CoinPlacementKind::OptionalSafe));
            coins.push(coin(id_base + 21, Lane::CENTER, z_start + 24.3, 1.55, CoinPlacementKind::RiskReward));
            coins.push(coin(id_base + 22, Lane::RIGHT, z_start + 33.4, 0.48, CoinPlacementKind::RiskReward));
        }

        CompositeScenarioKind::OpposingSpeedStagger => {
            obstacles.push(Obstacle {
                id: id_base + 1,
                kind: ObstacleKind::ExpressTram,
                lane: Lane::CENTER,
                bounds: Aabb3::new(
                    Vec3::new(Lane::CENTER.x_center() - 0.95, 0.0, z_start + 28.0),
                    Vec3::new(Lane::CENTER.x_center() + 0.95, 2.40, z_start + 38.0),
                ),
                velocity: Vec3::new(0.0, 0.0, -13.0),
                active: true,
                pattern_tag: 107,
            });
            obstacles.push(Obstacle {
                id: id_base + 2,
                kind: ObstacleKind::FreightCar,
                lane: Lane::LEFT,
                bounds: Aabb3::new(
                    Vec3::new(Lane::LEFT.x_center() - 0.95, 0.0, z_start + 36.0),
                    Vec3::new(Lane::LEFT.x_center() + 0.95, 2.20, z_start + 44.0),
                ),
                velocity: Vec3::new(0.0, 0.0, -8.5),
                active: true,
                pattern_tag: 107,
            });
            obstacles.push(hurdle(id_base + 3, Lane::RIGHT, z_start + 25.0, 107));
            coins.push(coin(id_base + 20, Lane::RIGHT, z_start + 25.3, 1.60, CoinPlacementKind::OptionalSafe));
            coins.push(coin(id_base + 21, Lane::RIGHT, z_start + 40.0, 0.70, CoinPlacementKind::OptionalSafe));
        }

        CompositeScenarioKind::DualElevatedBridge => {
            surfaces.push(SurfaceSegment {
                id: id_base + 1,
                lane: Lane::LEFT,
                kind: SurfaceKind::Ramp,
                z_start: z_start + 10.0,
                z_end: z_start + 19.0,
                y_start: 0.0,
                y_end: 2.20,
                gap_floor_y: 0.0,
            });
            surfaces.push(SurfaceSegment {
                id: id_base + 2,
                lane: Lane::LEFT,
                kind: SurfaceKind::ElevatedDeck,
                z_start: z_start + 19.0,
                z_end: z_start + 34.0,
                y_start: 2.20,
                y_end: 2.20,
                gap_floor_y: 0.0,
            });
            surfaces.push(SurfaceSegment {
                id: id_base + 3,
                lane: Lane::CENTER,
                kind: SurfaceKind::DeckGap,
                z_start: z_start + 20.0,
                z_end: z_start + 26.0,
                y_start: 0.0,
                y_end: 0.0,
                gap_floor_y: -4.0,
            });
            obstacles.push(hurdle(id_base + 4, Lane::RIGHT, z_start + 22.0, 108));
            obstacles.push(gantry(id_base + 5, Lane::RIGHT, z_start + 36.0, 108));
            coins.push(coin(id_base + 20, Lane::LEFT, z_start + 27.0, 2.80, CoinPlacementKind::OptionalSafe));
            coins.push(coin(id_base + 21, Lane::RIGHT, z_start + 36.3, 0.48, CoinPlacementKind::OptionalSafe));
        }
    }

    TrackChunk {
        chunk_index,
        seed: chunk_seed,
        stratum: DifficultyStratum::DualFeasible,
        pattern: PatternKind::SimultaneousHeadroomFloor,
        z_start,
        z_end,
        lead_buffer_m: 6.5,
        obstacles,
        surfaces,
        forks,
        coins,
        witness: None,
    }
}

/// Builds and runs full witness certification over all 8 composite adversarial scenarios.
pub fn audit_composite_suite(master_seed: u64, config: &WorldConfig) -> CompositeSuiteReport {
    let mut rows = Vec::with_capacity(CompositeScenarioKind::ALL.len());
    let mut certified_count = 0usize;
    let mut dual_feasible_count = 0usize;

    for (idx, &scenario) in CompositeScenarioKind::ALL.iter().enumerate() {
        let mut ch = build_composite_scenario(idx as u64 + 1, master_seed, scenario, 0.0, config);
        let ok = ViabilityProver::certify_chunk(&mut ch, config);
        let (avoid_ok, clr, collect_coins, conflict_reason) = if let Some(w) = &ch.witness {
            (
                w.avoid_coins_feasible,
                w.min_clearance_m,
                w.collect_coins_count,
                w.conflict_reason.clone(),
            )
        } else {
            (false, 0.0, 0, Some("no survival witness".to_string()))
        };
        if ok {
            certified_count += 1;
        }
        if ok && avoid_ok {
            dual_feasible_count += 1;
        }
        rows.push(CompositeScenarioAudit {
            scenario,
            seed: ch.seed,
            survival_certified: ok,
            avoid_coins_feasible: avoid_ok,
            min_survival_clearance_m: clr,
            collect_coins,
            conflict_reason,
        });
    }

    CompositeSuiteReport {
        master_seed,
        scenarios: rows,
        certified_count,
        dual_feasible_count,
    }
}
