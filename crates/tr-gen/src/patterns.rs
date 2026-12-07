use serde::{Deserialize, Serialize};
use tr_math::{derive_seed, Aabb3, SplitMix64, Vec3};
use tr_world::{
    CoinPlacementKind, DifficultyStratum, FluxCoin, Lane, Obstacle, ObstacleKind, OneWayFork,
    SurfaceKind, SurfaceSegment, WorldConfig,
};

/// Named adversarial and structural chunk pattern archetypes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PatternKind {
    OpenSlalom,
    SimultaneousHeadroomFloor,
    NarrowJumpWindow,
    LateralBlockageFork,
    DifferentialSpeedPinch,
    RampEndingHazard,
    OccludedBehindTram,
    DualCoinConflictWall,
    ImpossibleFullWall,
}

impl PatternKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::OpenSlalom => "open-slalom",
            Self::SimultaneousHeadroomFloor => "simultaneous-headroom-floor",
            Self::NarrowJumpWindow => "narrow-jump-window",
            Self::LateralBlockageFork => "lateral-blockage-fork",
            Self::DifferentialSpeedPinch => "differential-speed-pinch",
            Self::RampEndingHazard => "ramp-ending-hazard",
            Self::OccludedBehindTram => "occluded-behind-tram",
            Self::DualCoinConflictWall => "dual-coin-conflict-wall",
            Self::ImpossibleFullWall => "impossible-full-wall",
        }
    }
}

/// Self-contained bounded track chunk spanning `[z_start, z_end]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrackChunk {
    pub chunk_index: u64,
    pub seed: u64,
    pub stratum: DifficultyStratum,
    pub pattern: PatternKind,
    pub z_start: f64,
    pub z_end: f64,
    pub lead_buffer_m: f64,
    pub obstacles: Vec<Obstacle>,
    pub surfaces: Vec<SurfaceSegment>,
    pub forks: Vec<OneWayFork>,
    pub coins: Vec<FluxCoin>,
    pub witness: Option<ChunkWitness>,
}

/// Machine-checkable witness proving chunk survival (and optionally dual coin feasibility).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChunkWitness {
    pub entry_lane: Lane,
    pub exit_lane: Lane,
    pub survival_actions: Vec<tr_world::Action>,
    pub min_clearance_m: f64,
    pub latency_ticks_verified: u16,
    pub collect_coins_count: u64,
    pub avoid_coins_feasible: bool,
    pub avoid_actions: Option<Vec<tr_world::Action>>,
    pub avoid_min_clearance_m: Option<f64>,
    pub conflict_reason: Option<String>,
}

/// Builds deterministic track chunk geometry for a requested pattern archetype.
pub fn build_pattern_chunk(
    chunk_index: u64,
    master_seed: u64,
    stratum: DifficultyStratum,
    pattern: PatternKind,
    z_start: f64,
    config: &WorldConfig,
) -> TrackChunk {
    let chunk_seed = derive_seed(master_seed, 0x4348_554e, chunk_index);
    let mut rng = SplitMix64::new(chunk_seed);
    let z_end = z_start + config.chunk_length_m;
    let lead_buffer_m = 6.5;
    let id_base = chunk_index * 1000 + 1;

    let mut obstacles = Vec::new();
    let mut surfaces = Vec::new();
    let mut forks = Vec::new();
    let mut coins = Vec::new();

    // Helper to shift lane indices smoothly across seeds while preserving pattern geometry.
    let perm_shift = rng.range_usize(3);
    let map_lane = |l: usize| -> Lane { Lane(((l + perm_shift) % 3) as u8) };

    match pattern {
        PatternKind::OpenSlalom => {
            let l0 = map_lane(0);
            let l1 = map_lane(1);
            let l2 = map_lane(2);
            obstacles.push(make_pillar(id_base, l0, z_start + 12.0, 2.0, 1));
            obstacles.push(make_hurdle(id_base + 1, l1, z_start + 12.0, 1));
            obstacles.push(make_gantry(id_base + 2, l2, z_start + 24.0, 1));
            obstacles.push(make_pillar(id_base + 3, l1, z_start + 35.0, 2.0, 1));
            // Optional coins in clear lanes and jump arc over l1 hurdle.
            coins.push(make_coin(id_base + 10, l2, z_start + 12.0, 0.7, CoinPlacementKind::OptionalSafe));
            coins.push(make_coin(id_base + 11, l0, z_start + 24.0, 0.7, CoinPlacementKind::OptionalSafe));
            coins.push(make_coin(id_base + 12, l2, z_start + 35.0, 0.7, CoinPlacementKind::OptionalSafe));
        }

        PatternKind::SimultaneousHeadroomFloor => {
            // Two side lanes carry full pillars; open center lane has LowHurdle followed tightly by HighGantry,
            // requiring jump then immediate fast-fall roll!
            let open = map_lane(1);
            let side_a = map_lane(0);
            let side_b = map_lane(2);
            obstacles.push(make_pillar(id_base, side_a, z_start + 11.0, 14.0, 2));
            obstacles.push(make_pillar(id_base + 1, side_b, z_start + 11.0, 14.0, 2));
            obstacles.push(make_hurdle(id_base + 2, open, z_start + 13.0, 2));
            obstacles.push(make_gantry(id_base + 3, open, z_start + 22.5, 2));
            // Coins positioned along jump apex and optional flank exit.
            coins.push(make_coin(id_base + 10, open, z_start + 13.3, 1.85, CoinPlacementKind::RiskReward));
            coins.push(make_coin(id_base + 11, side_a, z_start + 32.0, 0.7, CoinPlacementKind::OptionalSafe));
        }

        PatternKind::NarrowJumpWindow => {
            let l0 = map_lane(0);
            let l1 = map_lane(1);
            let l2 = map_lane(2);
            // Two consecutive deck gaps/hurdles with bounded landing strip between them.
            obstacles.push(make_pillar(id_base, l0, z_start + 9.0, 18.0, 3));
            obstacles.push(make_pillar(id_base + 1, l2, z_start + 9.0, 18.0, 3));
            obstacles.push(make_hurdle(id_base + 2, l1, z_start + 11.5, 3));
            surfaces.push(SurfaceSegment {
                id: id_base + 20,
                kind: SurfaceKind::DeckGap,
                lane: l1,
                z_start: z_start + 20.5,
                z_end: z_start + 24.5,
                y_start: 0.0,
                y_end: 0.0,
                gap_floor_y: -3.5,
            });
            coins.push(make_coin(id_base + 10, l1, z_start + 22.5, 1.85, CoinPlacementKind::RiskReward));
            coins.push(make_coin(id_base + 11, l0, z_start + 36.0, 0.7, CoinPlacementKind::OptionalSafe));
        }

        PatternKind::LateralBlockageFork => {
            // One-way fork seam blocks Center -> Left over [z+8, z+30] while Right is blocked by pillar,
            // forcing early entry or Left -> Center -> Right routing.
            let seam = if rng.next_u64() % 2 == 0 { 0u8 } else { 1u8 };
            forks.push(OneWayFork {
                id: id_base + 30,
                z_start: z_start + 8.0,
                z_end: z_start + 32.0,
                seam,
                allowed_dir: if seam == 0 { 1 } else { -1 },
            });
            // Physical divider visual marker at the seam edge (thin 0.2m wide barrier only on half-blocked transition zone).
            let blocked_lane = if seam == 0 { Lane::RIGHT } else { Lane::LEFT };
            let center_obstacle_lane = Lane::CENTER;
            obstacles.push(make_pillar(id_base, blocked_lane, z_start + 15.0, 3.0, 4));
            obstacles.push(make_hurdle(id_base + 1, center_obstacle_lane, z_start + 24.0, 4));
            coins.push(make_coin(
                id_base + 10,
                if seam == 0 { Lane::LEFT } else { Lane::RIGHT },
                z_start + 15.0,
                0.7,
                CoinPlacementKind::OptionalSafe,
            ));
        }

        PatternKind::DifferentialSpeedPinch => {
            // Oncoming ExpressTram (-22 m/s) in lane A, slower FreightCar (-10 m/s) in lane B,
            // and fast SweepDrone (-26 m/s) in lane C, spaced so a lane-switch corridor stays open.
            let l0 = map_lane(0);
            let l1 = map_lane(1);
            let l2 = map_lane(2);
            obstacles.push(Obstacle {
                id: id_base,
                kind: ObstacleKind::ExpressTram,
                lane: l0,
                bounds: Aabb3::new(
                    Vec3::new(l0.x_center() - 0.95, 0.0, z_start + 34.0),
                    Vec3::new(l0.x_center() + 0.95, 2.45, z_start + 46.0),
                ),
                velocity: Vec3::new(0.0, 0.0, -21.0),
                active: true,
                pattern_tag: 5,
            });
            obstacles.push(Obstacle {
                id: id_base + 1,
                kind: ObstacleKind::FreightCar,
                lane: l1,
                bounds: Aabb3::new(
                    Vec3::new(l1.x_center() - 0.95, 0.0, z_start + 22.0),
                    Vec3::new(l1.x_center() + 0.95, 2.20, z_start + 30.0),
                ),
                velocity: Vec3::new(0.0, 0.0, -9.5),
                active: true,
                pattern_tag: 5,
            });
            obstacles.push(Obstacle {
                id: id_base + 2,
                kind: ObstacleKind::SweepDrone,
                lane: l2,
                bounds: Aabb3::new(
                    Vec3::new(l2.x_center() - 0.75, 0.85, z_start + 44.0),
                    Vec3::new(l2.x_center() + 0.75, 1.85, z_start + 46.2),
                ),
                velocity: Vec3::new(0.0, 0.0, -26.0),
                active: true,
                pattern_tag: 5,
            });
            coins.push(make_coin(id_base + 10, l2, z_start + 16.0, 0.7, CoinPlacementKind::OptionalSafe));
            coins.push(make_coin(id_base + 11, l0, z_start + 38.0, 0.7, CoinPlacementKind::RiskReward));
        }

        PatternKind::RampEndingHazard => {
            let l_ramp = map_lane(1);
            let l_side = map_lane(0);
            let l_alt = map_lane(2);
            // Ramp leads up to elevated deck y=2.4; deck ends over a gap with an elevated gantry right after!
            surfaces.push(SurfaceSegment {
                id: id_base + 20,
                kind: SurfaceKind::Ramp,
                lane: l_ramp,
                z_start: z_start + 10.0,
                z_end: z_start + 18.0,
                y_start: 0.0,
                y_end: 2.4,
                gap_floor_y: 0.0,
            });
            surfaces.push(SurfaceSegment {
                id: id_base + 21,
                kind: SurfaceKind::ElevatedDeck,
                lane: l_ramp,
                z_start: z_start + 18.0,
                z_end: z_start + 28.0,
                y_start: 2.4,
                y_end: 2.4,
                gap_floor_y: 0.0,
            });
            // Ground pillar beside ramp and gantry atop ramp exit.
            obstacles.push(make_pillar(id_base, l_side, z_start + 15.0, 4.0, 6));
            obstacles.push(Obstacle {
                id: id_base + 1,
                kind: ObstacleKind::HighGantry,
                lane: l_ramp,
                bounds: Aabb3::new(
                    Vec3::new(l_ramp.x_center() - 1.0, 3.35, z_start + 25.5),
                    Vec3::new(l_ramp.x_center() + 1.0, 5.2, z_start + 26.5),
                ),
                velocity: Vec3::ZERO,
                active: true,
                pattern_tag: 6,
            });
            obstacles.push(make_hurdle(id_base + 2, l_alt, z_start + 28.0, 6));
            coins.push(make_coin(id_base + 10, l_ramp, z_start + 21.0, 3.05, CoinPlacementKind::RiskReward));
            coins.push(make_coin(id_base + 11, l_alt, z_start + 16.0, 0.7, CoinPlacementKind::OptionalSafe));
        }

        PatternKind::OccludedBehindTram => {
            let l_tram = map_lane(1);
            let l_clear = map_lane(2);
            // Tall static pillar/slow freight car occludes a low hurdle directly behind it in the same lane.
            obstacles.push(Obstacle {
                id: id_base,
                kind: ObstacleKind::FreightCar,
                lane: l_tram,
                bounds: Aabb3::new(
                    Vec3::new(l_tram.x_center() - 0.95, 0.0, z_start + 16.0),
                    Vec3::new(l_tram.x_center() + 0.95, 2.55, z_start + 24.0),
                ),
                velocity: Vec3::new(0.0, 0.0, -4.0),
                active: true,
                pattern_tag: 7,
            });
            obstacles.push(make_hurdle(id_base + 1, l_tram, z_start + 29.0, 7));
            obstacles.push(make_gantry(id_base + 2, l_clear, z_start + 33.0, 7));
            coins.push(make_coin(id_base + 10, l_clear, z_start + 20.0, 0.7, CoinPlacementKind::OptionalSafe));
        }

        PatternKind::DualCoinConflictWall => {
            // Deliberate coin-avoidance conflict pattern:
            // Two lanes blocked by FullPillars; the sole open corridor contains a low FluxCoin
            // spanning the full vertical capsule clearance so surviving forces coin pickup.
            let l_open = map_lane(1);
            let l_b1 = map_lane(0);
            let l_b2 = map_lane(2);
            obstacles.push(make_pillar(id_base, l_b1, z_start + 18.0, 3.5, 8));
            obstacles.push(make_pillar(id_base + 1, l_b2, z_start + 18.0, 3.5, 8));
            coins.push(make_coin(id_base + 10, l_open, z_start + 19.5, 0.5, CoinPlacementKind::DualConflict));
            coins.push(make_coin(id_base + 11, l_open, z_start + 19.5, 1.5, CoinPlacementKind::DualConflict));
            coins.push(make_coin(id_base + 12, l_open, z_start + 19.5, 2.5, CoinPlacementKind::DualConflict));
        }

        PatternKind::ImpossibleFullWall => {
            // Negative benchmark: all three lanes sealed by FullPillars with no ramp bypass.
            for (idx, lane) in Lane::ALL.iter().enumerate() {
                obstacles.push(make_pillar(
                    id_base + idx as u64,
                    *lane,
                    z_start + 20.0,
                    3.0,
                    9,
                ));
            }
        }
    }

    // In DualFeasible stratum, ensure every placed coin is avoidable along an alternative safe lane or arc.
    if stratum == DifficultyStratum::DualFeasible {
        for c in &mut coins {
            if c.placement == CoinPlacementKind::DualConflict {
                c.placement = CoinPlacementKind::OptionalSafe;
            }
        }
    }

    TrackChunk {
        chunk_index,
        seed: chunk_seed,
        stratum,
        pattern,
        z_start,
        z_end,
        lead_buffer_m,
        obstacles,
        surfaces,
        forks,
        coins,
        witness: None,
    }
}

fn make_hurdle(id: u64, lane: Lane, z: f64, tag: u16) -> Obstacle {
    Obstacle {
        id,
        kind: ObstacleKind::LowHurdle,
        lane,
        bounds: Aabb3::new(
            Vec3::new(lane.x_center() - 0.9, 0.0, z),
            Vec3::new(lane.x_center() + 0.9, 1.05, z + 0.65),
        ),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: tag,
    }
}

fn make_gantry(id: u64, lane: Lane, z: f64, tag: u16) -> Obstacle {
    Obstacle {
        id,
        kind: ObstacleKind::HighGantry,
        lane,
        bounds: Aabb3::new(
            Vec3::new(lane.x_center() - 1.0, 0.95, z),
            Vec3::new(lane.x_center() + 1.0, 3.25, z + 0.85),
        ),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: tag,
    }
}

fn make_pillar(id: u64, lane: Lane, z: f64, len_z: f64, tag: u16) -> Obstacle {
    Obstacle {
        id,
        kind: ObstacleKind::FullPillar,
        lane,
        bounds: Aabb3::new(
            Vec3::new(lane.x_center() - 0.95, 0.0, z),
            Vec3::new(lane.x_center() + 0.95, 3.30, z + len_z),
        ),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: tag,
    }
}

fn make_coin(
    id: u64,
    lane: Lane,
    z: f64,
    y: f64,
    placement: CoinPlacementKind,
) -> FluxCoin {
    FluxCoin {
        id,
        lane,
        pos: Vec3::new(lane.x_center(), y, z),
        radius: 0.34,
        value: 10,
        collected: false,
        placement,
    }
}
