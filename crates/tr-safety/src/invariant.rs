use serde::{Deserialize, Serialize};
use tr_math::{Aabb3, SplitMix64, Vec3};
use tr_world::{
    step_world, Action, DifficultyStratum, Lane, Obstacle, ObstacleKind, Posture, SurfaceKind,
    SurfaceSegment, ThemeVariant, WorldConfig, WorldState,
};

use crate::abstraction::{check_abstract_step_safety, step_abstract, AbstractState};

/// Explicit domain-scope violation reasons for states outside declared safe bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum OutOfScopeReason {
    SpeedBelowMin,
    SpeedAboveMax,
    LatencyExceededDeclaredMax,
    LateralOutOfCorridor,
    NonFiniteKinematics,
}

/// Checks whether a world state lies inside the declared safety invariant domain.
pub fn check_domain_scope(
    world: &WorldState,
    measured_latency_ticks: u16,
) -> Result<(), OutOfScopeReason> {
    let p = &world.player;
    if !p.pos.is_finite() || !p.vel.is_finite() {
        return Err(OutOfScopeReason::NonFiniteKinematics);
    }
    if p.vel.z < world.config.v_fwd_min - 1e-6 {
        return Err(OutOfScopeReason::SpeedBelowMin);
    }
    if p.vel.z > world.config.v_fwd_max + 1e-6 {
        return Err(OutOfScopeReason::SpeedAboveMax);
    }
    if measured_latency_ticks > world.config.control_latency_ticks {
        return Err(OutOfScopeReason::LatencyExceededDeclaredMax);
    }
    if p.pos.x.abs() > tr_world::CORRIDOR_HALF_WIDTH + 0.05 {
        return Err(OutOfScopeReason::LateralOutOfCorridor);
    }
    Ok(())
}

/// Regulator edge category tested during boundary conservatism audits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RegulatorEdgeKind {
    LaneSwitchEdge,
    JumpLaunchAndApexEdge,
    RollEntryAndExitEdge,
    RampSlopeAndDeckEdge,
    HighSpeedSweptTramEdge,
}

/// Per-edge verification summary.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EdgeCategoryStats {
    pub edge: RegulatorEdgeKind,
    pub samples_tested: usize,
    pub abstract_safe_count: usize,
    pub false_safe_violations: usize,
    pub conservative_overapprox_blocks: usize,
}

/// Complete boundary audit report proving collision conservatism across regulator edges.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EdgeAuditReport {
    pub seed: u64,
    pub total_samples: usize,
    pub total_false_safe_violations: usize,
    pub closed_invariant_verified: bool,
    pub categories: Vec<EdgeCategoryStats>,
    pub out_of_scope_rejected: usize,
}

/// Audits collision conservatism between the discrete interval abstraction and concrete
/// continuous swept-capsule physics across all regulator boundary edges.
pub fn audit_regulator_edges(
    samples_per_edge: usize,
    seed: u64,
    config: &WorldConfig,
) -> EdgeAuditReport {
    let mut rng = SplitMix64::new(seed);
    let edges = [
        RegulatorEdgeKind::LaneSwitchEdge,
        RegulatorEdgeKind::JumpLaunchAndApexEdge,
        RegulatorEdgeKind::RollEntryAndExitEdge,
        RegulatorEdgeKind::RampSlopeAndDeckEdge,
        RegulatorEdgeKind::HighSpeedSweptTramEdge,
    ];

    let mut categories = Vec::with_capacity(edges.len());
    let mut total_samples = 0usize;
    let mut total_false_safe = 0usize;

    for &edge in &edges {
        let mut stats = EdgeCategoryStats {
            edge,
            samples_tested: 0,
            abstract_safe_count: 0,
            false_safe_violations: 0,
            conservative_overapprox_blocks: 0,
        };

        for idx in 0..samples_per_edge {
            let mut world = WorldState::new(
                seed ^ (idx as u64),
                DifficultyStratum::Adversarial,
                ThemeVariant::MagRailSector9,
                config.clone(),
            );
            world.player.vel.z = rng.range_f64(config.v_fwd_min, config.v_fwd_max);

            let action = match edge {
                RegulatorEdgeKind::LaneSwitchEdge => {
                    let start_lane = Lane::CENTER;
                    let target_lane = if idx % 2 == 0 { Lane::LEFT } else { Lane::RIGHT };
                    let rem = ((idx % config.lane_switch_ticks as usize) + 1) as u16;
                    let total = config.lane_switch_ticks as f64;
                    let done = (total - rem as f64) / total;
                    let smooth = 0.5 - 0.5 * (std::f64::consts::PI * done).cos();
                    let sx = start_lane.x_center();
                    let tx = target_lane.x_center();
                    world.player.current_lane = start_lane;
                    world.player.target_lane = target_lane;
                    world.player.switch_start_x = sx;
                    world.player.lane_transition_ticks_rem = rem;
                    world.player.pos.x = sx + (tx - sx) * smooth;
                    if idx % 3 == 0 {
                        Action::LaneLeft
                    } else if idx % 3 == 1 {
                        Action::LaneRight
                    } else {
                        Action::None
                    }
                }
                RegulatorEdgeKind::JumpLaunchAndApexEdge => {
                    if idx % 3 == 0 {
                        world.player.grounded = true;
                        world.player.pos.y = 0.0;
                        world.player.vel.y = 0.0;
                        Action::Jump
                    } else {
                        world.player.grounded = false;
                        world.player.posture = Posture::Airborne;
                        world.player.pos.y = rng.range_f64(0.05, 2.1);
                        world.player.vel.y = rng.range_f64(-8.0, 8.0);
                        Action::None
                    }
                }
                RegulatorEdgeKind::RollEntryAndExitEdge => {
                    if idx % 2 == 0 {
                        world.player.grounded = true;
                        world.player.posture = Posture::Rolling;
                        world.player.roll_ticks_rem = ((idx % 4) + 1) as u16;
                        Action::None
                    } else {
                        world.player.grounded = false;
                        world.player.posture = Posture::Airborne;
                        world.player.pos.y = rng.range_f64(0.2, 1.5);
                        Action::Roll
                    }
                }
                RegulatorEdgeKind::RampSlopeAndDeckEdge => {
                    world.surfaces.push(SurfaceSegment {
                        id: 1,
                        kind: SurfaceKind::Ramp,
                        lane: Lane::CENTER,
                        z_start: 1.0,
                        z_end: 9.0,
                        y_start: 0.0,
                        y_end: 2.4,
                        gap_floor_y: 0.0,
                    });
                    world.player.pos.z = rng.range_f64(0.8, 9.2);
                    world.player.pos.y = rng.range_f64(0.0, 2.5);
                    Action::None
                }
                RegulatorEdgeKind::HighSpeedSweptTramEdge => {
                    world.player.pos.z = 5.0;
                    Action::ALL[idx % Action::ALL.len()]
                }
            };

            // Place a randomized obstacle near the edge manifold.
            let obs_lane = Lane((idx % 3) as u8);
            let dz = rng.range_f64(-0.4, 2.2);
            let (kind, y0, y1, vz) = match idx % 4 {
                0 => (ObstacleKind::LowHurdle, 0.0, 1.05, 0.0),
                1 => (ObstacleKind::HighGantry, 0.95, 3.2, 0.0),
                2 => (ObstacleKind::ExpressTram, 0.0, 2.45, -24.0),
                _ => (ObstacleKind::SweepDrone, 0.85, 1.85, -28.0),
            };
            world.obstacles.push(Obstacle {
                id: 100 + idx as u64,
                kind,
                lane: obs_lane,
                bounds: Aabb3::new(
                    Vec3::new(obs_lane.x_center() - 0.9, y0, world.player.pos.z + dz),
                    Vec3::new(obs_lane.x_center() + 0.9, y1, world.player.pos.z + dz + 1.2),
                ),
                velocity: Vec3::new(0.0, 0.0, vz),
                active: true,
                pattern_tag: 0,
            });

            let s0 = AbstractState::from_player(&world.player, 0.02, 0.02);
            let s1 = step_abstract(&s0, action, config, &world.surfaces, &world.obstacles);
            let abs_res = check_abstract_step_safety(&s0, &s1, &world.obstacles, &world.surfaces, config);

            let concrete = step_world(&mut world, action);
            stats.samples_tested += 1;
            total_samples += 1;

            if abs_res.safe {
                stats.abstract_safe_count += 1;
                if !concrete.alive {
                    stats.false_safe_violations += 1;
                    total_false_safe += 1;
                }
            } else if concrete.alive {
                stats.conservative_overapprox_blocks += 1;
            }
        }

        categories.push(stats);
    }

    // Verify out-of-scope rejection checks cleanly.
    let mut out_of_scope_rejected = 0usize;
    let mut bad_speed = WorldState::new(seed, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, config.clone());
    bad_speed.player.vel.z = config.v_fwd_max + 5.0;
    if check_domain_scope(&bad_speed, config.control_latency_ticks).is_err() {
        out_of_scope_rejected += 1;
    }
    let bad_latency = WorldState::new(seed, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, config.clone());
    if check_domain_scope(&bad_latency, config.control_latency_ticks + 1).is_err() {
        out_of_scope_rejected += 1;
    }
    let mut bad_lat_pos = WorldState::new(seed, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, config.clone());
    bad_lat_pos.player.pos.x = tr_world::CORRIDOR_HALF_WIDTH + 1.0;
    if check_domain_scope(&bad_lat_pos, config.control_latency_ticks).is_err() {
        out_of_scope_rejected += 1;
    }

    EdgeAuditReport {
        seed,
        total_samples,
        total_false_safe_violations: total_false_safe,
        closed_invariant_verified: total_false_safe == 0 && out_of_scope_rejected == 3,
        categories,
        out_of_scope_rejected,
    }
}
