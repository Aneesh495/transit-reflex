use serde::{Deserialize, Serialize};
use tr_math::{Aabb3, SplitMix64, StreamingStats, Vec3};
use tr_world::{
    step_world, Action, DifficultyStratum, Lane, Obstacle, ObstacleKind, Posture, SurfaceKind,
    SurfaceSegment, ThemeVariant, WorldConfig, WorldState,
};

use crate::abstraction::{check_abstract_step_safety, step_abstract, AbstractState};

/// Margin histogram across concrete swept physics vs abstract interval boundary checks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoundaryHistogram {
    pub bins_m: Vec<f64>,
    pub counts: Vec<u64>,
}

impl BoundaryHistogram {
    pub fn new() -> Self {
        Self {
            bins_m: vec![0.0, 0.02, 0.05, 0.10, 0.25, 0.50, 1.0],
            counts: vec![0; 7],
        }
    }

    pub fn record(&mut self, margin: f64) {
        let clamped = margin.max(0.0);
        for (i, &edge) in self.bins_m.iter().enumerate() {
            if clamped <= edge || i + 1 == self.counts.len() {
                self.counts[i] += 1;
                return;
            }
        }
    }
}

impl Default for BoundaryHistogram {
    fn default() -> Self {
        Self::new()
    }
}

/// Stress fuzzing report across grazing, corner-tunneling, ramp-lip, and speed-extremum manifolds.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoundaryFuzzReport {
    pub seed: u64,
    pub iterations: usize,
    pub false_safe_violations: usize,
    pub abstract_safe_count: usize,
    pub concrete_safe_count: usize,
    pub conservatism_gap_count: usize,
    pub clearance_mean_m: f64,
    pub clearance_std_m: f64,
    pub clearance_min_m: f64,
    pub histogram: BoundaryHistogram,
}

/// Runs randomized grazing & high-velocity manifold stress tests verifying `0` false-safe transitions.
pub fn run_boundary_manifold_fuzz(
    iterations: usize,
    seed: u64,
    config: &WorldConfig,
) -> BoundaryFuzzReport {
    let mut rng = SplitMix64::new(seed ^ 0x424E_4452);
    let mut stats = StreamingStats::default();
    let mut histogram = BoundaryHistogram::default();
    let mut false_safe = 0usize;
    let mut abs_safe = 0usize;
    let mut conc_safe = 0usize;
    let mut gap = 0usize;

    for idx in 0..iterations {
        let mut world = WorldState::new(
            seed.wrapping_add(idx as u64),
            DifficultyStratum::Adversarial,
            ThemeVariant::MagRailSector9,
            config.clone(),
        );
        world.player.vel.z = rng.range_f64(config.v_fwd_min, config.v_fwd_max);

        // Configure varied pre-states around lateral switch corners, rolling posture, and ramp exits.
        let mode = idx % 5;
        if mode == 0 || mode == 1 {
            let l_from = Lane::ALL[idx % 3];
            let dir = if l_from == Lane::LEFT { 1 } else { -1 };
            let l_to = l_from.shift(dir).unwrap_or(Lane::CENTER);
            let rem = ((idx % config.lane_switch_ticks as usize) + 1) as u16;
            let total = config.lane_switch_ticks as f64;
            let smooth = 0.5 - 0.5 * (std::f64::consts::PI * ((total - rem as f64) / total)).cos();
            world.player.current_lane = l_from;
            world.player.target_lane = l_to;
            world.player.switch_start_x = l_from.x_center();
            world.player.lane_transition_ticks_rem = rem;
            world.player.lane_transition_total_ticks = config.lane_switch_ticks;
            world.player.pos.x = l_from.x_center() + (l_to.x_center() - l_from.x_center()) * smooth;
        } else if mode == 2 {
            world.player.posture = Posture::Rolling;
            world.player.roll_ticks_rem = ((idx % 20) + 1) as u16;
        } else if mode == 3 {
            world.player.pos.y = rng.range_f64(0.05, 1.85);
            world.player.vel.y = rng.range_f64(-10.0, 8.0);
            world.player.grounded = false;
            world.player.posture = Posture::Airborne;
        } else {
            let lane = Lane::CENTER;
            world.surfaces.push(SurfaceSegment {
                id: 1,
                kind: SurfaceKind::Ramp,
                lane,
                z_start: 0.0,
                z_end: 8.0,
                y_start: 0.0,
                y_end: 2.0,
                gap_floor_y: 0.0,
            });
            world.player.pos.z = rng.range_f64(2.0, 7.8);
            world.player.pos.y = 0.25 * world.player.pos.z;
        }

        let obs_lane = Lane::ALL[(idx * 7) % 3];
        let dz = rng.range_f64(-0.25, 1.85);
        let vx_jit = rng.range_f64(-0.15, 0.15);
        let (kind, y0, y1, vz) = match idx % 4 {
            0 => (ObstacleKind::LowHurdle, 0.0, 1.05, 0.0),
            1 => (ObstacleKind::HighGantry, 0.90, 3.1, 0.0),
            2 => (ObstacleKind::ExpressTram, 0.0, 2.45, rng.range_f64(-28.0, -6.0)),
            _ => (ObstacleKind::SweepDrone, 0.85, 1.85, rng.range_f64(-30.0, -10.0)),
        };

        world.obstacles.push(Obstacle {
            id: 500 + idx as u64,
            kind,
            lane: obs_lane,
            bounds: Aabb3::new(
                Vec3::new(obs_lane.x_center() - 0.92 + vx_jit, y0, world.player.pos.z + dz),
                Vec3::new(obs_lane.x_center() + 0.92 + vx_jit, y1, world.player.pos.z + dz + 1.15),
            ),
            velocity: Vec3::new(0.0, 0.0, vz),
            active: true,
            pattern_tag: 0,
        });

        let action = Action::ALL[idx % Action::ALL.len()];
        let s0 = AbstractState::from_player(&world.player, 0.025, 0.025);
        let s1 = step_abstract(&s0, action, config, &world.surfaces, &world.obstacles);
        let abs_res = check_abstract_step_safety(&s0, &s1, &world.obstacles, &world.surfaces, config);

        let concrete = step_world(&mut world, action);
        if concrete.alive {
            conc_safe += 1;
            let clr = concrete.min_obstacle_clearance.min(1.5);
            stats.push(clr);
            histogram.record(clr);
        }
        if abs_res.safe {
            abs_safe += 1;
            if !concrete.alive {
                false_safe += 1;
            }
        } else if concrete.alive {
            gap += 1;
        }
    }

    BoundaryFuzzReport {
        seed,
        iterations,
        false_safe_violations: false_safe,
        abstract_safe_count: abs_safe,
        concrete_safe_count: conc_safe,
        conservatism_gap_count: gap,
        clearance_mean_m: stats.mean,
        clearance_std_m: stats.std_dev(),
        clearance_min_m: if stats.count > 0 { stats.min } else { 0.0 },
        histogram,
    }
}
