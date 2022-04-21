use serde::{Deserialize, Serialize};
use tr_world::{Lane, Obstacle, ObstacleKind, Posture, SurfaceKind, SurfaceSegment, WorldConfig};

/// Quantized vertical elevation band for discrete viability kernel computations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ElevationBand {
    Ground,
    MidAirLow,
    MidAirHigh,
    ElevatedDeck,
}

impl ElevationBand {
    pub const ALL: [Self; 4] = [
        Self::Ground,
        Self::MidAirLow,
        Self::MidAirHigh,
        Self::ElevatedDeck,
    ];

    pub fn y_range(self) -> (f64, f64) {
        match self {
            Self::Ground => (0.0, 0.35),
            Self::MidAirLow => (0.35, 1.25),
            Self::MidAirHigh => (1.25, 2.30),
            Self::ElevatedDeck => (2.30, 3.20),
        }
    }
}

/// Discrete state node on the longitudinal reachability lattice.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct LatticeNode {
    pub z_slice: usize,
    pub lane: Lane,
    pub band: ElevationBand,
    pub posture: Posture,
}

/// Computed backward-reachable safe viability kernel across a bounded corridor `[z_start, z_end]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ViabilityKernelReport {
    pub num_slices: usize,
    pub slice_len_m: f64,
    pub entry_safe_states: usize,
    pub exit_safe_states: usize,
    pub total_safe_nodes: usize,
    pub non_empty_kernel: bool,
}

/// Computes a conservative discrete viability kernel over `[z_start, z_end]` by marking
/// obstacle-occupied lattice cells and running backward fixed-point propagation.
pub fn compute_viability_kernel(
    z_start: f64,
    z_end: f64,
    slice_len_m: f64,
    obstacles: &[Obstacle],
    surfaces: &[SurfaceSegment],
    config: &WorldConfig,
) -> ViabilityKernelReport {
    let step_z = slice_len_m.max(1.0);
    let num_slices = (((z_end - z_start) / step_z).ceil() as usize).max(2);

    // State indexing: `[slice][lane][band][posture_idx]` (3 * 4 * 3 = 36 states per slice)
    let mut safe = vec![[[[true; 3]; 4]; 3]; num_slices];
    let postures = [Posture::Standing, Posture::Airborne, Posture::Rolling];

    for (s_idx, slice_grid) in safe.iter_mut().enumerate() {
        let z0 = z_start + (s_idx as f64) * step_z;
        let z1 = z0 + step_z;

        for (l_idx, lane) in Lane::ALL.iter().enumerate() {
            let has_deck = surfaces.iter().any(|seg| {
                seg.lane == *lane
                    && matches!(seg.kind, SurfaceKind::Ramp | SurfaceKind::ElevatedDeck)
                    && seg.z_end >= z0
                    && seg.z_start <= z1
            });
            let has_gap = surfaces.iter().any(|seg| {
                seg.lane == *lane
                    && seg.kind == SurfaceKind::DeckGap
                    && seg.z_end >= z0
                    && seg.z_start <= z1
            });

            for (b_idx, &band) in ElevationBand::ALL.iter().enumerate() {
                let (by0, by1) = band.y_range();
                if band == ElevationBand::ElevatedDeck && !has_deck {
                    slice_grid[l_idx][b_idx] = [false; 3];
                    continue;
                }
                if band == ElevationBand::Ground && has_gap {
                    slice_grid[l_idx][b_idx] = [false; 3];
                    continue;
                }

                for (p_idx, &post) in postures.iter().enumerate() {
                    if band != ElevationBand::Ground
                        && band != ElevationBand::ElevatedDeck
                        && post != Posture::Airborne
                    {
                        slice_grid[l_idx][b_idx][p_idx] = false;
                        continue;
                    }
                    let cap_h = match post {
                        Posture::Rolling => config.rolling_height,
                        _ => config.standing_height,
                    };
                    let cap_y_min = by0;
                    let cap_y_max = by1 + cap_h;

                    // Static/swept conservative cell occupancy against non-moving and slow hazards.
                    let blocked = obstacles.iter().any(|ob| {
                        ob.active
                            && ob.lane == *lane
                            && !ob.kind.is_moving()
                            && ob.bounds.max.z >= z0
                            && ob.bounds.min.z <= z1
                            && ob.bounds.max.y >= cap_y_min
                            && ob.bounds.min.y <= cap_y_max
                    });
                    if blocked || (obstacles.iter().any(|ob| ob.active && ob.kind == ObstacleKind::FullPillar && ob.lane == *lane && ob.bounds.max.z >= z0 && ob.bounds.min.z <= z1)) {
                        slice_grid[l_idx][b_idx][p_idx] = false;
                    }
                }
            }
        }
    }

    // Backward viability propagation from `num_slices - 1` down to `0`.
    for s in (0..(num_slices - 1)).rev() {
        for l in 0..3 {
            for b in 0..4 {
                for p in 0..3 {
                    if !safe[s][l][b][p] {
                        continue;
                    }
                    // Can stay in lane `l` or shift by `+-1`, and stay in reachable elevation/posture.
                    let mut has_succ = false;
                    for dl in -1i8..=1i8 {
                        let nl = l as i8 + dl;
                        if !(0..=2).contains(&nl) {
                            continue;
                        }
                        let nlu = nl as usize;
                        for nb in 0..4 {
                            if (nb as i8 - b as i8).abs() > 2 {
                                continue;
                            }
                            for np in 0..3 {
                                if safe[s + 1][nlu][nb][np] {
                                    has_succ = true;
                                    break;
                                }
                            }
                        }
                    }
                    safe[s][l][b][p] = has_succ;
                }
            }
        }
    }

    let count_slice = |s: usize| -> usize {
        let mut c = 0;
        for l in 0..3 {
            for b in 0..4 {
                for p in 0..3 {
                    if safe[s][l][b][p] {
                        c += 1;
                    }
                }
            }
        }
        c
    };

    let entry_safe = count_slice(0);
    let exit_safe = count_slice(num_slices - 1);
    let total_safe: usize = (0..num_slices).map(count_slice).sum();

    ViabilityKernelReport {
        num_slices,
        slice_len_m: step_z,
        entry_safe_states: entry_safe,
        exit_safe_states: exit_safe,
        total_safe_nodes: total_safe,
        non_empty_kernel: entry_safe > 0 && exit_safe > 0,
    }
}
