use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::entities::{FluxCoin, Lane, Obstacle};

/// Fixed longitudinal cell size used by the corridor spatial hash grid.
pub const GRID_CELL_LEN_M: f64 = 6.0;

/// Cell-level density summary mapping corridor bucket to entity counts.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct GridCellDensity {
    pub cell_index: i64,
    pub obstacle_count: usize,
    pub coin_count: usize,
    pub lane_occupancy_mask: u8,
}

/// Fixed-pitch longitudinal spatial index accelerating corridor obstacle and coin range queries.
#[derive(Debug, Clone, Default)]
pub struct CorridorSpatialGrid {
    cell_len_m: f64,
    obs_buckets: BTreeMap<i64, Vec<usize>>,
    coin_buckets: BTreeMap<i64, Vec<usize>>,
}

impl CorridorSpatialGrid {
    /// Builds a uniform spatial hash index over `obstacles` and `coins` at cell resolution `cell_len_m`.
    pub fn build(cell_len_m: f64, obstacles: &[Obstacle], coins: &[FluxCoin]) -> Self {
        let len = cell_len_m.max(1.0);
        let mut obs_buckets: BTreeMap<i64, Vec<usize>> = BTreeMap::new();
        let mut coin_buckets: BTreeMap<i64, Vec<usize>> = BTreeMap::new();

        for (idx, obs) in obstacles.iter().enumerate() {
            if !obs.active {
                continue;
            }
            let c0 = (obs.bounds.min.z / len).floor() as i64;
            let c1 = (obs.bounds.max.z / len).floor() as i64;
            for c in c0..=c1 {
                obs_buckets.entry(c).or_default().push(idx);
            }
        }

        for (idx, coin) in coins.iter().enumerate() {
            if coin.collected {
                continue;
            }
            let c = (coin.pos.z / len).floor() as i64;
            coin_buckets.entry(c).or_default().push(idx);
        }

        Self {
            cell_len_m: len,
            obs_buckets,
            coin_buckets,
        }
    }

    /// Queries deduplicated active obstacle indices intersecting `[z_min, z_max]`.
    pub fn query_obstacle_indices(&self, z_min: f64, z_max: f64) -> Vec<usize> {
        let c0 = (z_min / self.cell_len_m).floor() as i64;
        let c1 = (z_max / self.cell_len_m).floor() as i64;
        let mut out = Vec::new();
        for c in c0..=c1 {
            if let Some(list) = self.obs_buckets.get(&c) {
                for &idx in list {
                    if !out.contains(&idx) {
                        out.push(idx);
                    }
                }
            }
        }
        out
    }

    /// Queries active coin indices inside `[z_min, z_max]`, optionally filtered by `lane`.
    pub fn query_coin_indices(
        &self,
        z_min: f64,
        z_max: f64,
        coins: &[FluxCoin],
        lane: Option<Lane>,
    ) -> Vec<usize> {
        let c0 = (z_min / self.cell_len_m).floor() as i64;
        let c1 = (z_max / self.cell_len_m).floor() as i64;
        let mut out = Vec::new();
        for c in c0..=c1 {
            if let Some(list) = self.coin_buckets.get(&c) {
                for &idx in list {
                    if let Some(target_l) = lane {
                        if coins.get(idx).is_some_and(|co| co.lane != target_l) {
                            continue;
                        }
                    }
                    if !out.contains(&idx) {
                        out.push(idx);
                    }
                }
            }
        }
        out
    }

    /// Computes a compact per-cell occupancy spectrum for corridor density diagnostics.
    pub fn occupancy_spectrum(&self, obstacles: &[Obstacle]) -> Vec<GridCellDensity> {
        let mut keys: Vec<i64> = self
            .obs_buckets
            .keys()
            .chain(self.coin_buckets.keys())
            .copied()
            .collect();
        keys.sort_unstable();
        keys.dedup();

        keys.into_iter()
            .map(|c| {
                let obs_list = self.obs_buckets.get(&c);
                let coin_list = self.coin_buckets.get(&c);
                let mut mask = 0u8;
                if let Some(list) = obs_list {
                    for &idx in list {
                        if let Some(ob) = obstacles.get(idx) {
                            mask |= 1 << ob.lane.0;
                        }
                    }
                }
                GridCellDensity {
                    cell_index: c,
                    obstacle_count: obs_list.map(|v| v.len()).unwrap_or(0),
                    coin_count: coin_list.map(|v| v.len()).unwrap_or(0),
                    lane_occupancy_mask: mask,
                }
            })
            .collect()
    }
}
