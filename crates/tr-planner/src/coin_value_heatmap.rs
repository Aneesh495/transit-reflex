use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Lane, WorldConfig};

/// Single longitudinal cell in the 3x16 corridor opportunity vs hazard heatmap.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HeatmapCell {
    pub lane: Lane,
    pub bin_index: usize,
    pub z_start_m: f64,
    pub z_end_m: f64,
    pub coin_density: f64,
    pub hazard_pressure: f64,
    pub net_utility: f64,
}

/// Spatial opportunity-vs-risk field across 3 lanes x `num_bins` forward corridor buckets.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CorridorValueHeatmap {
    pub tick: u64,
    pub num_bins: usize,
    pub bin_length_m: f64,
    pub cells: Vec<HeatmapCell>,
    pub lane_total_utility: [f64; 3],
    pub optimal_heatmap_lane: Lane,
}

/// Computes a differentiable coin utility vs hazard repulsion field ahead of the runner.
pub fn compute_corridor_coin_heatmap(
    obs: &StructuredObs,
    num_bins: usize,
    avoid_coins: bool,
    config: &WorldConfig,
) -> CorridorValueHeatmap {
    let bins = num_bins.clamp(4, 32);
    let bin_len = (obs.horizon_m / (bins as f64)).max(2.0);
    let z0 = obs.player_pos.z;

    let mut cells = Vec::with_capacity(bins * 3);
    let mut lane_totals = [0.0f64; 3];

    for li in 0..3u8 {
        let lane = Lane(li);
        for bi in 0..bins {
            let bz0 = z0 + (bi as f64) * bin_len;
            let bz1 = bz0 + bin_len;

            let coin_mass: f64 = obs
                .coins
                .iter()
                .filter(|c| c.lane == lane && c.pos.z >= bz0 && c.pos.z < bz1)
                .map(|c| c.visibility_fraction)
                .sum();

            let haz_mass: f64 = obs
                .obstacles
                .iter()
                .filter(|o| o.lane == lane && o.bounds.max.z >= bz0 && o.bounds.min.z < bz1)
                .map(|o| {
                    let closing_boost = if o.kind.is_moving() { 1.6 } else { 1.0 };
                    closing_boost * o.visibility_fraction
                })
                .sum();

            let discount = 0.92f64.powi(bi as i32);
            let coin_term = if avoid_coins { -coin_mass * 3.0 } else { coin_mass * 1.5 };
            let net = discount * (coin_term - haz_mass * 4.5);
            lane_totals[li as usize] += net;

            cells.push(HeatmapCell {
                lane,
                bin_index: bi,
                z_start_m: bz0,
                z_end_m: bz1,
                coin_density: coin_mass,
                hazard_pressure: haz_mass,
                net_utility: net,
            });
        }
    }

    let _ = config.capsule_radius;
    let best_idx = lane_totals
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .map(|(i, _)| i)
        .unwrap_or(1);

    CorridorValueHeatmap {
        tick: obs.tick,
        num_bins: bins,
        bin_length_m: bin_len,
        cells,
        lane_total_utility: lane_totals,
        optimal_heatmap_lane: Lane(best_idx as u8),
    }
}
