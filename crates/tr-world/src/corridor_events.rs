use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::actions::Posture;
use crate::world::{TickEvent, WorldState};

/// Aggregated kinematic & safety duty-cycle telemetry binned across fixed longitudinal corridor windows.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChunkActivityBin {
    pub chunk_index: u64,
    pub total_ticks: u64,
    pub standing_ticks: u64,
    pub airborne_ticks: u64,
    pub rolling_ticks: u64,
    pub elevated_ticks: u64,
    pub lane_switches: u64,
    pub fork_blocks: u64,
    pub coins_collected: u64,
    pub near_misses: u64,
    pub crashes: u64,
}

/// Complete episode telemetry profile grouped by chunk window with duty-cycle ratios.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct EpisodeActivityProfiler {
    pub bins: BTreeMap<u64, ChunkActivityBin>,
    pub prev_target_lane: u8,
    pub total_ticks: u64,
}

impl EpisodeActivityProfiler {
    pub fn record_world_tick(&mut self, world: &WorldState, chunk_len_m: f64, new_events: &[TickEvent]) {
        self.total_ticks += 1;
        let idx = (world.player.pos.z / chunk_len_m.max(1.0)).floor().max(0.0) as u64;
        let cur_lane = world.player.target_lane.0;
        let switched = self.total_ticks > 1 && cur_lane != self.prev_target_lane;
        self.prev_target_lane = cur_lane;

        let bin = self.bins.entry(idx).or_insert_with(|| ChunkActivityBin {
            chunk_index: idx,
            total_ticks: 0,
            standing_ticks: 0,
            airborne_ticks: 0,
            rolling_ticks: 0,
            elevated_ticks: 0,
            lane_switches: 0,
            fork_blocks: 0,
            coins_collected: 0,
            near_misses: 0,
            crashes: 0,
        });

        bin.total_ticks += 1;
        match world.player.posture {
            Posture::Standing => bin.standing_ticks += 1,
            Posture::Airborne => bin.airborne_ticks += 1,
            Posture::Rolling => bin.rolling_ticks += 1,
        }
        if world.player.pos.y > 0.25 {
            bin.elevated_ticks += 1;
        }
        if switched {
            bin.lane_switches += 1;
        }

        for ev in new_events {
            match ev {
                TickEvent::ForkTransitionBlocked { .. } => bin.fork_blocks += 1,
                TickEvent::CoinCollected { .. } => bin.coins_collected += 1,
                TickEvent::NearMiss { .. } => bin.near_misses += 1,
                TickEvent::Crash(_) => bin.crashes += 1,
            }
        }
    }

    pub fn airborne_duty_cycle(&self) -> f64 {
        let tot: u64 = self.bins.values().map(|b| b.total_ticks).sum();
        let air: u64 = self.bins.values().map(|b| b.airborne_ticks).sum();
        if tot == 0 {
            0.0
        } else {
            (air as f64) / (tot as f64)
        }
    }

    pub fn rolling_duty_cycle(&self) -> f64 {
        let tot: u64 = self.bins.values().map(|b| b.total_ticks).sum();
        let roll: u64 = self.bins.values().map(|b| b.rolling_ticks).sum();
        if tot == 0 {
            0.0
        } else {
            (roll as f64) / (tot as f64)
        }
    }

    pub fn to_csv(&self) -> String {
        let mut s = String::from(
            "chunk,ticks,standing,airborne,rolling,elevated,lane_switches,fork_blocks,coins,near_misses,crashes\n",
        );
        for b in self.bins.values() {
            s.push_str(&format!(
                "{},{},{},{},{},{},{},{},{},{},{}\n",
                b.chunk_index,
                b.total_ticks,
                b.standing_ticks,
                b.airborne_ticks,
                b.rolling_ticks,
                b.elevated_ticks,
                b.lane_switches,
                b.fork_blocks,
                b.coins_collected,
                b.near_misses,
                b.crashes
            ));
        }
        s
    }
}
