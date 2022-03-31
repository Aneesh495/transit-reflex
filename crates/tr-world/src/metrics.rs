use serde::{Deserialize, Serialize};

use crate::entities::{CoinPlacementKind, FluxCoin, Obstacle, ObstacleKind};

/// Evaluates how many FluxCoins in a chunk or corridor window are safely reachable
/// (not overlapping a FullPillar or un-enterable barrier) vs avoidable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct CoinOpportunityAudit {
    pub total_coins: u64,
    pub safely_reachable_coins: u64,
    pub avoidable_coins: u64,
    pub conflict_coins: u64,
}

impl CoinOpportunityAudit {
    /// Audits a slice of coins against co-located obstacles to classify reachable & avoidable tokens.
    pub fn audit_coins(coins: &[FluxCoin], obstacles: &[Obstacle]) -> Self {
        let mut total = 0u64;
        let mut reachable = 0u64;
        let mut avoidable = 0u64;
        let mut conflict = 0u64;

        for c in coins {
            total += 1;
            let blocked_by_pillar = obstacles.iter().any(|o| {
                o.active
                    && o.kind == ObstacleKind::FullPillar
                    && o.lane == c.lane
                    && c.pos.z >= o.bounds.min.z - 0.5
                    && c.pos.z <= o.bounds.max.z + 0.5
            });
            if !blocked_by_pillar {
                reachable += 1;
            }
            match c.placement {
                CoinPlacementKind::OptionalSafe | CoinPlacementKind::RiskReward => {
                    avoidable += 1;
                }
                CoinPlacementKind::DualConflict => {
                    conflict += 1;
                }
            }
        }

        Self {
            total_coins: total,
            safely_reachable_coins: reachable,
            avoidable_coins: avoidable,
            conflict_coins: conflict,
        }
    }

    /// Fraction of safely reachable coin opportunities collected in `[0.0, 1.0]`.
    pub fn collection_fraction(collected: u64, reachable_opportunities: u64) -> f64 {
        if reachable_opportunities == 0 {
            0.0
        } else {
            ((collected as f64) / (reachable_opportunities as f64)).clamp(0.0, 1.0)
        }
    }
}
