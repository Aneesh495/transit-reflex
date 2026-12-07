use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_obs::{LatencyBuffer, StructuredObs};
use tr_world::{
    step_world, CoinOpportunityAudit, DifficultyStratum, ThemeVariant, WorldConfig, WorldState,
};

use crate::oracle::{PrivilegedOracle, RouteComparisonReport};
use crate::policy::{ObservationAgent, OracleEvaluator};
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Regret breakdown comparing an observation-limited agent against the un-occluded
/// zero-latency `PrivilegedOracle` on identical seeds.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RegretAttributionReport {
    pub seed: u64,
    pub stratum: DifficultyStratum,
    pub chunks_target: u64,
    pub agent_name: String,
    pub agent_survived: bool,
    pub oracle_survived: bool,
    pub agent_coins: u64,
    pub oracle_coins: u64,
    pub coin_regret: i64,
    pub agent_ticks: u64,
    pub oracle_ticks: u64,
    pub occlusion_ticks_encountered: u64,
    pub fallback_ticks_triggered: u64,
}

/// Runs `SurviveCollect` and `SurviveAvoidCoins` side-by-side on the exact same seed,
/// recording divergence ticks, safety slack margins, and conflict detections.
pub fn compare_collect_vs_avoid(
    seed: u64,
    stratum: DifficultyStratum,
    chunks: u64,
    config: &WorldConfig,
) -> RouteComparisonReport {
    let gen = ChunkGenerator::new(seed, stratum, config.clone());
    let mut w_collect = WorldState::new(seed, stratum, ThemeVariant::MagRailSector9, config.clone());
    let mut w_avoid = WorldState::new(seed, stratum, ThemeVariant::MagRailSector9, config.clone());
    let mut lat_c = LatencyBuffer::new(config.control_latency_ticks);
    let mut lat_a = LatencyBuffer::new(config.control_latency_ticks);
    let mut p_c = SafeTimedPlanner::new(PlannerConfig::survive_collect());
    let mut p_a = SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins());

    let target_z = (chunks as f64) * config.chunk_length_m;
    let mut min_slack_c = f64::INFINITY;
    let mut min_slack_a = f64::INFINITY;
    let mut divergence_ticks = Vec::new();
    let mut conflicts = 0usize;

    let max_ticks = chunks * 300;
    for _ in 0..max_ticks {
        if (!w_collect.player.alive || w_collect.player.pos.z >= target_z)
            && (!w_avoid.player.alive || w_avoid.player.pos.z >= target_z)
        {
            break;
        }
        let mut act_c = tr_world::Action::None;
        let mut act_a = tr_world::Action::None;

        if w_collect.player.alive && w_collect.player.pos.z < target_z {
            gen.ensure_horizon(&mut w_collect);
            let obs_c = StructuredObs::extract(&w_collect, lat_c.pending()).unwrap();
            let dec_c = p_c.decide(&obs_c, config);
            min_slack_c = min_slack_c.min(dec_c.safe_action_slack_secs);
            act_c = dec_c.action;
            let app_c = lat_c.push_and_pop(act_c);
            step_world(&mut w_collect, app_c);
            w_collect.prune_behind();
        }
        if w_avoid.player.alive && w_avoid.player.pos.z < target_z {
            gen.ensure_horizon(&mut w_avoid);
            let obs_a = StructuredObs::extract(&w_avoid, lat_a.pending()).unwrap();
            let dec_a = p_a.decide(&obs_a, config);
            min_slack_a = min_slack_a.min(dec_a.safe_action_slack_secs);
            if dec_a.coin_conflict_detected {
                conflicts += 1;
            }
            act_a = dec_a.action;
            let app_a = lat_a.push_and_pop(act_a);
            step_world(&mut w_avoid, app_a);
            w_avoid.prune_behind();
        }

        if act_c != act_a && divergence_ticks.len() < 128 {
            divergence_ticks.push(w_collect.clock.tick.max(w_avoid.clock.tick));
        }
    }

    RouteComparisonReport {
        seed,
        chunks,
        collect_survived: w_collect.player.alive && w_collect.player.pos.z >= target_z,
        avoid_survived: w_avoid.player.alive && w_avoid.player.pos.z >= target_z,
        collect_coins: w_collect.player.coins_collected,
        avoid_coins: w_avoid.player.coins_collected,
        collect_min_slack_secs: if min_slack_c.is_finite() { min_slack_c } else { 0.0 },
        avoid_min_slack_secs: if min_slack_a.is_finite() { min_slack_a } else { 0.0 },
        divergence_ticks,
        avoid_conflicts_detected: conflicts,
    }
}

/// Evaluates regret of an observation-limited agent relative to the `PrivilegedOracle`.
pub fn measure_oracle_regret(
    seed: u64,
    stratum: DifficultyStratum,
    chunks: u64,
    config: &WorldConfig,
    agent: &mut dyn ObservationAgent,
) -> (RegretAttributionReport, CoinOpportunityAudit) {
    let gen = ChunkGenerator::new(seed, stratum, config.clone());
    let mut w_agent = WorldState::new(seed, stratum, ThemeVariant::MagRailSector9, config.clone());
    let mut w_oracle = WorldState::new(seed, stratum, ThemeVariant::MagRailSector9, config.clone());
    let mut lat = LatencyBuffer::new(config.control_latency_ticks);
    let mut oracle = PrivilegedOracle::default();

    let target_z = (chunks as f64) * config.chunk_length_m;
    let max_ticks = chunks * 300;
    let mut occ_ticks = 0u64;
    let mut fb_ticks = 0u64;

    for _ in 0..max_ticks {
        if !w_agent.player.alive || w_agent.player.pos.z >= target_z {
            break;
        }
        gen.ensure_horizon(&mut w_agent);
        let obs = StructuredObs::extract(&w_agent, lat.pending()).unwrap();
        if obs.occluded_count > 0 {
            occ_ticks += 1;
        }
        let dec = agent.decide(&obs, config);
        if dec.used_fallback {
            fb_ticks += 1;
        }
        let app = lat.push_and_pop(dec.action);
        step_world(&mut w_agent, app);
        w_agent.prune_behind();
    }

    for _ in 0..max_ticks {
        if !w_oracle.player.alive || w_oracle.player.pos.z >= target_z {
            break;
        }
        gen.ensure_horizon(&mut w_oracle);
        let dec = oracle.decide_oracle(&w_oracle);
        step_world(&mut w_oracle, dec.action);
        w_oracle.prune_behind();
    }

    // Audit total coin opportunities across the traversed chunks.
    let mut opp = CoinOpportunityAudit::default();
    for idx in 0..chunks {
        let ch = gen.next_certified_chunk(idx, (idx as f64) * config.chunk_length_m);
        let a = CoinOpportunityAudit::audit_coins(&ch.coins, &ch.obstacles);
        opp.total_coins += a.total_coins;
        opp.safely_reachable_coins += a.safely_reachable_coins;
        opp.avoidable_coins += a.avoidable_coins;
        opp.conflict_coins += a.conflict_coins;
    }

    let rep = RegretAttributionReport {
        seed,
        stratum,
        chunks_target: chunks,
        agent_name: agent.mode().as_str().to_string(),
        agent_survived: w_agent.player.alive && w_agent.player.pos.z >= target_z,
        oracle_survived: w_oracle.player.alive && w_oracle.player.pos.z >= target_z,
        agent_coins: w_agent.player.coins_collected,
        oracle_coins: w_oracle.player.coins_collected,
        coin_regret: (w_oracle.player.coins_collected as i64)
            - (w_agent.player.coins_collected as i64),
        agent_ticks: w_agent.player.survival_ticks,
        oracle_ticks: w_oracle.player.survival_ticks,
        occlusion_ticks_encountered: occ_ticks,
        fallback_ticks_triggered: fb_ticks,
    };
    (rep, opp)
}
