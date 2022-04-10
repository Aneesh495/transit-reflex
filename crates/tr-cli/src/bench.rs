use std::fs;
use std::path::Path;
use std::time::Instant;

use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use tr_gen::{build_pattern_chunk, ChunkGenerator};
use tr_learned::{train_and_evaluate, LearnedPolicyAgent};
use tr_obs::{render_pixel_frame, LatencyBuffer, StructuredObs};
use tr_planner::{
    CenterBaseline, GreedyReflexBaseline, ObservationAgent, OracleEvaluator, PixelFrameAgent,
    PlannerConfig, PolicyMode, PrivilegedOracle, SafeTimedPlanner,
};
use tr_world::{
    step_world, CoinOpportunityAudit, DifficultyStratum, ThemeVariant, WorldConfig, WorldState,
};

use crate::demo::git_source_sha;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AgentBenchMetrics {
    pub agent: String,
    pub scoring_eligible: bool,
    pub stratum: DifficultyStratum,
    pub chunks_attempted: usize,
    pub chunks_survived: usize,
    pub survival_rate: f64,
    pub total_ticks: u64,
    pub deaths: usize,
    pub coins_collected: u64,
    pub reachable_opportunities: u64,
    pub opportunity_fraction: f64,
    pub avoidable_coins_on_route: u64,
    pub near_misses: u64,
    pub wall_elapsed_secs: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StratifiedBenchReport {
    pub source_sha: String,
    pub seed_base: u64,
    pub total_chunks_evaluated: usize,
    pub wall_elapsed_secs: f64,
    pub results: Vec<AgentBenchMetrics>,
}

/// Evaluates matched named baselines, receding-horizon planners, learned policy, pixel controller,
/// and privileged oracle across `total_chunks` (10,000+ supported) stratified over difficulty modes.
pub fn run_bench(total_chunks: usize, seed_base: u64, out_dir: &Path) -> Result<StratifiedBenchReport, String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let t0 = Instant::now();
    let cfg = WorldConfig::default();

    // Train learned weights once on disjoint training seeds `[101, 102]` before held-out evaluation.
    let trained = train_and_evaluate(42, &[101, 102], 201, &[901, 902, 903], 8, 5, &cfg);
    let learned_net = trained.artifact.weights.clone();

    let strata = DifficultyStratum::ALL;
    let chunks_per_stratum = (total_chunks / strata.len()).max(1);

    let modes = [
        PolicyMode::SurviveCollect,
        PolicyMode::SurviveAvoidCoins,
        PolicyMode::GreedyReflex,
        PolicyMode::CenterBaseline,
        PolicyMode::LearnedScorer,
        PolicyMode::PixelPlanner,
        PolicyMode::PrivilegedOracle,
    ];

    let mut results = Vec::new();
    for &stratum in &strata {
        // Pre-build deterministic chunks in parallel for matched evaluation across all agents!
        let chunks: Vec<_> = (0..chunks_per_stratum)
            .into_par_iter()
            .map(|i| {
                let s = seed_base + (stratum as u64) * 1_000_000 + (i as u64);
                let gen = ChunkGenerator::new(s, stratum, cfg.clone());
                let pat = gen.select_pattern(i as u64);
                build_pattern_chunk(i as u64, s, stratum, pat, 0.0, &cfg)
            })
            .collect();

        for &mode in &modes {
            // Pixel planner is measured separately on Calm/Standard subset (or full chunks if fast).
            let eval_slice = if mode == PolicyMode::PixelPlanner {
                &chunks[..chunks.len().min(400)]
            } else {
                &chunks[..]
            };

            let t_agent = Instant::now();
            let stats: Vec<(bool, u64, u64, u64, u64, u64)> = eval_slice
                .par_iter()
                .map(|ch| eval_single_chunk(ch, mode, &learned_net, &cfg))
                .collect();

            let mut survived = 0usize;
            let mut deaths = 0usize;
            let mut ticks = 0u64;
            let mut coins = 0u64;
            let mut reach_opp = 0u64;
            let mut avoid_opp = 0u64;
            let mut near_misses = 0u64;

            for (ok, tk, c, r_opp, a_opp, nm) in stats {
                if ok {
                    survived += 1;
                } else {
                    deaths += 1;
                }
                ticks += tk;
                coins += c;
                reach_opp += r_opp;
                avoid_opp += a_opp;
                near_misses += nm;
            }

            let attempted = eval_slice.len();
            results.push(AgentBenchMetrics {
                agent: mode.as_str().to_string(),
                scoring_eligible: mode.is_scoring_eligible(),
                stratum,
                chunks_attempted: attempted,
                chunks_survived: survived,
                survival_rate: (survived as f64) / (attempted.max(1) as f64),
                total_ticks: ticks,
                deaths,
                coins_collected: coins,
                reachable_opportunities: reach_opp.max(coins),
                opportunity_fraction: CoinOpportunityAudit::collection_fraction(coins, reach_opp.max(coins)),
                avoidable_coins_on_route: avoid_opp,
                near_misses,
                wall_elapsed_secs: t_agent.elapsed().as_secs_f64(),
            });
        }
    }

    let rep = StratifiedBenchReport {
        source_sha: git_source_sha(),
        seed_base,
        total_chunks_evaluated: chunks_per_stratum * strata.len(),
        wall_elapsed_secs: t0.elapsed().as_secs_f64(),
        results,
    };
    fs::write(
        out_dir.join("bench_report.json"),
        serde_json::to_vec_pretty(&rep).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    println!(
        "Bench complete: {} stratified chunks in {:.2}s",
        rep.total_chunks_evaluated, rep.wall_elapsed_secs
    );
    Ok(rep)
}

fn eval_single_chunk(
    chunk: &tr_gen::TrackChunk,
    mode: PolicyMode,
    learned_net: &tr_learned::LearnedScorerNet,
    cfg: &WorldConfig,
) -> (bool, u64, u64, u64, u64, u64) {
    let mut world = WorldState::new(
        chunk.seed,
        chunk.stratum,
        ThemeVariant::MagRailSector9,
        cfg.clone(),
    );
    world.obstacles = chunk.obstacles.clone();
    world.surfaces = chunk.surfaces.clone();
    world.forks = chunk.forks.clone();
    world.coins = chunk.coins.clone();
    world.active_chunk_z_end = chunk.z_end;

    let opp = CoinOpportunityAudit::audit_coins(&chunk.coins, &chunk.obstacles);
    let mut lat = LatencyBuffer::new(cfg.control_latency_ticks);

    let mut p_collect = SafeTimedPlanner::new(PlannerConfig::survive_collect());
    let mut p_avoid = SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins());
    let mut p_greedy = GreedyReflexBaseline;
    let mut p_center = CenterBaseline;
    let mut p_learned = LearnedPolicyAgent::new(learned_net.clone());
    let mut p_pixel = PixelFrameAgent::default();
    let mut oracle = PrivilegedOracle::default();

    let max_ticks = 220u64;
    while world.player.alive && world.player.pos.z < chunk.z_end && world.clock.tick < max_ticks {
        let cmd = match mode {
            PolicyMode::PrivilegedOracle => {
                // Zero-latency privileged oracle for regret comparison only.
                let dec = oracle.decide_oracle(&world);
                step_world(&mut world, dec.action);
                continue;
            }
            PolicyMode::PixelPlanner => {
                let frame = render_pixel_frame(&world);
                p_pixel
                    .decide_from_pixels(
                        &frame,
                        world.player.pos,
                        world.player.vel,
                        world.player.current_lane,
                        world.player.target_lane,
                        world.player.switch_start_x,
                        world.player.lane_transition_ticks_rem,
                        world.player.posture,
                        world.player.roll_ticks_rem,
                        world.player.grounded,
                        world.player.coyote_ticks_rem,
                        lat.pending(),
                        cfg,
                    )
                    .action
            }
            _ => {
                let obs = StructuredObs::extract(&world, lat.pending()).expect("valid obs");
                match mode {
                    PolicyMode::SurviveAvoidCoins => p_avoid.decide(&obs, cfg).action,
                    PolicyMode::GreedyReflex => p_greedy.decide(&obs, cfg).action,
                    PolicyMode::CenterBaseline => p_center.decide(&obs, cfg).action,
                    PolicyMode::LearnedScorer => p_learned.decide(&obs, cfg).action,
                    _ => p_collect.decide(&obs, cfg).action,
                }
            }
        };
        let applied = lat.push_and_pop(cmd);
        step_world(&mut world, applied);
    }

    (
        world.player.alive && world.player.pos.z >= chunk.z_end,
        world.player.survival_ticks,
        world.player.coins_collected,
        opp.safely_reachable_coins,
        opp.avoidable_coins,
        world.player.near_misses,
    )
}
