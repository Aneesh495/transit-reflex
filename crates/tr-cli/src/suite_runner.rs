use std::fs;
use std::path::Path;

use serde::Serialize;
use tr_gen::ChunkGenerator;
use tr_math::{mann_whitney_u_test, paired_bootstrap_diff_ci, BinomialConfidence, MannWhitneyReport};
use tr_obs::{render_pixel_frame, LatencyBuffer, StructuredObs};
use tr_planner::{
    CenterBaseline, GreedyReflexBaseline, ObservationAgent, PixelFrameAgent, PlannerConfig,
    PolicyMode, SafeTimedPlanner,
};
use tr_world::{step_world, CoinOpportunityAudit, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

/// Per-policy stratified multi-seed evaluation rollup with 95% confidence bounds.
#[derive(Debug, Clone, Serialize)]
pub struct PolicySuiteRow {
    pub policy: String,
    pub stratum: DifficultyStratum,
    pub seeds_run: usize,
    pub survival_rate: BinomialConfidence,
    pub mean_coins: f64,
    pub mean_opportunity_fraction: f64,
    pub mean_min_slack_secs: f64,
}

/// Complete comparative suite report comparing classical planners, baselines, and pixel agents.
#[derive(Debug, Clone, Serialize)]
pub struct RegressionSuiteReport {
    pub rows: Vec<PolicySuiteRow>,
    pub collect_vs_greedy_mw: MannWhitneyReport,
    pub collect_vs_center_coin_diff_ci: (f64, f64, f64),
}

fn eval_single_seed(
    seed: u64,
    stratum: DifficultyStratum,
    chunks: u64,
    mode: PolicyMode,
    cfg: &WorldConfig,
) -> (bool, u64, u64, f64) {
    let gen = ChunkGenerator::new(seed, stratum, cfg.clone());
    let mut world = WorldState::new(seed, stratum, ThemeVariant::MagRailSector9, cfg.clone());
    let mut lat = LatencyBuffer::new(cfg.control_latency_ticks);
    let target_z = (chunks as f64) * cfg.chunk_length_m;
    let mut min_slack = f64::INFINITY;

    let mut collect_planner = SafeTimedPlanner::new(PlannerConfig::survive_collect());
    let mut avoid_planner = SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins());
    let mut pixel_agent = PixelFrameAgent::default();
    let mut greedy = GreedyReflexBaseline;
    let mut center = CenterBaseline;

    while world.player.alive && world.player.pos.z < target_z && world.clock.tick < chunks * 320 {
        gen.ensure_horizon(&mut world);
        let obs = StructuredObs::extract(&world, lat.pending()).unwrap();
        let dec = match mode {
            PolicyMode::SurviveAvoidCoins => avoid_planner.decide(&obs, cfg),
            PolicyMode::GreedyReflex => greedy.decide(&obs, cfg),
            PolicyMode::CenterBaseline => center.decide(&obs, cfg),
            PolicyMode::PixelPlanner => {
                let frame = render_pixel_frame(&world);
                pixel_agent.decide_from_pixels(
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
            }
            _ => collect_planner.decide(&obs, cfg),
        };
        min_slack = min_slack.min(dec.safe_action_slack_secs);
        let applied = lat.push_and_pop(dec.action);
        step_world(&mut world, applied);
        world.prune_behind();
    }

    let mut reach = 0u64;
    for idx in 0..chunks {
        let ch = gen.next_certified_chunk(idx, (idx as f64) * cfg.chunk_length_m);
        reach += CoinOpportunityAudit::audit_coins(&ch.coins, &ch.obstacles).safely_reachable_coins;
    }

    (
        world.player.alive && world.player.pos.z >= target_z,
        world.player.coins_collected,
        reach,
        if min_slack.is_finite() { min_slack } else { 0.0 },
    )
}

/// Executes stratified multi-seed comparison across policies, writing JSON & CSV tables to `out_dir`.
pub fn run_comparative_suite(
    seed_base: u64,
    num_seeds: usize,
    chunks: u64,
    out_dir: &Path,
) -> Result<RegressionSuiteReport, String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let cfg = WorldConfig::default();
    let policies = [
        PolicyMode::SurviveCollect,
        PolicyMode::SurviveAvoidCoins,
        PolicyMode::GreedyReflex,
        PolicyMode::CenterBaseline,
        PolicyMode::PixelPlanner,
    ];
    let strata = [DifficultyStratum::DualFeasible, DifficultyStratum::Standard];

    let mut rows = Vec::new();
    let mut collect_coins_vec = Vec::new();
    let mut greedy_coins_vec = Vec::new();
    let mut center_coins_vec = Vec::new();

    for &stratum in &strata {
        for &pol in &policies {
            let mut surv = 0u64;
            let mut sum_coins = 0.0_f64;
            let mut sum_opp = 0.0_f64;
            let mut sum_slack = 0.0_f64;

            for i in 0..num_seeds {
                let seed = seed_base + (i as u64) * 37;
                let (ok, coins, reach, slack) = eval_single_seed(seed, stratum, chunks, pol, &cfg);
                if ok {
                    surv += 1;
                }
                sum_coins += coins as f64;
                sum_opp += CoinOpportunityAudit::collection_fraction(coins, reach);
                sum_slack += slack;
                if stratum == DifficultyStratum::Standard {
                    match pol {
                        PolicyMode::SurviveCollect => collect_coins_vec.push(coins as f64),
                        PolicyMode::GreedyReflex => greedy_coins_vec.push(coins as f64),
                        PolicyMode::CenterBaseline => center_coins_vec.push(coins as f64),
                        _ => {}
                    }
                }
            }

            let nf = (num_seeds.max(1)) as f64;
            rows.push(PolicySuiteRow {
                policy: pol.as_str().to_string(),
                stratum,
                seeds_run: num_seeds,
                survival_rate: BinomialConfidence::wilson_95(surv, num_seeds as u64),
                mean_coins: sum_coins / nf,
                mean_opportunity_fraction: sum_opp / nf,
                mean_min_slack_secs: sum_slack / nf,
            });
        }
    }

    let mw = mann_whitney_u_test(&collect_coins_vec, &greedy_coins_vec);
    let diff_ci = paired_bootstrap_diff_ci(&collect_coins_vec, &center_coins_vec, 400, seed_base);
    let rep = RegressionSuiteReport {
        rows,
        collect_vs_greedy_mw: mw,
        collect_vs_center_coin_diff_ci: diff_ci,
    };

    fs::write(
        out_dir.join("comparative_suite.json"),
        serde_json::to_vec_pretty(&rep).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    Ok(rep)
}
