use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_learned::{train_and_evaluate, LearnedPolicyAgent, LinearQBaseline, LinearBaselineAgent};
use tr_math::{mann_whitney_u_test, MannWhitneyReport};
use tr_obs::{render_pixel_frame, LatencyBuffer, StructuredObs};
use tr_planner::{
    BranchBoundConfig, BranchBoundPlanner, CenterBaseline, DpCorridorSolver, DpSolverConfig,
    GreedyReflexBaseline, MctsConfig, MctsSafetyPlanner, ObservationAgent, PixelFrameAgent,
    PlannerConfig, SafeTimedPlanner,
};
use tr_world::{step_world, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

/// Aggregated policy performance across a multi-seed comparative benchmark matrix.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PolicyMatrixRow {
    pub policy_label: String,
    pub stratum: DifficultyStratum,
    pub seeds_run: usize,
    pub survival_rate: f64,
    pub mean_distance_m: f64,
    pub mean_coins: f64,
    pub mean_near_misses: f64,
    pub total_deaths: u64,
}

/// Complete cross-policy benchmark matrix comparing classical, MCTS, DP, BnB, learned, and pixel agents.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComparativeBenchMatrix {
    pub seed_base: u64,
    pub chunks_per_seed: u64,
    pub rows: Vec<PolicyMatrixRow>,
    pub collect_vs_greedy_distance_mw: MannWhitneyReport,
}

impl ComparativeBenchMatrix {
    pub fn to_markdown(&self) -> String {
        let mut s = String::from(
            "| Policy | Stratum | Seeds | Survival (%) | Mean Distance (m) | Mean Coins | Deaths |\n| --- | --- | ---: | ---: | ---: | ---: | ---: |\n",
        );
        for r in &self.rows {
            s.push_str(&format!(
                "| `{}` | `{}` | {} | {:.1}% | {:.1} | {:.1} | {} |\n",
                r.policy_label,
                r.stratum.as_str(),
                r.seeds_run,
                r.survival_rate * 100.0,
                r.mean_distance_m,
                r.mean_coins,
                r.total_deaths
            ));
        }
        s.push_str(&format!(
            "\nMann-Whitney U (SurviveCollect vs GreedyReflex distance): U={:.1}, p={:.4}, d={:.2}\n",
            self.collect_vs_greedy_distance_mw.u_statistic,
            self.collect_vs_greedy_distance_mw.p_value_approx,
            self.collect_vs_greedy_distance_mw.effect_size_cohen_d
        ));
        s
    }
}

fn eval_single_seed_agent(
    seed: u64,
    stratum: DifficultyStratum,
    chunks: u64,
    agent: &mut dyn ObservationAgent,
    is_pixel: bool,
    config: &WorldConfig,
) -> (bool, f64, u64, u64) {
    let gen = ChunkGenerator::new(seed, stratum, config.clone());
    let mut w = WorldState::new(seed, stratum, ThemeVariant::MagRailSector9, config.clone());
    let mut lat = LatencyBuffer::new(config.control_latency_ticks);
    let mut pix_agent = PixelFrameAgent::default();
    let target_z = (chunks as f64) * config.chunk_length_m;
    let max_ticks = chunks * 180;

    for _ in 0..max_ticks {
        if !w.player.alive || w.player.pos.z >= target_z {
            break;
        }
        gen.ensure_horizon(&mut w);
        let act = if is_pixel {
            let frame = render_pixel_frame(&w);
            pix_agent
                .decide_from_pixels(
                    &frame,
                    w.player.pos,
                    w.player.vel,
                    w.player.current_lane,
                    w.player.target_lane,
                    w.player.switch_start_x,
                    w.player.lane_transition_ticks_rem,
                    w.player.posture,
                    w.player.roll_ticks_rem,
                    w.player.grounded,
                    w.player.coyote_ticks_rem,
                    lat.pending(),
                    config,
                )
                .action
        } else {
            let obs = StructuredObs::extract(&w, lat.pending()).expect("valid obs");
            agent.decide(&obs, config).action
        };
        let applied = lat.push_and_pop(act);
        step_world(&mut w, applied);
        w.prune_behind();
    }

    (
        w.player.alive,
        w.player.distance_m,
        w.player.coins_collected,
        w.player.near_misses,
    )
}

/// Executes the full multi-policy comparative matrix and writes Markdown + JSON artifacts.
pub fn run_comparative_bench_matrix(
    seed_base: u64,
    num_seeds: usize,
    chunks: u64,
    out_dir: &Path,
) -> Result<ComparativeBenchMatrix, String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let cfg = WorldConfig::default();

    let train_rep = train_and_evaluate(42, &[101, 102], 201, &[901, 902, 903], 5, 4, &cfg);
    let ridge = LinearQBaseline::fit_closed_form(&[101, 102], 201, 0.5, &cfg)?;

    let strata = [DifficultyStratum::Standard, DifficultyStratum::DualFeasible];
    let policies = [
        "survive-collect",
        "survive-avoid-coins",
        "branch-bound",
        "dp-corridor",
        "mcts-safety",
        "learned-mlp",
        "linear-q",
        "pixel-planner",
        "greedy-reflex",
        "center-baseline",
    ];

    let mut rows = Vec::new();
    let mut collect_dists = Vec::new();
    let mut greedy_dists = Vec::new();

    for stratum in strata {
        for &label in &policies {
            let mut survived = 0usize;
            let mut sum_dist = 0.0f64;
            let mut sum_coins = 0u64;
            let mut sum_nm = 0u64;
            let mut deaths = 0u64;

            for i in 0..num_seeds.max(1) {
                let seed = seed_base.wrapping_add(i as u64);
                let mut boxed: Box<dyn ObservationAgent> = match label {
                    "survive-collect" => {
                        Box::new(SafeTimedPlanner::new(PlannerConfig::survive_collect()))
                    }
                    "survive-avoid-coins" => {
                        Box::new(SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins()))
                    }
                    "branch-bound" => Box::new(BranchBoundPlanner::new(BranchBoundConfig::default())),
                    "dp-corridor" => Box::new(DpCorridorSolver::new(DpSolverConfig::default())),
                    "mcts-safety" => Box::new(MctsSafetyPlanner::new(MctsConfig::default())),
                    "learned-mlp" => Box::new(LearnedPolicyAgent::new(train_rep.artifact.weights.clone())),
                    "linear-q" => Box::new(LinearBaselineAgent::new(ridge.clone())),
                    "greedy-reflex" => Box::new(GreedyReflexBaseline),
                    _ => Box::new(CenterBaseline),
                };

                let is_pix = label == "pixel-planner";
                let (ok, dist, coins, nm) =
                    eval_single_seed_agent(seed, stratum, chunks, boxed.as_mut(), is_pix, &cfg);
                if ok {
                    survived += 1;
                } else {
                    deaths += 1;
                }
                sum_dist += dist;
                sum_coins += coins;
                sum_nm += nm;

                if label == "survive-collect" {
                    collect_dists.push(dist);
                } else if label == "greedy-reflex" {
                    greedy_dists.push(dist);
                }
            }

            let n = num_seeds.max(1) as f64;
            rows.push(PolicyMatrixRow {
                policy_label: label.to_string(),
                stratum,
                seeds_run: num_seeds.max(1),
                survival_rate: (survived as f64) / n,
                mean_distance_m: sum_dist / n,
                mean_coins: (sum_coins as f64) / n,
                mean_near_misses: (sum_nm as f64) / n,
                total_deaths: deaths,
            });
        }
    }

    let mw = mann_whitney_u_test(&collect_dists, &greedy_dists);
    let matrix = ComparativeBenchMatrix {
        seed_base,
        chunks_per_seed: chunks,
        rows,
        collect_vs_greedy_distance_mw: mw,
    };

    fs::write(
        out_dir.join("bench_matrix.json"),
        serde_json::to_vec_pretty(&matrix).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    fs::write(out_dir.join("bench_matrix.md"), matrix.to_markdown())
        .map_err(|e| e.to_string())?;

    Ok(matrix)
}
