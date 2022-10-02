use tr_gen::ChunkGenerator;
use tr_obs::{render_pixel_frame, LatencyBuffer, StructuredObs};
use tr_planner::{
    action_matches_escape_lane, analyze_coin_opportunity_dag, benchmark_planner_decision_latency,
    build_lane_arrival_schedule, compare_collect_vs_avoid, compute_action_pareto_front, compute_corridor_coin_heatmap,
    compute_corridor_horizon_certificate, evaluate_pareto_frontier, measure_oracle_regret,
    obstacle_arrival_interval_secs, BranchBoundConfig, BranchBoundPlanner, CbfSafetyShield, ContingencyMpcPlanner,
    CvarRiskPlanner, DpCorridorSolver, DpSolverConfig, GreedyReflexBaseline, MctsConfig,
    MctsSafetyPlanner, ObservationAgent, OracleEvaluator, PixelFrameAgent, PlannerConfig,
    PolicyMode, PrivilegedOracle, SafeTimedPlanner,
};
use tr_world::{step_world, Action, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

fn run_seed_with_agent(
    seed: u64,
    stratum: DifficultyStratum,
    chunks: u64,
    agent: &mut dyn ObservationAgent,
) -> (bool, u64, u64, f64) {
    let cfg = WorldConfig::default();
    let gen = ChunkGenerator::new(seed, stratum, cfg.clone());
    let mut world = WorldState::new(seed, stratum, ThemeVariant::MagRailSector9, cfg.clone());
    let mut lat = LatencyBuffer::new(cfg.control_latency_ticks);
    let target_z = (chunks as f64) * cfg.chunk_length_m;
    let mut min_slack = f64::INFINITY;

    while world.player.alive && world.player.pos.z < target_z && world.clock.tick < 20_000 {
        gen.ensure_horizon(&mut world);
        let obs = StructuredObs::extract(&world, lat.pending()).unwrap();
        let dec = agent.decide(&obs, &cfg);
        min_slack = min_slack.min(dec.safe_action_slack_secs);
        let applied = lat.push_and_pop(dec.action);
        step_world(&mut world, applied);
        if !world.player.alive {
            let chunk_idx = (world.player.pos.z / cfg.chunk_length_m) as u64;
            let pat = gen.select_pattern(chunk_idx);
            eprintln!(
                "CRASH seed={} mode={:?} chunk={} pattern={:?} tick={} pos={:?} crash={:?} obs_cnt={} occ={}",
                seed,
                agent.mode(),
                chunk_idx,
                pat,
                world.clock.tick,
                world.player.pos,
                world.player.crash,
                obs.obstacles.len(),
                obs.occluded_count
            );
        }
        world.prune_behind();
    }

    (
        world.player.alive && world.player.pos.z >= target_z,
        world.player.coins_collected,
        world.player.survival_ticks,
        min_slack,
    )
}

#[test]
fn survive_collect_and_survive_avoid_both_clear_dual_feasible_chunks() {
    let mut collect = SafeTimedPlanner::new(PlannerConfig::survive_collect());
    let mut avoid = SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins());

    let (c_ok, c_coins, _, c_slack) =
        run_seed_with_agent(20261206, DifficultyStratum::DualFeasible, 10, &mut collect);
    let (a_ok, a_coins, _, a_slack) =
        run_seed_with_agent(20261206, DifficultyStratum::DualFeasible, 10, &mut avoid);

    assert!(c_ok, "collector must survive all 10 dual-feasible chunks");
    assert!(a_ok, "avoidance agent must survive all 10 dual-feasible chunks");
    assert!(c_coins > 0, "collector should collect coins when feasible");
    assert_eq!(a_coins, 0, "avoidance agent must achieve zero coin contact");
    assert!(c_slack >= 0.0 && a_slack >= 0.0);
}

#[test]
fn survive_collect_survives_adversarial_stratum() {
    let mut collect = SafeTimedPlanner::new(PlannerConfig::survive_collect());
    let (ok, _, ticks, _) =
        run_seed_with_agent(777, DifficultyStratum::Adversarial, 10, &mut collect);
    assert!(ok, "safe timed planner must survive adversarial chunks");
    assert!(ticks > 500);
}

#[test]
fn privileged_oracle_is_disqualified_from_observation_scoring() {
    assert!(!PolicyMode::PrivilegedOracle.is_scoring_eligible());
    assert!(PolicyMode::SurviveCollect.is_scoring_eligible());
    assert!(PolicyMode::SurviveAvoidCoins.is_scoring_eligible());

    let cfg = WorldConfig::default();
    let w = WorldState::new(1, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg);
    let mut oracle = PrivilegedOracle::default();
    let dec = oracle.decide_oracle(&w);
    assert_eq!(dec.mode, PolicyMode::PrivilegedOracle);
}

#[test]
fn pixel_frame_agent_navigates_purely_from_rendered_pixels() {
    let cfg = WorldConfig::default();
    let gen = ChunkGenerator::new(20261206, DifficultyStratum::Calm, cfg.clone());
    let mut world = WorldState::new(
        20261206,
        DifficultyStratum::Calm,
        ThemeVariant::MagRailSector9,
        cfg.clone(),
    );
    let mut lat = LatencyBuffer::new(cfg.control_latency_ticks);
    let mut agent = PixelFrameAgent::default();

    for _ in 0..360 {
        gen.ensure_horizon(&mut world);
        let frame = render_pixel_frame(&world);
        let dec = agent.decide_from_pixels(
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
            &cfg,
        );
        assert_eq!(dec.mode, PolicyMode::PixelPlanner);
        let applied = lat.push_and_pop(dec.action);
        step_world(&mut world, applied);
        if !world.player.alive {
            eprintln!("PIXEL CRASH tick={} pos={:?} crash={:?}", world.clock.tick, world.player.pos, world.player.crash);
            break;
        }
        world.prune_behind();
    }

    assert!(world.player.survival_ticks >= 240, "pixel agent should navigate calm corridor cleanly (got {} ticks)", world.player.survival_ticks);
}

#[test]
fn route_comparator_and_regret_attribution_run_cleanly() {
    let cfg = WorldConfig::default();
    let cmp = compare_collect_vs_avoid(20261206, DifficultyStratum::DualFeasible, 4, &cfg);
    assert!(cmp.collect_survived);
    assert!(cmp.avoid_survived);
    assert_eq!(cmp.avoid_coins, 0);
    assert!(cmp.collect_coins > 0);

    let mut agent = SafeTimedPlanner::new(PlannerConfig::survive_collect());
    let (reg, opp) = measure_oracle_regret(20261206, DifficultyStratum::DualFeasible, 4, &cfg, &mut agent);
    assert!(reg.agent_survived, "agent must survive (reg={:?})", reg);
    assert!(reg.oracle_survived, "oracle must survive (reg={:?})", reg);
    assert!(opp.safely_reachable_coins > 0);

    let mut safe_check = SafeTimedPlanner::new(PlannerConfig::survive_collect());
    let (sc_ok, _, _, _) =
        run_seed_with_agent(777, DifficultyStratum::Standard, 4, &mut safe_check);
    assert!(sc_ok, "safe planner must clear seed 777 standard");

    let mut shielded = CbfSafetyShield::new(GreedyReflexBaseline, 0.15);
    let (s_ok, _, _, _) =
        run_seed_with_agent(777, DifficultyStratum::Standard, 4, &mut shielded);
    assert!(s_ok, "CBF shield should protect greedy baseline");
    assert!(shielded.diagnostics().total_decisions > 0);
    assert!(obstacle_arrival_interval_secs(0.0, 20.0, 30.0, 32.0, -10.0).is_some());

    let w_sched = WorldState::new(9, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg.clone());
    let obs_sched = StructuredObs::extract(&w_sched, vec![]).unwrap();
    let sched = build_lane_arrival_schedule(&obs_sched, &cfg, 1.0);
    assert_eq!(sched.windows_by_lane.len(), 3);
    let pf = evaluate_pareto_frontier(&obs_sched, &cfg, PlannerConfig::survive_collect(), Action::None);
    assert!(!pf.candidates.is_empty());

    let mut mcts = MctsSafetyPlanner::new(MctsConfig::default());
    let (m_ok, _, m_ticks, _) = run_seed_with_agent(77, DifficultyStratum::Calm, 4, &mut mcts);
    assert!(m_ok && m_ticks > 200);

    let dag = analyze_coin_opportunity_dag(&obs_sched, &cfg);
    assert!(dag.nodes.is_empty() || dag.max_reachable_coin_chain > 0);
    let mut dp_solver = DpCorridorSolver::new(DpSolverConfig::default());
    let (dp_ok, _, dp_ticks, _) = run_seed_with_agent(77, DifficultyStratum::Standard, 4, &mut dp_solver);
    assert!(dp_ok && dp_ticks > 200);

    let horizon_cert = compute_corridor_horizon_certificate(&obs_sched, &cfg);
    assert!(horizon_cert.min_reaction_distance_m > 0.0);
    assert_eq!(horizon_cert.lane_blocked_count.len(), 3);
    let mut matches_any = false;
    for a in Action::ALL {
        if action_matches_escape_lane(a, obs_sched.target_lane, horizon_cert.recommended_escape_lane) {
            matches_any = true;
        }
    }
    assert!(matches_any);

    let mut bnb = BranchBoundPlanner::new(BranchBoundConfig::default());
    let (bnb_ok, _, bnb_ticks, _) = run_seed_with_agent(77, DifficultyStratum::Standard, 4, &mut bnb);
    assert!(bnb_ok && bnb_ticks > 200);
    assert!(bnb.last_stats.is_some());

    let mut cmpc = ContingencyMpcPlanner::new(false);
    let (cm_ok, _, cm_ticks, _) = run_seed_with_agent(77, DifficultyStratum::Standard, 4, &mut cmpc);
    assert!(cm_ok && cm_ticks > 200);
    assert!(cmpc.last_trace.is_some());

    let mut cvar = CvarRiskPlanner::new(false, 0.4);
    let (cv_ok, _, cv_ticks, _) = run_seed_with_agent(77, DifficultyStratum::Standard, 4, &mut cvar);
    assert!(cv_ok && cv_ticks > 200);
    assert!(cvar.last_trace.is_some());

    let pfront = compute_action_pareto_front(&obs_sched, &cfg, Action::None, false);
    assert!(!pfront.points.is_empty() && pfront.front_zero_count > 0);

    let hm = compute_corridor_coin_heatmap(&obs_sched, 12, false, &cfg);
    assert_eq!(hm.cells.len(), 36);

    let lat_rep = benchmark_planner_decision_latency(&obs_sched, 5, &cfg);
    assert_eq!(lat_rep.entries.len(), 5);
}
