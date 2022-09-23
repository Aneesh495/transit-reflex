use tr_learned::{
    collect_expert_dataset, compute_calibration, evaluate_rollout_gae_diagnostics,
    extract_features, run_dagger_refinement, run_feature_ablation_suite, run_hyperparam_sweep,
    run_seed_block_cross_validation, summarize_held_out_seeds, train_and_evaluate,
    train_distilled_student_with_uncertainty_guard, train_with_curriculum, FeatureShiftBaseline,
    HyperparamConfig, LearnedEnsembleAgent, LinearBaselineAgent, LinearQBaseline,
    OnlineCalibrationMonitor,
};
use tr_math::{Aabb3, Vec3};
use tr_obs::{LatencyBuffer, StructuredObs};
use tr_planner::ObservationAgent;
use tr_world::{DifficultyStratum, Lane, Obstacle, ObstacleKind, ThemeVariant, WorldConfig, WorldState};

#[test]
fn feature_extractor_has_zero_privileged_occluded_leakage() {
    let cfg = WorldConfig::default();
    let mut w1 = WorldState::new(10, DifficultyStratum::Adversarial, ThemeVariant::MagRailSector9, cfg.clone());
    w1.obstacles.push(Obstacle {
        id: 1,
        kind: ObstacleKind::ExpressTram,
        lane: Lane::CENTER,
        bounds: Aabb3::new(Vec3::new(-0.95, 0.0, 12.0), Vec3::new(0.95, 2.55, 22.0)),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: 0,
    });
    let mut w2 = w1.clone();
    // Add an occluded hurdle directly behind the ExpressTram in w2 only.
    w2.obstacles.push(Obstacle {
        id: 2,
        kind: ObstacleKind::LowHurdle,
        lane: Lane::CENTER,
        bounds: Aabb3::new(Vec3::new(-0.8, 0.0, 26.0), Vec3::new(0.8, 1.0, 26.7)),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: 0,
    });

    let buf = LatencyBuffer::new(cfg.control_latency_ticks);
    let obs1 = StructuredObs::extract(&w1, buf.pending()).unwrap();
    let obs2 = StructuredObs::extract(&w2, buf.pending()).unwrap();
    assert_eq!(extract_features(&obs1, &cfg), extract_features(&obs2, &cfg));
}

#[test]
fn adamw_training_logs_real_loss_reduction_and_evaluates_three_held_out_seeds() {
    let cfg = WorldConfig::default();
    let report = train_and_evaluate(
        42,
        &[101, 102],
        201,
        &[901, 902, 903],
        6,
        5,
        &cfg,
    );
    assert_eq!(report.artifact.training_log.len(), 6);
    assert_eq!(report.held_out_results.len(), 3);
    let first_loss = report.artifact.training_log.first().unwrap().train_loss;
    let last_loss = report.artifact.training_log.last().unwrap().train_loss;
    assert!(last_loss < first_loss, "optimizer must decrease training loss");

    let hold_samples = collect_expert_dataset(&[901], 3, &cfg);
    let cal = compute_calibration(&report.artifact.weights, &hold_samples);
    assert!(cal.expected_calibration_error >= 0.0 && cal.expected_calibration_error <= 1.0);
    let summary = summarize_held_out_seeds(&report.held_out_results);
    assert_eq!(summary.num_seeds, 3);

    let mut net = report.artifact.weights.clone();
    let (l0, l1, count) = run_dagger_refinement(&mut net, 505, 2, 4, &cfg);
    assert!(count > 50 && l1.is_finite() && l0.is_finite());

    let ab = run_feature_ablation_suite(11, 22, 4, &cfg);
    assert_eq!(ab.len(), 4);

    let mut ens = LearnedEnsembleAgent::train_bagged([&[11], &[12], &[13]], 4, &cfg);
    let w_ens = WorldState::new(33, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg.clone());
    let obs_ens = StructuredObs::extract(&w_ens, vec![]).unwrap();
    let dec = ens.decide(&obs_ens, &cfg);
    assert!(dec.safe_action_slack_secs >= 0.0);

    let ridge = LinearQBaseline::fit_closed_form(&[101, 102], 201, 0.5, &cfg).unwrap();
    assert!(ridge.train_accuracy > 0.3 && ridge.val_accuracy > 0.25);
    let mut lin_agent = LinearBaselineAgent::new(ridge);
    assert!(lin_agent.decide(&obs_ens, &cfg).safe_action_slack_secs >= 0.0);

    let curr = train_with_curriculum(42, 201, 3, &cfg);
    assert_eq!(curr.stages.len(), 3);
    assert!(curr.final_val_loss <= curr.initial_val_loss);

    let grid = HyperparamConfig::default_grid(3, 42);
    let sweep = run_hyperparam_sweep(&[101], 201, &[901], 3, 3, &grid[..2], &cfg);
    assert_eq!(sweep.trials.len(), 2);
    assert!(sweep.to_markdown_table().contains("| Config |"));
    assert!(sweep.to_csv().starts_with("label,lr,weight_decay"));
}

#[test]
fn distillation_guard_calibrates_temperature_and_agreement() {
    let cfg = WorldConfig::default();
    let report = train_distilled_student_with_uncertainty_guard(&[11, 23], &[101], 201, 4, 3, &cfg);
    assert_eq!(report.teacher_members, 2);
    assert!(report.mean_teacher_agreement >= 0.0 && report.mean_teacher_agreement <= 1.0);
    assert!(report.temperature_scaling.best_temperature >= 0.5);

    let cv = run_seed_block_cross_validation(&[101, 102], 2, 3, &cfg);
    assert_eq!(cv.folds.len(), 2);
    assert!(cv.to_markdown().contains("Cross-Validation"));

    let samp = collect_expert_dataset(&[101], 2, &cfg);
    let base = FeatureShiftBaseline::fit_from_samples(&samp);
    let mut mon = OnlineCalibrationMonitor::new(base);
    let net_tmp = report_sample_net(&cfg);
    for (x, _) in samp.iter().take(20) {
        mon.observe(x, &net_tmp);
    }
    let drift = mon.report();
    assert_eq!(drift.live_samples_observed, 20);
    assert!(drift.mean_feature_zscore < 3.0);

    let gae = evaluate_rollout_gae_diagnostics(&net_tmp, 101, 45, 0.99, 0.95, &cfg);
    assert_eq!(gae.total_steps, 45);
    assert!(gae.total_discounted_return.is_finite());
}

fn report_sample_net(_cfg: &WorldConfig) -> tr_learned::LearnedScorerNet {
    tr_learned::LearnedScorerNet::init(42)
}
