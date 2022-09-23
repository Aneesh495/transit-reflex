//! Original observation-limited learned trajectory scorer and AdamW trainer.

pub mod ablation;
pub mod advantage_estimator;
pub mod calibration;
pub mod cross_val_evaluator;
pub mod curriculum;
pub mod distillation;
pub mod ensemble_policy;
pub mod features;
pub mod hyperparam_sweep;
pub mod linear_q_baseline;
pub mod network;
pub mod online_calibration;
pub mod trainer;
pub mod trajectory_scorer;

pub use ablation::{run_feature_ablation_suite, AblationResultRow, FeatureMaskKind};
pub use advantage_estimator::{
    compute_gae_returns, evaluate_rollout_gae_diagnostics, AdvantageStepSample,
    RolloutAdvantageReport,
};
pub use calibration::{compute_calibration, summarize_held_out_seeds, CalibrationReport, MultiSeedSummary};
pub use cross_val_evaluator::{
    compute_permutation_importance, run_seed_block_cross_validation, CrossValidationReport,
    FeatureImportanceRow, SeedFoldResult,
};
pub use curriculum::{train_with_curriculum, CurriculumReport, CurriculumStageLog};
pub use distillation::{
    calibrate_temperature_scaling, train_distilled_student_with_uncertainty_guard,
    DistillationGuardReport, TemperatureCalibrationResult,
};
pub use ensemble_policy::{EnsembleInference, LearnedEnsembleAgent};
pub use features::{extract_features, FEATURE_DIM};
pub use hyperparam_sweep::{
    run_hyperparam_sweep, HyperparamConfig, HyperparamSweepReport, SweepTrialResult,
};
pub use linear_q_baseline::{LinearBaselineAgent, LinearQBaseline};
pub use online_calibration::{
    FeatureShiftBaseline, OnlineCalibrationMonitor, OnlineDriftReport,
};
pub use trajectory_scorer::{run_dagger_refinement, score_safe_candidates, CandidateRankings};
pub use network::{
    evaluate_loss_acc, softmax, AdamW, LearnedModelArtifact, LearnedScorerNet, TrainingStepLog,
    HIDDEN_DIM, NUM_ACTIONS,
};
pub use trainer::{
    collect_expert_dataset, train_and_evaluate, HeldOutSeedMetrics, LearnedPolicyAgent,
    TrainingReport,
};
