//! Original observation-limited learned trajectory scorer and AdamW trainer.

pub mod calibration;
pub mod features;
pub mod network;
pub mod trainer;

pub use calibration::{compute_calibration, summarize_held_out_seeds, CalibrationReport, MultiSeedSummary};

pub use features::{extract_features, FEATURE_DIM};
pub use network::{
    evaluate_loss_acc, softmax, AdamW, LearnedModelArtifact, LearnedScorerNet, TrainingStepLog,
    HIDDEN_DIM, NUM_ACTIONS,
};
pub use trainer::{
    collect_expert_dataset, train_and_evaluate, HeldOutSeedMetrics, LearnedPolicyAgent,
    TrainingReport,
};
