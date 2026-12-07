use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use tr_gen::ChunkGenerator;
use tr_math::SplitMix64;
use tr_obs::{LatencyBuffer, StructuredObs};
use tr_planner::{ObservationAgent, PlannerConfig, PlannerDecision, PolicyMode, SafeTimedPlanner};
use tr_world::{step_world, Action, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

use crate::features::{extract_features, FEATURE_DIM};
use crate::network::{
    evaluate_loss_acc, softmax, AdamW, LearnedModelArtifact, LearnedScorerNet, TrainingStepLog,
};

/// Observation-limited learned policy agent enforcing the identical action & latency contract.
#[derive(Debug, Clone)]
pub struct LearnedPolicyAgent {
    pub net: LearnedScorerNet,
}

impl LearnedPolicyAgent {
    pub fn new(net: LearnedScorerNet) -> Self {
        Self { net }
    }
}

impl ObservationAgent for LearnedPolicyAgent {
    fn mode(&self) -> PolicyMode {
        PolicyMode::LearnedScorer
    }

    fn decide(&mut self, obs: &StructuredObs, config: &WorldConfig) -> PlannerDecision {
        let feat = extract_features(obs, config);
        let logits = self.net.forward(&feat);
        let probs = softmax(&logits);
        let best_idx = probs
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, _)| i)
            .unwrap_or(0);
        let action = Action::from_u8(best_idx as u8).unwrap_or(Action::None);
        let conf = probs[best_idx] as f64;

        PlannerDecision {
            action,
            mode: PolicyMode::LearnedScorer,
            safe_action_slack_secs: conf * 0.4,
            min_clearance_m: conf,
            reachable_lanes_mask: 1 << obs.target_lane.0,
            predicted_trajectory: Vec::new(),
            expected_coins: 0,
            coin_conflict_detected: false,
            used_fallback: false,
        }
    }
}

/// Evaluation metrics across 3 held-out seeds comparing learned policy against baselines.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HeldOutSeedMetrics {
    pub seed: u64,
    pub learned_chunks_cleared: u64,
    pub learned_survival_ticks: u64,
    pub learned_coins: u64,
    pub classical_chunks_cleared: u64,
    pub greedy_chunks_cleared: u64,
}

/// Complete training + locked held-out evaluation report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrainingReport {
    pub artifact: LearnedModelArtifact,
    pub train_samples: usize,
    pub val_samples: usize,
    pub held_out_results: Vec<HeldOutSeedMetrics>,
}

/// Collects labeled `(StructuredObs features, expert Action)` samples from `SafeTimedPlanner`
/// on disjoint training seeds.
pub fn collect_expert_dataset(
    seeds: &[u64],
    chunks_per_seed: u64,
    config: &WorldConfig,
) -> Vec<([f32; FEATURE_DIM], u8)> {
    let mut data = Vec::new();
    for &seed in seeds {
        let gen = ChunkGenerator::new(seed, DifficultyStratum::Standard, config.clone());
        let mut world = WorldState::new(
            seed,
            DifficultyStratum::Standard,
            ThemeVariant::MagRailSector9,
            config.clone(),
        );
        let mut lat = LatencyBuffer::new(config.control_latency_ticks);
        let mut expert = SafeTimedPlanner::new(PlannerConfig::survive_collect());
        let target_z = (chunks_per_seed as f64) * config.chunk_length_m;

        while world.player.alive && world.player.pos.z < target_z && world.clock.tick < 4_000 {
            gen.ensure_horizon(&mut world);
            let obs = StructuredObs::extract(&world, lat.pending()).unwrap();
            let dec = expert.decide(&obs, config);
            let feat = extract_features(&obs, config);
            data.push((feat, dec.action.to_u8()));
            let applied = lat.push_and_pop(dec.action);
            step_world(&mut world, applied);
            world.prune_behind();
        }
    }
    data
}

/// Trains `LearnedScorerNet` on declared training seeds with AdamW, logs optimizer updates,
/// validates on `val_seed`, and evaluates on 3 independent held-out decisive seeds.
pub fn train_and_evaluate(
    model_seed: u64,
    train_seeds: &[u64],
    val_seed: u64,
    held_out_seeds: &[u64],
    epochs: usize,
    chunks_per_seed: u64,
    config: &WorldConfig,
) -> TrainingReport {
    let mut train_data = collect_expert_dataset(train_seeds, chunks_per_seed, config);
    let val_data = collect_expert_dataset(&[val_seed], chunks_per_seed, config);

    let mut ds_hash = Sha256::new();
    for (feat, lbl) in &train_data {
        for &v in feat {
            ds_hash.update(v.to_le_bytes());
        }
        ds_hash.update([*lbl]);
    }
    let dataset_sha256: String = ds_hash.finalize().iter().map(|b| format!("{:02x}", b)).collect();

    let mut net = LearnedScorerNet::init(model_seed);
    let mut opt = AdamW::new(1e-4);
    let mut rng = SplitMix64::new(model_seed ^ 0x5452_4149);
    let mut logs = Vec::with_capacity(epochs);

    let base_lr = 0.008_f32;
    let batch_size = 64usize;

    for epoch in 0..epochs {
        // Deterministic Fisher-Yates shuffle each epoch.
        for i in (1..train_data.len()).rev() {
            let j = rng.range_usize(i + 1);
            train_data.swap(i, j);
        }

        let cos_frac = 0.5 * (1.0 + (std::f32::consts::PI * (epoch as f32) / (epochs.max(1) as f32)).cos());
        let lr = 0.0005 + (base_lr - 0.0005) * cos_frac;

        let mut last_grad = 0.0;
        for chunk in train_data.chunks(batch_size) {
            let (_, _, gnorm) = opt.step_batch(&mut net, chunk, lr);
            last_grad = gnorm;
        }

        let (train_loss, train_acc) = evaluate_loss_acc(&net, &train_data);
        let (val_loss, val_acc) = evaluate_loss_acc(&net, &val_data);
        logs.push(TrainingStepLog {
            epoch: epoch + 1,
            train_loss,
            val_loss,
            train_accuracy: train_acc,
            val_accuracy: val_acc,
            grad_norm: last_grad,
            learning_rate: lr as f64,
        });
    }

    let weights_sha256 = net.weights_sha256();
    let artifact = LearnedModelArtifact {
        format_version: 1,
        model_id: format!("tr-mlp-v1-seed{}", model_seed),
        train_seeds: train_seeds.to_vec(),
        val_seed,
        dataset_sha256,
        weights_sha256,
        training_log: logs,
        weights: net.clone(),
    };

    // Locked held-out evaluation across independent seeds.
    let mut held_out_results = Vec::with_capacity(held_out_seeds.len());
    for &hseed in held_out_seeds {
        let (l_chunks, l_ticks, l_coins) = eval_policy_on_seed(
            hseed,
            chunks_per_seed,
            config,
            &mut LearnedPolicyAgent::new(net.clone()),
        );
        let (c_chunks, _, _) = eval_policy_on_seed(
            hseed,
            chunks_per_seed,
            config,
            &mut SafeTimedPlanner::new(PlannerConfig::survive_collect()),
        );
        let (g_chunks, _, _) = eval_policy_on_seed(
            hseed,
            chunks_per_seed,
            config,
            &mut tr_planner::GreedyReflexBaseline,
        );
        held_out_results.push(HeldOutSeedMetrics {
            seed: hseed,
            learned_chunks_cleared: l_chunks,
            learned_survival_ticks: l_ticks,
            learned_coins: l_coins,
            classical_chunks_cleared: c_chunks,
            greedy_chunks_cleared: g_chunks,
        });
    }

    TrainingReport {
        artifact,
        train_samples: train_data.len(),
        val_samples: val_data.len(),
        held_out_results,
    }
}

fn eval_policy_on_seed(
    seed: u64,
    chunks: u64,
    config: &WorldConfig,
    agent: &mut dyn ObservationAgent,
) -> (u64, u64, u64) {
    let gen = ChunkGenerator::new(seed, DifficultyStratum::Standard, config.clone());
    let mut world = WorldState::new(
        seed,
        DifficultyStratum::Standard,
        ThemeVariant::MagRailSector9,
        config.clone(),
    );
    let mut lat = LatencyBuffer::new(config.control_latency_ticks);
    let target_z = (chunks as f64) * config.chunk_length_m;

    while world.player.alive && world.player.pos.z < target_z && world.clock.tick < 6_000 {
        gen.ensure_horizon(&mut world);
        let obs = StructuredObs::extract(&world, lat.pending()).unwrap();
        let dec = agent.decide(&obs, config);
        let applied = lat.push_and_pop(dec.action);
        step_world(&mut world, applied);
        world.prune_behind();
    }

    let cleared = (world.player.pos.z / config.chunk_length_m).floor() as u64;
    (cleared.min(chunks), world.player.survival_ticks, world.player.coins_collected)
}
