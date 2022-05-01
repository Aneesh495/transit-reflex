use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_obs::{LatencyBuffer, StructuredObs};
use tr_planner::{ObservationAgent, PlannerConfig, SafeTimedPlanner};
use tr_world::{step_world, Action, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

use crate::features::{extract_features, FEATURE_DIM};
use crate::network::{evaluate_loss_acc, softmax, AdamW, LearnedScorerNet, NUM_ACTIONS};

/// Ranked neural probabilities over discrete actions combined with classical safety verification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CandidateRankings {
    pub tick: u64,
    pub probs: [f32; NUM_ACTIONS],
    pub safe_mask: [bool; NUM_ACTIONS],
    pub chosen_action: Action,
    pub shielded: bool,
}

/// Evaluates action probabilities from `LearnedScorerNet` strictly on safe candidate actions.
pub fn score_safe_candidates(
    net: &LearnedScorerNet,
    obs: &StructuredObs,
    cfg: &WorldConfig,
    safety: &SafeTimedPlanner,
) -> CandidateRankings {
    let feat = extract_features(obs, cfg);
    let logits = net.forward(&feat);
    let probs_v = softmax(&logits);
    let mut probs = [0.0_f32; NUM_ACTIONS];
    let mut safe_mask = [false; NUM_ACTIONS];

    for (idx, &act) in Action::ALL.iter().enumerate() {
        probs[idx] = probs_v[idx];
        safe_mask[idx] = safety.evaluate_action_safety(obs, cfg, act).is_some();
    }

    let mut best_raw_idx = 0usize;
    let mut best_raw_p = f32::NEG_INFINITY;
    for (idx, &p) in probs.iter().enumerate() {
        if p > best_raw_p {
            best_raw_p = p;
            best_raw_idx = idx;
        }
    }

    let mut best_safe_idx: Option<usize> = None;
    let mut best_safe_p = f32::NEG_INFINITY;
    for idx in 0..NUM_ACTIONS {
        if safe_mask[idx] && probs[idx] > best_safe_p {
            best_safe_p = probs[idx];
            best_safe_idx = Some(idx);
        }
    }

    let (chosen_idx, shielded) = match best_safe_idx {
        Some(si) => (si, si != best_raw_idx),
        None => (0, true),
    };

    CandidateRankings {
        tick: obs.tick,
        probs,
        safe_mask,
        chosen_action: Action::ALL[chosen_idx],
        shielded,
    }
}

/// Runs a DAgger online dataset-aggregation pass: rolls out the current student policy, queries
/// the observation-limited SafeTimedPlanner teacher on visited states, and fine-tunes weights.
pub fn run_dagger_refinement(
    net: &mut LearnedScorerNet,
    rollout_seed: u64,
    chunks: u64,
    epochs: usize,
    cfg: &WorldConfig,
) -> (f64, f64, usize) {
    let gen = ChunkGenerator::new(rollout_seed, DifficultyStratum::Standard, cfg.clone());
    let mut world = WorldState::new(
        rollout_seed,
        DifficultyStratum::Standard,
        ThemeVariant::MagRailSector9,
        cfg.clone(),
    );
    let mut lat = LatencyBuffer::new(cfg.control_latency_ticks);
    let mut teacher = SafeTimedPlanner::new(PlannerConfig::survive_collect());
    let target_z = (chunks as f64) * cfg.chunk_length_m;

    let mut dataset: Vec<([f32; FEATURE_DIM], u8)> = Vec::new();

    for _ in 0..(chunks * 260) {
        if !world.player.alive || world.player.pos.z >= target_z {
            break;
        }
        gen.ensure_horizon(&mut world);
        let obs = StructuredObs::extract(&world, lat.pending()).unwrap();
        let expert_dec = teacher.decide(&obs, cfg);
        let label = Action::ALL
            .iter()
            .position(|&a| a == expert_dec.action)
            .unwrap_or(0) as u8;
        dataset.push((extract_features(&obs, cfg), label));

        let ranking = score_safe_candidates(net, &obs, cfg, &teacher);
        let applied = lat.push_and_pop(ranking.chosen_action);
        step_world(&mut world, applied);
        world.prune_behind();
    }

    let (loss_before, _) = evaluate_loss_acc(net, &dataset);
    let mut opt = AdamW::new(1e-4);
    for _ in 0..epochs {
        let _ = opt.step_batch(net, &dataset, 0.0025);
    }
    let (loss_after, _) = evaluate_loss_acc(net, &dataset);
    (loss_before, loss_after, dataset.len())
}
