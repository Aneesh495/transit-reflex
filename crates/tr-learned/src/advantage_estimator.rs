use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_obs::{LatencyBuffer, StructuredObs};
use tr_planner::{ObservationAgent, PlannerConfig, SafeTimedPlanner};
use tr_world::{step_world, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

use crate::features::{extract_features, FEATURE_DIM};
use crate::network::{softmax, LearnedScorerNet};

/// Generalized Advantage Estimation (`GAE(gamma, lambda)`) step tuple over a trajectory rollout.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AdvantageStepSample {
    pub tick: u64,
    pub reward: f64,
    pub value_pred: f64,
    pub gae_advantage: f64,
    pub td_lambda_return: f64,
}

/// Complete rollout GAE/TD(lambda) diagnostic summary comparing policy value consistency.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RolloutAdvantageReport {
    pub seed: u64,
    pub gamma: f64,
    pub lambda: f64,
    pub total_steps: usize,
    pub total_discounted_return: f64,
    pub mean_advantage: f64,
    pub advantage_std: f64,
    pub steps: Vec<AdvantageStepSample>,
}

/// Evaluates `GAE(gamma, lambda)` and `TD(lambda)` targets on one rollout trajectory.
pub fn compute_gae_returns(
    rewards: &[f64],
    values: &[f64],
    dones: &[bool],
    gamma: f64,
    lambda: f64,
) -> Vec<(f64, f64)> {
    let n = rewards.len().min(values.len()).min(dones.len());
    if n == 0 {
        return Vec::new();
    }
    let mut out = vec![(0.0f64, 0.0f64); n];
    let mut last_gae = 0.0f64;

    for t in (0..n).rev() {
        let non_term = if dones[t] { 0.0 } else { 1.0 };
        let next_v = if t + 1 < n { values[t + 1] } else { 0.0 };
        let delta = rewards[t] + gamma * next_v * non_term - values[t];
        last_gae = delta + gamma * lambda * non_term * last_gae;
        let ret = last_gae + values[t];
        out[t] = (last_gae, ret);
    }
    out
}

/// Rolls out `seed` under `SafeTimedPlanner` and evaluates `LearnedScorerNet` certainty
/// as a shaped value proxy cleanly producing GAE advantages and TD(lambda) returns.
pub fn evaluate_rollout_gae_diagnostics(
    net: &LearnedScorerNet,
    seed: u64,
    max_ticks: usize,
    gamma: f64,
    lambda: f64,
    config: &WorldConfig,
) -> RolloutAdvantageReport {
    let gen = ChunkGenerator::new(seed, DifficultyStratum::Standard, config.clone());
    let mut w = WorldState::new(
        seed,
        DifficultyStratum::Standard,
        ThemeVariant::MagRailSector9,
        config.clone(),
    );
    let mut lat = LatencyBuffer::new(config.control_latency_ticks);
    let mut planner = SafeTimedPlanner::new(PlannerConfig::survive_collect());

    let mut ticks = Vec::with_capacity(max_ticks);
    let mut rewards = Vec::with_capacity(max_ticks);
    let mut values = Vec::with_capacity(max_ticks);
    let mut dones = Vec::with_capacity(max_ticks);

    for _ in 0..max_ticks.max(1) {
        if !w.player.alive {
            break;
        }
        gen.ensure_horizon(&mut w);
        let obs = StructuredObs::extract(&w, lat.pending()).expect("finite obs");
        let dec = planner.decide(&obs, config);
        let feat: [f32; FEATURE_DIM] = extract_features(&obs, config);
        let probs = softmax(&net.forward(&feat));
        let max_p = probs.iter().copied().fold(0.0f32, f32::max) as f64;
        let val_proxy = dec.safe_action_slack_secs * 5.0 + max_p * 2.0;

        let eff = lat.push_and_pop(dec.action);
        let out = step_world(&mut w, eff);
        let r = if out.alive {
            0.05 + (out.coins_delta as f64) * 1.0 - (out.near_miss_delta as f64) * 0.2
        } else {
            -10.0
        };

        ticks.push(out.tick);
        rewards.push(r);
        values.push(val_proxy);
        dones.push(!out.alive);
        w.prune_behind();
    }

    let gae_pairs = compute_gae_returns(&rewards, &values, &dones, gamma, lambda);
    let mut steps = Vec::with_capacity(gae_pairs.len());
    let mut sum_adv = 0.0f64;
    let mut disc_ret = 0.0f64;
    let mut pow_g = 1.0f64;

    for i in 0..gae_pairs.len() {
        let (adv, ret) = gae_pairs[i];
        sum_adv += adv;
        disc_ret += pow_g * rewards[i];
        pow_g *= gamma;
        steps.push(AdvantageStepSample {
            tick: ticks[i],
            reward: rewards[i],
            value_pred: values[i],
            gae_advantage: adv,
            td_lambda_return: ret,
        });
    }

    let n = steps.len().max(1) as f64;
    let mean_adv = sum_adv / n;
    let var_adv = steps
        .iter()
        .map(|s| {
            let d = s.gae_advantage - mean_adv;
            d * d
        })
        .sum::<f64>()
        / n;

    RolloutAdvantageReport {
        seed,
        gamma,
        lambda,
        total_steps: steps.len(),
        total_discounted_return: disc_ret,
        mean_advantage: mean_adv,
        advantage_std: var_adv.sqrt(),
        steps,
    }
}
