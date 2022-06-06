use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_planner::{ObservationAgent, PlannerConfig, PlannerDecision, PolicyMode, SafeTimedPlanner};
use tr_world::{Action, WorldConfig};

use crate::features::extract_features;
use crate::network::{softmax, AdamW, LearnedScorerNet, NUM_ACTIONS};
use crate::trainer::collect_expert_dataset;

/// Uncertainty-aware ensemble output reporting predictive mean, entropy, and OOD abstention trigger.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EnsembleInference {
    pub tick: u64,
    pub mean_probs: [f32; NUM_ACTIONS],
    pub predictive_entropy: f64,
    pub js_disagreement: f64,
    pub abstained_to_safety_planner: bool,
    pub chosen_action: Action,
}

/// 3-member bagged MLP ensemble trained over disjoint seed partitions with epistemic uncertainty gate.
pub struct LearnedEnsembleAgent {
    pub members: Vec<LearnedScorerNet>,
    pub max_js_disagreement: f64,
    safety_fallback: SafeTimedPlanner,
    pub abstention_count: u64,
    pub total_decisions: u64,
}

impl LearnedEnsembleAgent {
    /// Trains 3 independent MLP ensemble members on disjoint seed sets.
    pub fn train_bagged(seed_groups: [&[u64]; 3], epochs: usize, cfg: &WorldConfig) -> Self {
        let mut members = Vec::with_capacity(3);
        for (idx, seeds) in seed_groups.iter().enumerate() {
            let dataset = collect_expert_dataset(seeds, 3, cfg);
            let mut net = LearnedScorerNet::init(0xE15E_0000 + (idx as u64));
            let mut opt = AdamW::new(1e-4);
            for _ in 0..epochs {
                let _ = opt.step_batch(&mut net, &dataset, 0.004);
            }
            members.push(net);
        }
        Self {
            members,
            max_js_disagreement: 0.14,
            safety_fallback: SafeTimedPlanner::new(PlannerConfig::survive_collect()),
            abstention_count: 0,
            total_decisions: 0,
        }
    }

    /// Evaluates ensemble mean probabilities, Shannon entropy, and Jensen-Shannon disagreement.
    pub fn inspect_uncertainty(
        &self,
        obs: &StructuredObs,
        cfg: &WorldConfig,
    ) -> EnsembleInference {
        let feat = extract_features(obs, cfg);
        let mut mean = [0.0_f64; NUM_ACTIONS];
        let mut member_probs = Vec::with_capacity(self.members.len());
        for m in &self.members {
            let p = softmax(&m.forward(&feat));
            for i in 0..NUM_ACTIONS {
                mean[i] += (p[i] as f64) / (self.members.len().max(1) as f64);
            }
            member_probs.push(p);
        }

        let entropy = |dist: &[f64; NUM_ACTIONS]| -> f64 {
            let mut h = 0.0_f64;
            for &p in dist {
                if p > 1e-9 {
                    h -= p * p.ln();
                }
            }
            h
        };
        let mean_h = entropy(&mean);
        let avg_member_h: f64 = member_probs
            .iter()
            .map(|p| {
                let mut d = [0.0_f64; NUM_ACTIONS];
                for i in 0..NUM_ACTIONS {
                    d[i] = p[i] as f64;
                }
                entropy(&d)
            })
            .sum::<f64>()
            / (member_probs.len().max(1) as f64);
        let js_div = (mean_h - avg_member_h).max(0.0);

        let best_idx = mean
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, _)| i)
            .unwrap_or(0);
        let mut mean_f32 = [0.0_f32; NUM_ACTIONS];
        for i in 0..NUM_ACTIONS {
            mean_f32[i] = mean[i] as f32;
        }

        EnsembleInference {
            tick: obs.tick,
            mean_probs: mean_f32,
            predictive_entropy: mean_h,
            js_disagreement: js_div,
            abstained_to_safety_planner: js_div > self.max_js_disagreement,
            chosen_action: Action::ALL[best_idx],
        }
    }
}

impl ObservationAgent for LearnedEnsembleAgent {
    fn mode(&self) -> PolicyMode {
        PolicyMode::LearnedScorer
    }

    fn decide(&mut self, obs: &StructuredObs, config: &WorldConfig) -> PlannerDecision {
        self.total_decisions += 1;
        let inf = self.inspect_uncertainty(obs, config);
        let safe_dec = self.safety_fallback.decide(obs, config);

        let allow_learned = !inf.abstained_to_safety_planner
            && self
                .safety_fallback
                .evaluate_action_safety(obs, config, inf.chosen_action)
                .map(|(slack, clr)| slack >= 0.02 && clr >= 0.08 && clr + 0.12 >= safe_dec.min_clearance_m)
                .unwrap_or(false);

        if allow_learned {
            let (slack, clr) = self
                .safety_fallback
                .evaluate_action_safety(obs, config, inf.chosen_action)
                .unwrap_or((safe_dec.safe_action_slack_secs, safe_dec.min_clearance_m));
            PlannerDecision {
                action: inf.chosen_action,
                mode: PolicyMode::LearnedScorer,
                safe_action_slack_secs: slack,
                min_clearance_m: clr,
                reachable_lanes_mask: safe_dec.reachable_lanes_mask,
                predicted_trajectory: safe_dec.predicted_trajectory,
                expected_coins: safe_dec.expected_coins,
                coin_conflict_detected: false,
                used_fallback: false,
            }
        } else {
            self.abstention_count += 1;
            let mut out = safe_dec;
            out.mode = PolicyMode::LearnedScorer;
            out.used_fallback = true;
            out
        }
    }
}
