use serde::{Deserialize, Serialize};
use tr_math::MatrixF64;
use tr_obs::StructuredObs;
use tr_planner::{ObservationAgent, PlannerConfig, PlannerDecision, PolicyMode, SafeTimedPlanner};
use tr_world::{Action, WorldConfig};

use crate::features::{extract_features, FEATURE_DIM};
use crate::network::{evaluate_loss_acc, LearnedScorerNet, NUM_ACTIONS};
use crate::trainer::collect_expert_dataset;

/// Ridge-regularized linear classifier weights solved in closed form (`(X^T X + lambda I)^-1 X^T Y`).
/// Provides a deterministic convex linear baseline benchmarked against `LearnedScorerNet`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LinearQBaseline {
    pub weights: MatrixF64,
    pub ridge_lambda: f64,
    pub train_accuracy: f64,
    pub val_accuracy: f64,
}

impl LinearQBaseline {
    /// Fits a closed-form ridge regression multi-class one-vs-rest classifier on `StructuredObs` features.
    pub fn fit_closed_form(
        train_seeds: &[u64],
        val_seed: u64,
        ridge_lambda: f64,
        cfg: &WorldConfig,
    ) -> Result<Self, String> {
        let train_data = collect_expert_dataset(train_seeds, 4, cfg);
        let val_data = collect_expert_dataset(&[val_seed], 3, cfg);

        let n = train_data.len();
        let d = FEATURE_DIM + 1; // + bias intercept
        let mut x_raw = Vec::with_capacity(n * d);
        for (feat, _) in &train_data {
            for &v in feat {
                x_raw.push(v as f64);
            }
            x_raw.push(1.0);
        }
        let x_mat = MatrixF64::from_vec(n, d, x_raw)?;

        let mut w_all = MatrixF64::zeros(d, NUM_ACTIONS);
        for cls in 0..NUM_ACTIONS {
            let y: Vec<f64> = train_data
                .iter()
                .map(|(_, lbl)| if (*lbl as usize) == cls { 1.0 } else { 0.0 })
                .collect();
            let w_col = x_mat.solve_ridge_regression(&y, ridge_lambda)?;
            for row in 0..d {
                w_all.set(row, cls, w_col[row]);
            }
        }

        let eval_acc = |samples: &[([f32; FEATURE_DIM], u8)]| -> f64 {
            if samples.is_empty() {
                return 0.0;
            }
            let mut ok = 0usize;
            for (feat, lbl) in samples {
                let pred = predict_action_idx(&w_all, feat);
                if pred == (*lbl as usize) {
                    ok += 1;
                }
            }
            (ok as f64) / (samples.len() as f64)
        };

        let _ = (evaluate_loss_acc, std::marker::PhantomData::<LearnedScorerNet>);
        Ok(Self {
            train_accuracy: eval_acc(&train_data),
            val_accuracy: eval_acc(&val_data),
            weights: w_all,
            ridge_lambda,
        })
    }

    pub fn predict_action(&self, obs: &StructuredObs, cfg: &WorldConfig) -> Action {
        let feat = extract_features(obs, cfg);
        Action::ALL[predict_action_idx(&self.weights, &feat)]
    }
}

fn predict_action_idx(w_all: &MatrixF64, feat: &[f32; FEATURE_DIM]) -> usize {
    let mut best_cls = 0usize;
    let mut best_score = f64::NEG_INFINITY;
    for cls in 0..NUM_ACTIONS {
        let mut s = w_all.get(FEATURE_DIM, cls);
        for i in 0..FEATURE_DIM {
            s += (feat[i] as f64) * w_all.get(i, cls);
        }
        if s > best_score {
            best_score = s;
            best_cls = cls;
        }
    }
    best_cls
}

/// Shielded observation-limited agent backed by the analytical closed-form `LinearQBaseline`.
pub struct LinearBaselineAgent {
    pub model: LinearQBaseline,
    safety: SafeTimedPlanner,
}

impl LinearBaselineAgent {
    pub fn new(model: LinearQBaseline) -> Self {
        Self {
            model,
            safety: SafeTimedPlanner::new(PlannerConfig::survive_collect()),
        }
    }
}

impl ObservationAgent for LinearBaselineAgent {
    fn mode(&self) -> PolicyMode {
        PolicyMode::LearnedScorer
    }

    fn decide(&mut self, obs: &StructuredObs, config: &WorldConfig) -> PlannerDecision {
        let prop = self.model.predict_action(obs, config);
        let safe = self.safety.decide(obs, config);
        if let Some((slack, clr)) = self.safety.evaluate_action_safety(obs, config, prop) {
            if clr >= 0.08 && clr + 0.12 >= safe.min_clearance_m {
                return PlannerDecision {
                    action: prop,
                    mode: PolicyMode::LearnedScorer,
                    safe_action_slack_secs: slack,
                    min_clearance_m: clr,
                    reachable_lanes_mask: safe.reachable_lanes_mask,
                    predicted_trajectory: safe.predicted_trajectory,
                    expected_coins: safe.expected_coins,
                    coin_conflict_detected: false,
                    used_fallback: false,
                };
            }
        }
        let mut out = safe;
        out.mode = PolicyMode::LearnedScorer;
        out.used_fallback = true;
        out
    }
}
