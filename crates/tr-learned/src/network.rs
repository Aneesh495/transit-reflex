use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use tr_math::SplitMix64;

use crate::features::FEATURE_DIM;

pub const HIDDEN_DIM: usize = 48;
pub const NUM_ACTIONS: usize = 5;

/// Single logged optimizer step during real neural network training.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrainingStepLog {
    pub epoch: usize,
    pub train_loss: f64,
    pub val_loss: f64,
    pub train_accuracy: f64,
    pub val_accuracy: f64,
    pub grad_norm: f64,
    pub learning_rate: f64,
}

/// Serialized learned policy artifact with provenance and optimizer trace.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LearnedModelArtifact {
    pub format_version: u32,
    pub model_id: String,
    pub train_seeds: Vec<u64>,
    pub val_seed: u64,
    pub dataset_sha256: String,
    pub weights_sha256: String,
    pub training_log: Vec<TrainingStepLog>,
    pub weights: LearnedScorerNet,
}

/// Two-hidden-layer MLP (`36 -> 48 -> 48 -> 5`) trained with AdamW.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LearnedScorerNet {
    pub w1: Vec<f32>,
    pub b1: Vec<f32>,
    pub w2: Vec<f32>,
    pub b2: Vec<f32>,
    pub w3: Vec<f32>,
    pub b3: Vec<f32>,
}

impl LearnedScorerNet {
    /// Deterministic He initialization for ReLU MLP layers.
    pub fn init(seed: u64) -> Self {
        let mut rng = SplitMix64::new(seed);
        let init_vec = |rng: &mut SplitMix64, len: usize, fan_in: usize| -> Vec<f32> {
            let scale = (2.0 / fan_in as f64).sqrt();
            (0..len)
                .map(|_| ((rng.next_f64() * 2.0 - 1.0) * scale) as f32)
                .collect()
        };

        Self {
            w1: init_vec(&mut rng, FEATURE_DIM * HIDDEN_DIM, FEATURE_DIM),
            b1: vec![0.0; HIDDEN_DIM],
            w2: init_vec(&mut rng, HIDDEN_DIM * HIDDEN_DIM, HIDDEN_DIM),
            b2: vec![0.0; HIDDEN_DIM],
            w3: init_vec(&mut rng, HIDDEN_DIM * NUM_ACTIONS, HIDDEN_DIM),
            b3: vec![0.0; NUM_ACTIONS],
        }
    }

    /// Forward pass returning action logits `[f32; 5]`.
    pub fn forward(&self, x: &[f32; FEATURE_DIM]) -> [f32; NUM_ACTIONS] {
        let (_, _, logits) = self.forward_cache(x);
        logits
    }

    fn forward_cache(
        &self,
        x: &[f32; FEATURE_DIM],
    ) -> ([f32; HIDDEN_DIM], [f32; HIDDEN_DIM], [f32; NUM_ACTIONS]) {
        let mut h1 = [0.0_f32; HIDDEN_DIM];
        for j in 0..HIDDEN_DIM {
            let mut sum = self.b1[j];
            for i in 0..FEATURE_DIM {
                sum += x[i] * self.w1[i * HIDDEN_DIM + j];
            }
            h1[j] = sum.max(0.0);
        }

        let mut h2 = [0.0_f32; HIDDEN_DIM];
        for j in 0..HIDDEN_DIM {
            let mut sum = self.b2[j];
            for i in 0..HIDDEN_DIM {
                sum += h1[i] * self.w2[i * HIDDEN_DIM + j];
            }
            h2[j] = sum.max(0.0);
        }

        let mut logits = [0.0_f32; NUM_ACTIONS];
        for j in 0..NUM_ACTIONS {
            let mut sum = self.b3[j];
            for i in 0..HIDDEN_DIM {
                sum += h2[i] * self.w3[i * NUM_ACTIONS + j];
            }
            logits[j] = sum;
        }
        (h1, h2, logits)
    }

    /// Computes SHA-256 digest over all trainable parameter tensors.
    pub fn weights_sha256(&self) -> String {
        let mut h = Sha256::new();
        for slice in [&self.w1, &self.b1, &self.w2, &self.b2, &self.w3, &self.b3] {
            for &v in slice {
                h.update(v.to_le_bytes());
            }
        }
        h.finalize().iter().map(|b| format!("{:02x}", b)).collect()
    }
}

/// AdamW optimizer state matching parameter layout of `LearnedScorerNet`.
pub struct AdamW {
    m_w1: Vec<f32>,
    v_w1: Vec<f32>,
    m_b1: Vec<f32>,
    v_b1: Vec<f32>,
    m_w2: Vec<f32>,
    v_w2: Vec<f32>,
    m_b2: Vec<f32>,
    v_b2: Vec<f32>,
    m_w3: Vec<f32>,
    v_w3: Vec<f32>,
    m_b3: Vec<f32>,
    v_b3: Vec<f32>,
    step_t: u64,
    weight_decay: f32,
}

impl AdamW {
    pub fn new(weight_decay: f32) -> Self {
        Self {
            m_w1: vec![0.0; FEATURE_DIM * HIDDEN_DIM],
            v_w1: vec![0.0; FEATURE_DIM * HIDDEN_DIM],
            m_b1: vec![0.0; HIDDEN_DIM],
            v_b1: vec![0.0; HIDDEN_DIM],
            m_w2: vec![0.0; HIDDEN_DIM * HIDDEN_DIM],
            v_w2: vec![0.0; HIDDEN_DIM * HIDDEN_DIM],
            m_b2: vec![0.0; HIDDEN_DIM],
            v_b2: vec![0.0; HIDDEN_DIM],
            m_w3: vec![0.0; HIDDEN_DIM * NUM_ACTIONS],
            v_w3: vec![0.0; HIDDEN_DIM * NUM_ACTIONS],
            m_b3: vec![0.0; NUM_ACTIONS],
            v_b3: vec![0.0; NUM_ACTIONS],
            step_t: 0,
            weight_decay,
        }
    }

    /// Executes one full-batch / mini-batch cross-entropy gradient step and returns `(loss, acc, grad_norm)`.
    pub fn step_batch(
        &mut self,
        net: &mut LearnedScorerNet,
        batch: &[([f32; FEATURE_DIM], u8)],
        lr: f32,
    ) -> (f64, f64, f64) {
        if batch.is_empty() {
            return (0.0, 0.0, 0.0);
        }
        let mut gw1 = vec![0.0_f32; FEATURE_DIM * HIDDEN_DIM];
        let mut gb1 = vec![0.0_f32; HIDDEN_DIM];
        let mut gw2 = vec![0.0_f32; HIDDEN_DIM * HIDDEN_DIM];
        let mut gb2 = vec![0.0_f32; HIDDEN_DIM];
        let mut gw3 = vec![0.0_f32; HIDDEN_DIM * NUM_ACTIONS];
        let mut gb3 = vec![0.0_f32; NUM_ACTIONS];

        let mut total_loss = 0.0_f64;
        let mut correct = 0usize;
        let inv_n = 1.0 / (batch.len() as f32);

        for (x, label) in batch {
            let (h1, h2, logits) = net.forward_cache(x);
            let probs = softmax(&logits);
            let y = (*label as usize).min(NUM_ACTIONS - 1);
            total_loss += -(probs[y].max(1e-7) as f64).ln();

            let pred = probs
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(b.1))
                .map(|(idx, _)| idx)
                .unwrap_or(0);
            if pred == y {
                correct += 1;
            }

            let mut dlogits = probs;
            dlogits[y] -= 1.0;
            for v in &mut dlogits {
                *v *= inv_n;
            }

            // Backprop layer 3
            let mut dh2 = [0.0_f32; HIDDEN_DIM];
            for j in 0..NUM_ACTIONS {
                gb3[j] += dlogits[j];
                for i in 0..HIDDEN_DIM {
                    gw3[i * NUM_ACTIONS + j] += h2[i] * dlogits[j];
                    dh2[i] += net.w3[i * NUM_ACTIONS + j] * dlogits[j];
                }
            }

            // Backprop ReLU + layer 2
            let mut dh1 = [0.0_f32; HIDDEN_DIM];
            for j in 0..HIDDEN_DIM {
                let dpre2 = if h2[j] > 0.0 { dh2[j] } else { 0.0 };
                gb2[j] += dpre2;
                for i in 0..HIDDEN_DIM {
                    gw2[i * HIDDEN_DIM + j] += h1[i] * dpre2;
                    dh1[i] += net.w2[i * HIDDEN_DIM + j] * dpre2;
                }
            }

            // Backprop ReLU + layer 1
            for j in 0..HIDDEN_DIM {
                let dpre1 = if h1[j] > 0.0 { dh1[j] } else { 0.0 };
                gb1[j] += dpre1;
                for i in 0..FEATURE_DIM {
                    gw1[i * HIDDEN_DIM + j] += x[i] * dpre1;
                }
            }
        }

        // Gradient norm and clipping at 2.0
        let mut gsq = 0.0_f64;
        for sl in [&gw1, &gb1, &gw2, &gb2, &gw3, &gb3] {
            for &g in sl {
                gsq += (g as f64) * (g as f64);
            }
        }
        let grad_norm = gsq.sqrt();
        let clip_scale = if grad_norm > 2.0 {
            (2.0 / grad_norm) as f32
        } else {
            1.0
        };

        self.step_t += 1;
        let t = self.step_t as f32;
        let b1 = 0.9_f32;
        let b2 = 0.999_f32;
        let eps = 1e-8_f32;
        let corr1 = 1.0 - b1.powf(t);
        let corr2 = 1.0 - b2.powf(t);
        let wd = self.weight_decay;

        update_tensor(&mut net.w1, &gw1, &mut self.m_w1, &mut self.v_w1, lr, wd, clip_scale, b1, b2, eps, corr1, corr2);
        update_tensor(&mut net.b1, &gb1, &mut self.m_b1, &mut self.v_b1, lr, 0.0, clip_scale, b1, b2, eps, corr1, corr2);
        update_tensor(&mut net.w2, &gw2, &mut self.m_w2, &mut self.v_w2, lr, wd, clip_scale, b1, b2, eps, corr1, corr2);
        update_tensor(&mut net.b2, &gb2, &mut self.m_b2, &mut self.v_b2, lr, 0.0, clip_scale, b1, b2, eps, corr1, corr2);
        update_tensor(&mut net.w3, &gw3, &mut self.m_w3, &mut self.v_w3, lr, wd, clip_scale, b1, b2, eps, corr1, corr2);
        update_tensor(&mut net.b3, &gb3, &mut self.m_b3, &mut self.v_b3, lr, 0.0, clip_scale, b1, b2, eps, corr1, corr2);

        (
            total_loss / (batch.len() as f64),
            (correct as f64) / (batch.len() as f64),
            grad_norm,
        )
    }
}

#[allow(clippy::too_many_arguments)]
fn update_tensor(
    w: &mut [f32],
    g: &[f32],
    m: &mut [f32],
    v: &mut [f32],
    lr: f32,
    wd: f32,
    clip: f32,
    b1: f32,
    b2: f32,
    eps: f32,
    corr1: f32,
    corr2: f32,
) {
    for idx in 0..w.len() {
        let grad = g[idx] * clip;
        m[idx] = b1 * m[idx] + (1.0 - b1) * grad;
        v[idx] = b2 * v[idx] + (1.0 - b2) * grad * grad;
        let m_hat = m[idx] / corr1;
        let v_hat = v[idx] / corr2;
        w[idx] -= lr * (m_hat / (v_hat.sqrt() + eps) + wd * w[idx]);
    }
}

pub fn softmax(logits: &[f32; NUM_ACTIONS]) -> [f32; NUM_ACTIONS] {
    let max_v = logits.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    let mut exps = [0.0_f32; NUM_ACTIONS];
    let mut sum = 0.0_f32;
    for i in 0..NUM_ACTIONS {
        exps[i] = (logits[i] - max_v).exp();
        sum += exps[i];
    }
    let inv = 1.0 / sum.max(1e-12);
    for e in &mut exps {
        *e *= inv;
    }
    exps
}

pub fn evaluate_loss_acc(
    net: &LearnedScorerNet,
    data: &[([f32; FEATURE_DIM], u8)],
) -> (f64, f64) {
    if data.is_empty() {
        return (0.0, 0.0);
    }
    let mut loss = 0.0_f64;
    let mut correct = 0usize;
    for (x, label) in data {
        let probs = softmax(&net.forward(x));
        let y = (*label as usize).min(NUM_ACTIONS - 1);
        loss += -(probs[y].max(1e-7) as f64).ln();
        let pred = probs
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map(|(idx, _)| idx)
            .unwrap_or(0);
        if pred == y {
            correct += 1;
        }
    }
    (loss / data.len() as f64, (correct as f64) / data.len() as f64)
}
