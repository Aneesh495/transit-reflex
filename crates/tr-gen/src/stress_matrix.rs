use serde::{Deserialize, Serialize};
use tr_world::{DifficultyStratum, WorldConfig};

use crate::diagnostics::audit_chunk_stream;

/// One point in the multi-dimensional track-generator stress test matrix.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StressPointConfig {
    pub label: String,
    pub v_fwd_min: f64,
    pub v_fwd_max: f64,
    pub control_latency_ticks: u16,
    pub chunk_length_m: f64,
    pub stratum: DifficultyStratum,
}

impl StressPointConfig {
    /// Generates the standard 8-point physical parameter stress matrix.
    pub fn default_matrix() -> Vec<Self> {
        vec![
            Self {
                label: "nominal_lat2_std".into(),
                v_fwd_min: 18.0,
                v_fwd_max: 32.0,
                control_latency_ticks: 2,
                chunk_length_m: 36.0,
                stratum: DifficultyStratum::Standard,
            },
            Self {
                label: "nominal_lat2_dual".into(),
                v_fwd_min: 18.0,
                v_fwd_max: 32.0,
                control_latency_ticks: 2,
                chunk_length_m: 36.0,
                stratum: DifficultyStratum::DualFeasible,
            },
            Self {
                label: "low_latency_adv".into(),
                v_fwd_min: 18.0,
                v_fwd_max: 34.0,
                control_latency_ticks: 0,
                chunk_length_m: 36.0,
                stratum: DifficultyStratum::Adversarial,
            },
            Self {
                label: "high_latency_3ticks".into(),
                v_fwd_min: 18.0,
                v_fwd_max: 30.0,
                control_latency_ticks: 3,
                chunk_length_m: 40.0,
                stratum: DifficultyStratum::Standard,
            },
            Self {
                label: "high_latency_4ticks".into(),
                v_fwd_min: 17.0,
                v_fwd_max: 28.0,
                control_latency_ticks: 4,
                chunk_length_m: 42.0,
                stratum: DifficultyStratum::DualFeasible,
            },
            Self {
                label: "high_speed_band".into(),
                v_fwd_min: 24.0,
                v_fwd_max: 36.0,
                control_latency_ticks: 2,
                chunk_length_m: 44.0,
                stratum: DifficultyStratum::Standard,
            },
            Self {
                label: "compact_chunks_calm".into(),
                v_fwd_min: 16.0,
                v_fwd_max: 26.0,
                control_latency_ticks: 1,
                chunk_length_m: 30.0,
                stratum: DifficultyStratum::Calm,
            },
            Self {
                label: "adversarial_max_lat2".into(),
                v_fwd_min: 20.0,
                v_fwd_max: 34.0,
                control_latency_ticks: 2,
                chunk_length_m: 38.0,
                stratum: DifficultyStratum::Adversarial,
            },
        ]
    }
}

/// Measured certification, dual-feasibility, and clearance statistics for one stress config.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StressPointOutcome {
    pub label: String,
    pub stratum: DifficultyStratum,
    pub control_latency_ticks: u16,
    pub chunks_tested: usize,
    pub certified_survival_chunks: usize,
    pub dual_feasible_chunks: usize,
    pub conflict_chunks: usize,
    pub lead_time_violations: usize,
    pub min_witness_clearance_m: f64,
    pub survival_certification_rate: f64,
    pub dual_feasibility_rate: f64,
}

/// Complete generator stress sweep across latency, velocity envelope, and difficulty strata.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeneratorStressMatrix {
    pub base_seed: u64,
    pub chunks_per_point: usize,
    pub total_chunks_audited: usize,
    pub total_lead_time_violations: usize,
    pub outcomes: Vec<StressPointOutcome>,
}

impl GeneratorStressMatrix {
    /// Formats stress matrix outcomes as a Markdown table.
    pub fn to_markdown_table(&self) -> String {
        let mut s = String::from(
            "| Stress Profile | Stratum | Latency (ticks) | Chunks | Survival Cert (%) | Dual Feasible (%) | Lead Violations | Min Clearance (m) |\n| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |\n",
        );
        for o in &self.outcomes {
            s.push_str(&format!(
                "| `{}` | `{}` | {} | {} | {:.1}% | {:.1}% | {} | {:.3} |\n",
                o.label,
                o.stratum.as_str(),
                o.control_latency_ticks,
                o.chunks_tested,
                o.survival_certification_rate * 100.0,
                o.dual_feasibility_rate * 100.0,
                o.lead_time_violations,
                o.min_witness_clearance_m
            ));
        }
        s
    }

    /// Exports stress matrix outcomes as CSV.
    pub fn to_csv(&self) -> String {
        let mut s = String::from(
            "label,stratum,latency_ticks,chunks_tested,certified_survival,dual_feasible,conflict_chunks,lead_violations,min_clearance_m\n",
        );
        for o in &self.outcomes {
            s.push_str(&format!(
                "{},{},{},{},{},{},{},{},{:.4}\n",
                o.label,
                o.stratum.as_str(),
                o.control_latency_ticks,
                o.chunks_tested,
                o.certified_survival_chunks,
                o.dual_feasible_chunks,
                o.conflict_chunks,
                o.lead_time_violations,
                o.min_witness_clearance_m
            ));
        }
        s
    }
}

/// Evaluates generator soundness and witness certification across all `points`.
pub fn run_generator_stress_matrix(
    base_seed: u64,
    chunks_per_point: usize,
    points: &[StressPointConfig],
    base_config: &WorldConfig,
) -> GeneratorStressMatrix {
    let mut outcomes = Vec::with_capacity(points.len());
    let mut total_chunks = 0usize;
    let mut total_violations = 0usize;

    for (idx, pt) in points.iter().enumerate() {
        let mut cfg = base_config.clone();
        cfg.v_fwd_min = pt.v_fwd_min;
        cfg.v_fwd_max = pt.v_fwd_max;
        cfg.control_latency_ticks = pt.control_latency_ticks;
        cfg.chunk_length_m = pt.chunk_length_m;

        let seed = base_seed.wrapping_add((idx as u64 + 1) * 7919);
        let audit = audit_chunk_stream(seed, pt.stratum, chunks_per_point, &cfg);
        let n = audit.total_chunks_audited.max(1) as f64;

        total_chunks += audit.total_chunks_audited;
        total_violations += audit.lead_time_violations;

        outcomes.push(StressPointOutcome {
            label: pt.label.clone(),
            stratum: pt.stratum,
            control_latency_ticks: pt.control_latency_ticks,
            chunks_tested: audit.total_chunks_audited,
            certified_survival_chunks: audit.certified_survival_chunks,
            dual_feasible_chunks: audit.dual_feasible_chunks,
            conflict_chunks: audit.conflict_chunks,
            lead_time_violations: audit.lead_time_violations,
            min_witness_clearance_m: audit.min_witness_clearance_m,
            survival_certification_rate: (audit.certified_survival_chunks as f64) / n,
            dual_feasibility_rate: (audit.dual_feasible_chunks as f64) / n,
        });
    }

    GeneratorStressMatrix {
        base_seed,
        chunks_per_point,
        total_chunks_audited: total_chunks,
        total_lead_time_violations: total_violations,
        outcomes,
    }
}
