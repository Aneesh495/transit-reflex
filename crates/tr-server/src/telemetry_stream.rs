use serde::Serialize;
use tr_adapter::{official_target_matrix, CorridorViewportCalib, TargetProfileDescriptor};
use tr_gen::{audit_composite_suite, CompositeSuiteReport};
use tr_learned::{run_feature_ablation_suite, AblationResultRow};
use tr_safety::{
    audit_regulator_edges, run_boundary_manifold_fuzz, BoundaryFuzzReport, EdgeAuditReport,
};
use tr_world::WorldConfig;

/// Combined safety audit & boundary fuzzing payload exposed via `/api/safety-audit`.
#[derive(Debug, Clone, Serialize)]
pub struct SafetyAuditResponse {
    pub seed: u64,
    pub edge_audit: EdgeAuditReport,
    pub boundary_fuzz: BoundaryFuzzReport,
}

/// Target compliance matrix and adapter viewport calibration payload via `/api/adapter-status`.
#[derive(Debug, Clone, Serialize)]
pub struct AdapterStatusResponse {
    pub protocol: &'static str,
    pub source_sha: String,
    pub targets: Vec<TargetProfileDescriptor>,
    pub default_calibration: CorridorViewportCalib,
}

/// Computes live safety invariant audit and manifold stress fuzzer stats for `seed`.
pub fn build_safety_audit_payload(seed: u64, config: &WorldConfig) -> SafetyAuditResponse {
    let edge_audit = audit_regulator_edges(250, seed, config);
    let boundary_fuzz = run_boundary_manifold_fuzz(800, seed ^ 0x55AA, config);
    SafetyAuditResponse {
        seed,
        edge_audit,
        boundary_fuzz,
    }
}

/// Returns the target coverage & SYBO ToS compliance status response.
pub fn build_adapter_status_payload(source_sha: &str) -> AdapterStatusResponse {
    AdapterStatusResponse {
        protocol: tr_adapter::ADAPTER_PROTOCOL_VERSION,
        source_sha: source_sha.to_string(),
        targets: official_target_matrix("workspace-verified"),
        default_calibration: CorridorViewportCalib::default(),
    }
}

/// Computes live 8-scenario composite dual-feasible audit report.
pub fn build_composite_suite_payload(seed: u64, config: &WorldConfig) -> CompositeSuiteReport {
    audit_composite_suite(seed, config)
}

/// Executes 4-way feature ablation check for the diagnostics panel.
pub fn build_ablation_payload(seed: u64, config: &WorldConfig) -> Vec<AblationResultRow> {
    run_feature_ablation_suite(seed, seed.wrapping_add(17), 5, config)
}
