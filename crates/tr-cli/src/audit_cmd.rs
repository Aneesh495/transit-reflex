use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};
use tr_replay::{
    audit_replay_forensics, build_merkle_replay_archive, verify_merkle_archive_integrity,
    MerkleReplayArchive, ReplayBundle, ReplayForensicSummary,
};
use tr_safety::{build_global_invariant_ledger, GlobalInvariantLedger};
use tr_verify::{
    assemble_signed_attestation, run_cross_mode_audit_matrix, run_extended_negative_controls,
    run_semantic_negative_controls, AuditMatrixReport, SignedAttestationBundle,
};
use tr_world::WorldConfig;

/// Consolidated deep forensic + invariant + negative-control + Merkle audit bundle output.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DeepForensicsOutput {
    pub attestation: SignedAttestationBundle,
    pub cross_mode_matrix: AuditMatrixReport,
    pub collect_forensics: ReplayForensicSummary,
    pub collect_merkle: MerkleReplayArchive,
    pub merkle_verified: bool,
    pub invariant_ledger: GlobalInvariantLedger,
}

/// Executes deep forensic, invariant, cross-mode, and Merkle audits on `bundle_dir` and writes outputs.
pub fn run_deep_forensics_audit(
    bundle_dir: &Path,
    out_dir: &Path,
) -> Result<DeepForensicsOutput, String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let cfg = WorldConfig::default();

    let collect: ReplayBundle = serde_json::from_slice(
        &fs::read(bundle_dir.join("collect_replay.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let avoid: ReplayBundle = serde_json::from_slice(
        &fs::read(bundle_dir.join("avoid_replay.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;

    let mut neg_controls = run_semantic_negative_controls(bundle_dir, &out_dir.join("neg_std"))?;
    let ext_controls = run_extended_negative_controls(bundle_dir, &out_dir.join("neg_ext"))?;
    neg_controls.extend(ext_controls);

    let attestation = assemble_signed_attestation(bundle_dir, neg_controls)?;
    let cross_mode_matrix = run_cross_mode_audit_matrix(&collect, &avoid, &cfg);
    let collect_forensics = audit_replay_forensics(&collect, 32)?;
    let collect_merkle = build_merkle_replay_archive(&collect, 600);
    let merkle_verified = verify_merkle_archive_integrity(&collect_merkle);
    let invariant_ledger = build_global_invariant_ledger(&[42, 77, 2026], 60, 120, &cfg);

    let result = DeepForensicsOutput {
        attestation,
        cross_mode_matrix,
        collect_forensics,
        collect_merkle,
        merkle_verified,
        invariant_ledger,
    };

    fs::write(
        out_dir.join("deep_forensics.json"),
        serde_json::to_vec_pretty(&result).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("attestation_report.md"),
        result.attestation.to_markdown(),
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("forensics_summary.md"),
        result.collect_forensics.to_markdown(),
    )
    .map_err(|e| e.to_string())?;

    Ok(result)
}
