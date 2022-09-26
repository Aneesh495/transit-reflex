pub mod audit_matrix;
pub mod audit_rules;
pub mod differential_oracle;
pub mod hash_audit_tree;
pub mod independent_physics;
pub mod neg_controls_ext;
pub mod replay_sanity;
pub mod report_bundle;
pub mod soak_certifier;

pub use audit_matrix::{run_cross_mode_audit_matrix, AuditMatrixReport, InvarianceAssertionRow};
pub use audit_rules::{evaluate_compliance_checklist, AuditRuleVerdict, ComplianceChecklistReport};
pub use differential_oracle::{audit_differential_stability, NumericalStabilityReport};
pub use hash_audit_tree::{
    compare_evidence_manifests, ArtifactDeltaEntry, BundleManifestComparison,
};
pub use independent_physics::{verify_independent_kinematics, IndependentPhysicsAudit};
pub use neg_controls_ext::run_extended_negative_controls;
pub use replay_sanity::{check_replay_structural_sanity, ReplaySanityReport};
pub use report_bundle::{assemble_signed_attestation, SignedAttestationBundle};
pub use soak_certifier::{
    certify_soak_endurance, EnduranceSoakCertificate, FULL_ENDURANCE_GATE_SECS,
};

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use tr_gen::ChunkGenerator;
use tr_planner::PolicyMode;
use tr_replay::{replay_bundle, ReplayBundle};
use tr_safety::audit_regulator_edges;
use tr_world::{DifficultyStratum, WorldConfig};

/// Manifest mapping relative artifact path to SHA-256 hex digest and byte length.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EvidenceManifest {
    pub format_version: u32,
    pub source_sha: String,
    pub created_unix_ms: u64,
    pub files: BTreeMap<String, ManifestEntry>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ManifestEntry {
    pub sha256: String,
    pub bytes: u64,
}

/// Top-level acceptance summary produced by `acceptance` and audited by `verify`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AcceptanceSummary {
    pub run_id: String,
    pub source_sha: String,
    pub hardware_profile: String,
    pub seed: u64,
    pub attempted_chunks: u64,
    pub completed_chunks: u64,
    pub collect_coins: u64,
    pub collect_reachable_opportunities: u64,
    pub collect_opportunity_fraction: f64,
    pub avoid_coins: u64,
    pub avoidable_coins_on_route: u64,
    pub collect_deaths: u64,
    pub avoid_deaths: u64,
    pub pause_count: u64,
    pub resume_count: u64,
    pub disconnect_count: u64,
    pub restart_count: u64,
    pub restore_count: u64,
    pub soak_ticks_completed: u64,
    pub realtime_soak_secs: f64,
    pub safety_false_safe_violations: usize,
    pub open_gates: Vec<String>,
}

/// Semantic rejection reasons emitted by the independent verifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum VerificationFailureKind {
    MissingArtifact,
    ManifestHashMismatch,
    SourceIdentityMissing,
    ObjectiveOrRollupMismatch,
    ReplayStateHashMismatch,
    SuppressedCollisionOrEventMismatch,
    TimeIntegrityOrSpeedRatioViolation,
    AvoidanceLegalityViolation,
    SafetyInvariantViolation,
}

/// Structured verification outcome.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VerificationReport {
    pub passed: bool,
    pub checked_files: usize,
    pub replayed_ticks: u64,
    pub safety_samples_audited: usize,
    pub failure_kind: Option<VerificationFailureKind>,
    pub diagnostics: Vec<String>,
}

/// Independent evidence verifier decoupled from evidence generation.
pub struct EvidenceVerifier;

impl EvidenceVerifier {
    /// Verifies an existing evidence directory end-to-end.
    pub fn verify_bundle_dir(dir: &Path) -> VerificationReport {
        let mut diagnostics = Vec::new();
        let manifest_path = dir.join("manifest.json");
        let summary_path = dir.join("acceptance_summary.json");
        let collect_path = dir.join("collect_replay.json");
        let avoid_path = dir.join("avoid_replay.json");

        for req in [&manifest_path, &summary_path, &collect_path, &avoid_path] {
            if !req.exists() {
                diagnostics.push(format!("missing required artifact: {}", req.display()));
                return VerificationReport {
                    passed: false,
                    checked_files: 0,
                    replayed_ticks: 0,
                    safety_samples_audited: 0,
                    failure_kind: Some(VerificationFailureKind::MissingArtifact),
                    diagnostics,
                };
            }
        }

        let manifest: EvidenceManifest = match fs::read(&manifest_path)
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok())
        {
            Some(m) => m,
            None => {
                diagnostics.push("failed to parse manifest.json".into());
                return fail_report(VerificationFailureKind::MissingArtifact, diagnostics);
            }
        };

        if manifest.source_sha.trim().is_empty() {
            diagnostics.push("manifest source_sha is empty".into());
            return fail_report(VerificationFailureKind::SourceIdentityMissing, diagnostics);
        }

        // 1. Verify SHA-256 of every file listed in manifest.json.
        let mut checked_files = 0usize;
        for (rel, entry) in &manifest.files {
            let p = dir.join(rel);
            let bytes = match fs::read(&p) {
                Ok(b) => b,
                Err(e) => {
                    diagnostics.push(format!("cannot read {}: {}", rel, e));
                    return fail_report(VerificationFailureKind::MissingArtifact, diagnostics);
                }
            };
            let actual_sha = sha256_hex(&bytes);
            if actual_sha != entry.sha256 || (bytes.len() as u64) != entry.bytes {
                diagnostics.push(format!("manifest mismatch for {}", rel));
                return fail_report(VerificationFailureKind::ManifestHashMismatch, diagnostics);
            }
            checked_files += 1;
        }

        // 2. Parse acceptance summary and replay bundles.
        let summary: AcceptanceSummary = match fs::read(&summary_path)
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok())
        {
            Some(s) => s,
            None => {
                diagnostics.push("invalid acceptance_summary.json".into());
                return fail_report(VerificationFailureKind::ObjectiveOrRollupMismatch, diagnostics);
            }
        };
        if summary.source_sha != manifest.source_sha {
            diagnostics.push("summary source_sha does not match manifest source_sha".into());
            return fail_report(VerificationFailureKind::SourceIdentityMissing, diagnostics);
        }
        if summary.completed_chunks > summary.attempted_chunks {
            diagnostics.push("completed_chunks exceeds attempted_chunks".into());
            return fail_report(VerificationFailureKind::ObjectiveOrRollupMismatch, diagnostics);
        }

        let collect_bundle: ReplayBundle = match fs::read(&collect_path)
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok())
        {
            Some(b) => b,
            None => {
                diagnostics.push("invalid collect_replay.json".into());
                return fail_report(VerificationFailureKind::ReplayStateHashMismatch, diagnostics);
            }
        };
        let avoid_bundle: ReplayBundle = match fs::read(&avoid_path)
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok())
        {
            Some(b) => b,
            None => {
                diagnostics.push("invalid avoid_replay.json".into());
                return fail_report(VerificationFailureKind::ReplayStateHashMismatch, diagnostics);
            }
        };

        // 3. Verify time-integrity, scoring eligibility, event consistency, and internal bundle SHA-256s.
        for (label, b) in [("collect", &collect_bundle), ("avoid", &avoid_bundle)] {
            if !b.policy_mode.is_scoring_eligible() {
                diagnostics.push(format!(
                    "{} bundle declares non-scoring-eligible policy {:?}",
                    label, b.policy_mode
                ));
                return fail_report(VerificationFailureKind::SafetyInvariantViolation, diagnostics);
            }
            if b.wall_elapsed_secs <= 0.0
                || !b.wall_elapsed_secs.is_finite()
                || b.wall_end_unix_ms < b.wall_start_unix_ms
                || b.sim_duration_secs <= 0.0
                || b.speed_ratio <= 0.0
                || !b.speed_ratio.is_finite()
            {
                diagnostics.push(format!("invalid wall/sim time accounting in {} bundle", label));
                return fail_report(
                    VerificationFailureKind::TimeIntegrityOrSpeedRatioViolation,
                    diagnostics,
                );
            }
            if b.deaths_count != b.death_events.len() as u64 {
                diagnostics.push(format!(
                    "{} deaths_count {} != death_events.len() {}",
                    label,
                    b.deaths_count,
                    b.death_events.len()
                ));
                return fail_report(
                    VerificationFailureKind::SuppressedCollisionOrEventMismatch,
                    diagnostics,
                );
            }
            if b.coins_collected != b.coin_events.len() as u64 {
                diagnostics.push(format!(
                    "{} coins_collected {} != coin_events.len() {}",
                    label,
                    b.coins_collected,
                    b.coin_events.len()
                ));
                return fail_report(
                    VerificationFailureKind::SuppressedCollisionOrEventMismatch,
                    diagnostics,
                );
            }
            if b.bundle_sha256 != b.compute_payload_sha256() {
                diagnostics.push(format!("{} internal payload sha256 mismatch", label));
                return fail_report(VerificationFailureKind::ReplayStateHashMismatch, diagnostics);
            }
        }

        // 4. Independently replay both bundles through trusted world physics & chunk generator.
        let mut total_replayed = 0u64;
        for (label, b) in [("collect", &collect_bundle), ("avoid", &avoid_bundle)] {
            let re = match replay_bundle(b) {
                Ok(r) => r,
                Err(e) => {
                    diagnostics.push(format!("{} replay error: {}", label, e));
                    return fail_report(VerificationFailureKind::ReplayStateHashMismatch, diagnostics);
                }
            };
            if re.final_state_hash != b.final_state_hash || !re.checkpoint_mismatches.is_empty() {
                diagnostics.push(format!("{} replay state hash mismatch", label));
                return fail_report(VerificationFailureKind::ReplayStateHashMismatch, diagnostics);
            }
            if re.deaths_count != b.deaths_count
                || re.coins_collected != b.coins_collected
                || re.near_misses != b.near_misses
            {
                diagnostics.push(format!(
                    "{} event count mismatch on independent replay (deaths {}/{}, coins {}/{})",
                    label, re.deaths_count, b.deaths_count, re.coins_collected, b.coins_collected
                ));
                return fail_report(
                    VerificationFailureKind::SuppressedCollisionOrEventMismatch,
                    diagnostics,
                );
            }
            total_replayed += re.total_ticks;
        }

        // 5. Cross-check rollup summary claims against replayed trajectories.
        if summary.collect_coins != collect_bundle.coins_collected
            || summary.avoid_coins != avoid_bundle.coins_collected
            || summary.collect_deaths != collect_bundle.deaths_count
            || summary.avoid_deaths != avoid_bundle.deaths_count
        {
            diagnostics.push("acceptance_summary rollup disagrees with replayed bundles".into());
            return fail_report(VerificationFailureKind::ObjectiveOrRollupMismatch, diagnostics);
        }

        // 6. Verify avoidance legality on DualFeasible benchmark.
        if avoid_bundle.policy_mode == PolicyMode::SurviveAvoidCoins
            && avoid_bundle.stratum == DifficultyStratum::DualFeasible
        {
            if avoid_bundle.coins_collected > 0 {
                diagnostics.push("avoidance bundle touched coins on certified dual-feasible track".into());
                return fail_report(VerificationFailureKind::AvoidanceLegalityViolation, diagnostics);
            }
            if avoid_bundle.avoidable_coins_on_route == 0 {
                diagnostics.push("avoidance bundle route contained zero avoidable coins (trivial empty route)".into());
                return fail_report(VerificationFailureKind::AvoidanceLegalityViolation, diagnostics);
            }
            let gen = ChunkGenerator::new(avoid_bundle.seed, avoid_bundle.stratum, avoid_bundle.config.clone());
            for idx in 0..summary.completed_chunks.min(20) {
                let c = gen.next_certified_chunk(idx, (idx as f64) * avoid_bundle.config.chunk_length_m);
                let ok = c.witness.as_ref().map(|w| w.avoid_coins_feasible).unwrap_or(false);
                if !ok {
                    diagnostics.push(format!("chunk {} lacks certified coin-avoidance witness", idx));
                    return fail_report(VerificationFailureKind::AvoidanceLegalityViolation, diagnostics);
                }
            }
        }

        // 7. Independently audit closed safety invariant across regulator edges.
        let edge_audit = audit_regulator_edges(300, summary.seed, &WorldConfig::default());
        if !edge_audit.closed_invariant_verified || edge_audit.total_false_safe_violations > 0 {
            diagnostics.push("regulator edge conservatism audit failed".into());
            return fail_report(VerificationFailureKind::SafetyInvariantViolation, diagnostics);
        }

        VerificationReport {
            passed: true,
            checked_files,
            replayed_ticks: total_replayed,
            safety_samples_audited: edge_audit.total_samples,
            failure_kind: None,
            diagnostics,
        }
    }

    /// Builds a fresh valid `manifest.json` over all files in `dir` (except `manifest.json` itself).
    pub fn write_manifest(dir: &Path, source_sha: &str, created_unix_ms: u64) -> Result<EvidenceManifest, String> {
        let mut files = BTreeMap::new();
        for entry in fs::read_dir(dir).map_err(|e| e.to_string())? {
            let entry = entry.map_err(|e| e.to_string())?;
            let path = entry.path();
            if path.is_file() {
                let name = entry.file_name().to_string_lossy().to_string();
                if name == "manifest.json" || name.ends_with(".tmp") {
                    continue;
                }
                let bytes = fs::read(&path).map_err(|e| e.to_string())?;
                files.insert(
                    name,
                    ManifestEntry {
                        sha256: sha256_hex(&bytes),
                        bytes: bytes.len() as u64,
                    },
                );
            }
        }
        let manifest = EvidenceManifest {
            format_version: 1,
            source_sha: source_sha.to_string(),
            created_unix_ms,
            files,
        };
        let json = serde_json::to_vec_pretty(&manifest).map_err(|e| e.to_string())?;
        fs::write(dir.join("manifest.json"), json).map_err(|e| e.to_string())?;
        Ok(manifest)
    }
}

/// Outcome of a single semantic negative control mutation test.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NegativeControlResult {
    pub control_name: String,
    pub mutation_description: String,
    pub expected_rejection: VerificationFailureKind,
    pub verifier_passed: bool,
    pub actual_rejection: Option<VerificationFailureKind>,
    pub control_passed: bool,
    pub diagnostic: String,
}

/// Executes 4 real domain-specific semantic negative controls on copies of a valid evidence bundle.
/// Every control recomputes ordinary `manifest.json` SHA-256 hashes so only deep semantic
/// verification catches the forgery!
pub fn run_semantic_negative_controls(valid_dir: &Path, scratch_root: &Path) -> Result<Vec<NegativeControlResult>, String> {
    let mut results = Vec::new();
    let controls = [
        (
            "neg_ctrl_1_mutated_objective_claim",
            "Inflate collect_coins claim in acceptance_summary.json while recomputing manifest SHA-256",
            VerificationFailureKind::ObjectiveOrRollupMismatch,
        ),
        (
            "neg_ctrl_2_mutated_seed_identity",
            "Change replay seed in collect_replay.json while keeping schema valid and recomputing manifest SHA-256",
            VerificationFailureKind::ReplayStateHashMismatch,
        ),
        (
            "neg_ctrl_3_suppressed_coin_or_collision_event",
            "Omit a recorded coin/collision event from rollup while recomputing payload & manifest SHA-256",
            VerificationFailureKind::SuppressedCollisionOrEventMismatch,
        ),
        (
            "neg_ctrl_4_spliced_trace_or_forged_speed",
            "Splice replay action stream and forge negative/invalid wall_elapsed_secs while recomputing manifest SHA-256",
            VerificationFailureKind::TimeIntegrityOrSpeedRatioViolation,
        ),
    ];

    for (idx, (name, desc, expected)) in controls.iter().enumerate() {
        let ctrl_dir = scratch_root.join(name);
        if ctrl_dir.exists() {
            let _ = fs::remove_dir_all(&ctrl_dir);
        }
        copy_dir_all(valid_dir, &ctrl_dir)?;

        match idx {
            0 => {
                // Control 1: Alter objective claim in acceptance_summary.json.
                let p = ctrl_dir.join("acceptance_summary.json");
                let mut s: AcceptanceSummary = serde_json::from_slice(&fs::read(&p).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
                s.collect_coins += 999;
                fs::write(&p, serde_json::to_vec_pretty(&s).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
            }
            1 => {
                // Control 2: Alter seed identity in collect_replay.json (with recomputed payload sha!).
                let p = ctrl_dir.join("collect_replay.json");
                let mut b: ReplayBundle = serde_json::from_slice(&fs::read(&p).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
                b.seed = b.seed.wrapping_add(1337);
                b.seal();
                fs::write(&p, serde_json::to_vec_pretty(&b).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
            }
            2 => {
                // Control 3: Suppress a coin event (or inject discrepancy in deaths_count vs event list) and reseal!
                let p = ctrl_dir.join("collect_replay.json");
                let mut b: ReplayBundle = serde_json::from_slice(&fs::read(&p).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
                if !b.coin_events.is_empty() {
                    b.coin_events.pop();
                } else {
                    b.deaths_count += 1;
                }
                b.seal();
                fs::write(&p, serde_json::to_vec_pretty(&b).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
            }
            _ => {
                // Control 4: Splice action stream + forge impossible negative elapsed time!
                let p = ctrl_dir.join("collect_replay.json");
                let mut b: ReplayBundle = serde_json::from_slice(&fs::read(&p).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
                if !b.actions.is_empty() {
                    b.actions[0] = (b.actions[0] + 1) % 5;
                }
                b.wall_elapsed_secs = -1.0;
                b.seal();
                fs::write(&p, serde_json::to_vec_pretty(&b).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
            }
        }

        // Recompute ordinary manifest SHA-256 hashes so naive hash-only verification would be fooled!
        let manifest_old: EvidenceManifest =
            serde_json::from_slice(&fs::read(ctrl_dir.join("manifest.json")).map_err(|e| e.to_string())?)
                .map_err(|e| e.to_string())?;
        EvidenceVerifier::write_manifest(
            &ctrl_dir,
            &manifest_old.source_sha,
            manifest_old.created_unix_ms,
        )?;

        let report = EvidenceVerifier::verify_bundle_dir(&ctrl_dir);
        let control_passed = !report.passed && report.failure_kind == Some(*expected);
        results.push(NegativeControlResult {
            control_name: (*name).to_string(),
            mutation_description: (*desc).to_string(),
            expected_rejection: *expected,
            verifier_passed: report.passed,
            actual_rejection: report.failure_kind,
            control_passed,
            diagnostic: report.diagnostics.join("; "),
        });
    }

    Ok(results)
}

fn copy_dir_all(src: &Path, dst: &Path) -> Result<(), String> {
    fs::create_dir_all(dst).map_err(|e| e.to_string())?;
    for entry in fs::read_dir(src).map_err(|e| e.to_string())? {
        let entry = entry.map_err(|e| e.to_string())?;
        let p = entry.path();
        if p.is_file() {
            fs::copy(&p, dst.join(entry.file_name())).map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}

fn fail_report(kind: VerificationFailureKind, diagnostics: Vec<String>) -> VerificationReport {
    VerificationReport {
        passed: false,
        checked_files: 0,
        replayed_ticks: 0,
        safety_samples_audited: 0,
        failure_kind: Some(kind),
        diagnostics,
    }
}

pub fn sha256_hex(bytes: &[u8]) -> String {
    let mut h = Sha256::new();
    h.update(bytes);
    h.finalize().iter().map(|b| format!("{:02x}", b)).collect()
}
