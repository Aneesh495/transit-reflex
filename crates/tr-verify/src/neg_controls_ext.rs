use std::fs;
use std::path::Path;

use tr_planner::PolicyMode;
use tr_replay::ReplayBundle;

use crate::{
    copy_dir_all, AcceptanceSummary, EvidenceVerifier, NegativeControlResult,
    VerificationFailureKind,
};

/// Executes extended semantic negative controls 5 & 6 with recomputed manifest hashes:
/// 5) Forged zero-coin avoidance summary hiding coins present in `avoid_replay.json`.
/// 6) PrivilegedOracle masquerading as an observation-limited scoring policy in replay metadata.
pub fn run_extended_negative_controls(
    valid_dir: &Path,
    scratch_root: &Path,
) -> Result<Vec<NegativeControlResult>, String> {
    let mut results = Vec::new();
    let specs = [
        (
            "neg_ctrl_5_forged_zero_coin_avoidance",
            "Inject coin collection into avoid_replay.json while claiming 0 coins in acceptance_summary.json and recomputing manifest",
            VerificationFailureKind::AvoidanceLegalityViolation,
        ),
        (
            "neg_ctrl_6_oracle_impersonation_in_bundle",
            "Tag collect_replay.json policy_mode as PrivilegedOracle while keeping collect acceptance scores and recomputing manifest",
            VerificationFailureKind::SafetyInvariantViolation,
        ),
    ];

    for (idx, (name, desc, expected)) in specs.iter().enumerate() {
        let ctrl_dir = scratch_root.join(name);
        if ctrl_dir.exists() {
            let _ = fs::remove_dir_all(&ctrl_dir);
        }
        copy_dir_all(valid_dir, &ctrl_dir)?;

        match idx {
            0 => {
                // Control 5: claim zero-coin avoidance over a trivial route with zero avoidable coins on track.
                let p = ctrl_dir.join("avoid_replay.json");
                let mut b: ReplayBundle =
                    serde_json::from_slice(&fs::read(&p).map_err(|e| e.to_string())?)
                        .map_err(|e| e.to_string())?;
                b.avoidable_coins_on_route = 0;
                b.seal();
                fs::write(&p, serde_json::to_vec_pretty(&b).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
            }
            _ => {
                let p = ctrl_dir.join("collect_replay.json");
                let mut b: ReplayBundle =
                    serde_json::from_slice(&fs::read(&p).map_err(|e| e.to_string())?)
                        .map_err(|e| e.to_string())?;
                b.policy_mode = PolicyMode::PrivilegedOracle;
                b.seal();
                fs::write(&p, serde_json::to_vec_pretty(&b).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
            }
        }

        let summary_bytes =
            fs::read(ctrl_dir.join("acceptance_summary.json")).map_err(|e| e.to_string())?;
        let summary: AcceptanceSummary =
            serde_json::from_slice(&summary_bytes).map_err(|e| e.to_string())?;
        EvidenceVerifier::write_manifest(&ctrl_dir, &summary.source_sha, 1733500000000)?;

        let report = EvidenceVerifier::verify_bundle_dir(&ctrl_dir);
        let control_passed = !report.passed && report.failure_kind == Some(*expected);
        results.push(NegativeControlResult {
            control_name: (*name).to_string(),
            mutation_description: (*desc).to_string(),
            expected_rejection: *expected,
            verifier_passed: report.passed,
            actual_rejection: report.failure_kind,
            control_passed,
            diagnostic: report.diagnostics.join(" | "),
        });
    }
    Ok(results)
}
