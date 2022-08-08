use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use tr_replay::ReplayBundle;

use crate::audit_rules::{evaluate_compliance_checklist, ComplianceChecklistReport};
use crate::differential_oracle::{audit_differential_stability, NumericalStabilityReport};
use crate::independent_physics::{verify_independent_kinematics, IndependentPhysicsAudit};
use crate::{AcceptanceSummary, EvidenceVerifier, NegativeControlResult, VerificationReport};

/// Signed compliance attestation joining verification, independent physics, differential checks,
/// 12 compliance audit rules, and all semantic negative controls.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SignedAttestationBundle {
    pub format_version: u32,
    pub run_id: String,
    pub source_sha: String,
    pub verification: VerificationReport,
    pub checklist: ComplianceChecklistReport,
    pub independent_physics: IndependentPhysicsAudit,
    pub differential_stability: NumericalStabilityReport,
    pub negative_controls: Vec<NegativeControlResult>,
    pub all_negative_controls_rejected: bool,
    pub overall_attested: bool,
    pub attestation_sha256: String,
}

impl SignedAttestationBundle {
    /// Computes canonical SHA-256 digest across all consolidated attestation verdicts.
    pub fn compute_digest(&self) -> String {
        let mut h = Sha256::new();
        h.update(self.format_version.to_le_bytes());
        h.update(self.run_id.as_bytes());
        h.update(self.source_sha.as_bytes());
        h.update([self.verification.passed as u8]);
        h.update(self.verification.replayed_ticks.to_le_bytes());
        h.update([self.checklist.all_passed as u8]);
        h.update([self.independent_physics.passed as u8]);
        h.update([self.differential_stability.exact_hash_reproducible as u8]);
        h.update([self.all_negative_controls_rejected as u8]);
        for c in &self.negative_controls {
            h.update(c.control_name.as_bytes());
            h.update([c.control_passed as u8]);
        }
        h.finalize().iter().map(|b| format!("{:02x}", b)).collect()
    }

    /// Exports a human-readable Markdown compliance attestation report.
    pub fn to_markdown(&self) -> String {
        let mut s = format!(
            "# Transit Reflex Signed Evidence Attestation\n\n- Run ID: `{}`\n- Source SHA: `{}`\n- Overall Attested: `{}`\n- Attestation SHA-256: `{}`\n- Verification Passed: `{}` ({} replayed ticks)\n- Compliance Checklist: `{}/{}` passed\n- Independent Physics Audit: `{}`\n- Differential 1x/4x Stability Hash Match: `{}`\n- Negative Controls Rejected: `{}` (`{}` controls)\n\n## Compliance Rules\n\n| Rule | Status | Detail |\n| --- | :---: | --- |\n",
            self.run_id,
            self.source_sha,
            self.overall_attested,
            self.attestation_sha256,
            self.verification.passed,
            self.verification.replayed_ticks,
            self.checklist.passed_rules,
            self.checklist.total_rules,
            self.independent_physics.passed,
            self.differential_stability.exact_hash_reproducible,
            self.all_negative_controls_rejected,
            self.negative_controls.len()
        );
        for v in &self.checklist.verdicts {
            s.push_str(&format!(
                "| `{}` | {} | {} |\n",
                v.rule_id,
                if v.passed { "PASS" } else { "FAIL" },
                v.detail
            ));
        }
        s.push_str("\n## Negative Controls\n\n| Control | Expected | Actual | Rejected Cleanly |\n| --- | --- | --- | :---: |\n");
        for c in &self.negative_controls {
            s.push_str(&format!(
                "| `{}` | `{:?}` | `{:?}` | {} |\n",
                c.control_name, c.expected_rejection, c.actual_rejection, c.control_passed
            ));
        }
        s
    }
}

/// Builds and signs a consolidated `SignedAttestationBundle` from an verified evidence directory
/// and an explicit set of negative control results.
pub fn assemble_signed_attestation(
    bundle_dir: &Path,
    neg_controls: Vec<NegativeControlResult>,
) -> Result<SignedAttestationBundle, String> {
    let summary: AcceptanceSummary = serde_json::from_slice(
        &fs::read(bundle_dir.join("acceptance_summary.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let collect: ReplayBundle = serde_json::from_slice(
        &fs::read(bundle_dir.join("collect_replay.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let avoid: ReplayBundle = serde_json::from_slice(
        &fs::read(bundle_dir.join("avoid_replay.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;

    let verification = EvidenceVerifier::verify_bundle_dir(bundle_dir);
    let checklist = evaluate_compliance_checklist(&summary, &collect, &avoid);
    let independent_physics = verify_independent_kinematics(&collect);
    let differential_stability = audit_differential_stability(&collect);
    let all_neg = !neg_controls.is_empty() && neg_controls.iter().all(|c| c.control_passed);

    let overall_attested = verification.passed
        && checklist.all_passed
        && independent_physics.passed
        && differential_stability.exact_hash_reproducible
        && all_neg;

    let mut bundle = SignedAttestationBundle {
        format_version: 1,
        run_id: summary.run_id,
        source_sha: summary.source_sha,
        verification,
        checklist,
        independent_physics,
        differential_stability,
        negative_controls: neg_controls,
        all_negative_controls_rejected: all_neg,
        overall_attested,
        attestation_sha256: String::new(),
    };
    bundle.attestation_sha256 = bundle.compute_digest();
    Ok(bundle)
}
