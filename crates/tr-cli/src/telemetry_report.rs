use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};
use tr_adapter::{run_adapter_compliance_harness, AdapterHarnessAudit};
use tr_gen::{build_difficulty_calibration_corpus, DifficultyCalibrationCorpus};
use tr_safety::{analyze_speed_safety_envelope, build_global_invariant_ledger, GlobalInvariantLedger, SpeedEnvelopeAudit};
use tr_world::{audit_corridor_physics_continuity, Action, CorridorPhysicsAuditReport, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

/// Consolidated cross-subsystem diagnostics snapshot produced by CLI `diagnostics-bundle`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorkspaceDiagnosticsBundle {
    pub source_sha: String,
    pub speed_envelope: SpeedEnvelopeAudit,
    pub invariant_ledger: GlobalInvariantLedger,
    pub difficulty_corpus: DifficultyCalibrationCorpus,
    pub physics_continuity: CorridorPhysicsAuditReport,
    pub adapter_harness: AdapterHarnessAudit,
}

impl WorkspaceDiagnosticsBundle {
    /// Renders unified Markdown report suitable for release verification artifacts.
    pub fn to_markdown(&self) -> String {
        format!(
            "# Transit Reflex Workspace Diagnostics\n\n- Source SHA: `{}`\n- Theoretical Max Controllable Speed: `{:.2} m/s` (declared max `{:.1} m/s`, feasible={})\n- Multi-Seed Safety Checks Executed: `{}` | False-Safe Violations: `{}`\n- Official Subway Surfers Target Status: `{:?}` (Public play blocked: `{}`)\n\n## Physics Continuity\n\n{}\n\n## Stratum Calibration Corpus\n\n{}\n\n## Multi-Seed Safety Invariant Ledger\n\n{}\n",
            self.source_sha,
            self.speed_envelope.theoretical_max_safe_speed_mps,
            self.speed_envelope.declared_v_max,
            self.speed_envelope.all_declared_speeds_feasible,
            self.invariant_ledger.total_checks_executed,
            self.invariant_ledger.total_false_safe_violations,
            self.adapter_harness.subway_surfers_status,
            self.adapter_harness.public_play_rejected,
            self.physics_continuity.to_markdown(),
            self.difficulty_corpus.to_markdown(),
            self.invariant_ledger.to_markdown_table(),
        )
    }
}

/// Runs deterministic cross-crate diagnostics and persists JSON + Markdown reports in `out_dir`.
pub fn generate_workspace_diagnostics(
    seed_base: u64,
    out_dir: &Path,
) -> Result<WorkspaceDiagnosticsBundle, String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let cfg = WorldConfig::default();

    let speed_envelope = analyze_speed_safety_envelope(12, 22.0, &cfg);
    let invariant_ledger =
        build_global_invariant_ledger(&[seed_base, seed_base + 1, seed_base + 2], 40, 80, &cfg);
    let difficulty_corpus = build_difficulty_calibration_corpus(seed_base, 8, &cfg);

    let init_w = WorldState::new(seed_base, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg.clone());
    let acts = vec![Action::None; 30];
    let physics_continuity = audit_corridor_physics_continuity(&init_w, &acts, &cfg);
    let adapter_harness = run_adapter_compliance_harness("workspace-head");

    let bundle = WorkspaceDiagnosticsBundle {
        source_sha: crate::demo::git_source_sha(),
        speed_envelope,
        invariant_ledger,
        difficulty_corpus,
        physics_continuity,
        adapter_harness,
    };

    fs::write(
        out_dir.join("workspace_diagnostics.json"),
        serde_json::to_vec_pretty(&bundle).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("workspace_diagnostics.md"),
        bundle.to_markdown(),
    )
    .map_err(|e| e.to_string())?;

    Ok(bundle)
}
