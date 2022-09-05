use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_obs::{LatencyBuffer, StructuredObs};
use tr_planner::{ObservationAgent, PlannerConfig, SafeTimedPlanner};
use tr_replay::{
    build_merkle_replay_archive, replay_bundle, verify_merkle_archive_integrity, ReplayBundle,
};
use tr_world::{step_world, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

/// Individual cross-mode invariance assertion outcome.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct InvarianceAssertionRow {
    pub check_id: String,
    pub passed: bool,
    pub detail: String,
}

/// Consolidated cross-mode regression and Merkle archive verification report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AuditMatrixReport {
    pub total_checks: usize,
    pub passed_checks: usize,
    pub all_passed: bool,
    pub assertions: Vec<InvarianceAssertionRow>,
}

/// Executes deterministic cross-seed replay invariance, theme palette determinism,
/// objective divergence checks, and Merkle archive tamper sensitivity verification.
pub fn run_cross_mode_audit_matrix(
    collect_bundle: &ReplayBundle,
    avoid_bundle: &ReplayBundle,
    config: &WorldConfig,
) -> AuditMatrixReport {
    let mut assertions = Vec::new();
    let mut push = |id: &str, ok: bool, detail: String| {
        assertions.push(InvarianceAssertionRow {
            check_id: id.to_string(),
            passed: ok,
            detail,
        });
    };

    // 1. Re-execute both bundles from tick 0 and verify exact state hash invariance.
    let re_col = replay_bundle(collect_bundle);
    let col_ok = re_col
        .as_ref()
        .is_ok_and(|r| r.final_state_hash == collect_bundle.final_state_hash);
    push(
        "TR-INV-01",
        col_ok,
        format!("collect final hash match={}", col_ok),
    );

    let re_av = replay_bundle(avoid_bundle);
    let av_ok = re_av
        .as_ref()
        .is_ok_and(|r| r.final_state_hash == avoid_bundle.final_state_hash);
    push(
        "TR-INV-02",
        av_ok,
        format!("avoid final hash match={}", av_ok),
    );

    // 2. Build Merkle archives and verify clean integrity + tamper rejection sensitivity.
    let mut archive = build_merkle_replay_archive(collect_bundle, 120);
    let clean_merkle = verify_merkle_archive_integrity(&archive);
    push(
        "TR-INV-03",
        clean_merkle,
        format!("merkle leaves={} root={:.12}", archive.leaves.len(), archive.merkle_root_sha256),
    );

    if let Some(first_leaf) = archive.leaves.first_mut() {
        first_leaf.window_digest.push_str("ff");
    }
    let tamper_rejected = !verify_merkle_archive_integrity(&archive);
    push(
        "TR-INV-04",
        tamper_rejected,
        format!("tampered leaf rejected={}", tamper_rejected),
    );

    // 3. Verify identical physics state hashes across distinct visual ThemeVariants.
    let run_theme = |th: ThemeVariant| -> String {
        let gen = ChunkGenerator::new(909, DifficultyStratum::Standard, config.clone());
        let mut w = WorldState::new(909, DifficultyStratum::Standard, th, config.clone());
        let mut lat = LatencyBuffer::new(config.control_latency_ticks);
        let mut agent = SafeTimedPlanner::new(PlannerConfig::survive_collect());
        for _ in 0..120 {
            gen.ensure_horizon(&mut w);
            let obs = StructuredObs::extract(&w, lat.pending()).expect("finite obs");
            let act = agent.decide(&obs, config).action;
            let eff = lat.push_and_pop(act);
            step_world(&mut w, eff);
        }
        w.state_hash_hex()
    };
    let h_mag = run_theme(ThemeVariant::MagRailSector9);
    let h_cop = run_theme(ThemeVariant::CopperViaduct);
    let theme_phys_inv = h_mag == h_cop;
    push(
        "TR-INV-05",
        theme_phys_inv,
        format!("theme physics invariance={}", theme_phys_inv),
    );

    // 4. Verify DualFeasible coin separation (`collect_coins >= avoid_coins` and avoid deaths == 0).
    let sep_ok = collect_bundle.coins_collected >= avoid_bundle.coins_collected
        && avoid_bundle.deaths_count == 0;
    push(
        "TR-INV-06",
        sep_ok,
        format!(
            "collect_coins={} >= avoid_coins={} (avoid_deaths={})",
            collect_bundle.coins_collected,
            avoid_bundle.coins_collected,
            avoid_bundle.deaths_count
        ),
    );

    let passed_checks = assertions.iter().filter(|a| a.passed).count();
    let total_checks = assertions.len();
    AuditMatrixReport {
        total_checks,
        passed_checks,
        all_passed: passed_checks == total_checks,
        assertions,
    }
}
