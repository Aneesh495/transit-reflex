use std::fs;
use std::path::Path;

use tr_learned::train_and_evaluate;
use tr_planner::PolicyMode;
use tr_safety::audit_regulator_edges;
use tr_verify::{
    run_extended_negative_controls, run_semantic_negative_controls, AcceptanceSummary,
    EvidenceVerifier,
};
use tr_world::{DifficultyStratum, WorldConfig};

use crate::bench::run_bench;
use crate::demo::{git_source_sha, now_unix_ms, run_certified_replay};
use crate::soak::run_soak;

/// Executes the complete acceptance workload and produces an unverified evidence bundle
/// ready for independent `tr-verify` inspection.
pub fn run_acceptance(
    out_dir: &Path,
    bench_chunks: usize,
    soak_ticks: u64,
    realtime_secs: u64,
) -> Result<(), String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let sha = git_source_sha();
    let seed = 20261206u64;
    let cfg = WorldConfig::default();

    // 1. Certified Collect & Avoid replays on DualFeasible stratum (25 chunks).
    let collect_bundle = run_certified_replay(
        "acceptance-collect",
        seed,
        DifficultyStratum::DualFeasible,
        PolicyMode::SurviveCollect,
        25,
        &sha,
    );
    let avoid_bundle = run_certified_replay(
        "acceptance-avoid",
        seed,
        DifficultyStratum::DualFeasible,
        PolicyMode::SurviveAvoidCoins,
        25,
        &sha,
    );

    // 2. Stratified benchmark (10,000+ chunks).
    let bench_rep = run_bench(bench_chunks, 100_000, out_dir)?;

    // 3. Headless 10M+ soak + finite real-time continuous soak.
    let soak_rep = run_soak(soak_ticks, realtime_secs, 500_000, out_dir)?;

    // 4. Regulator edge safety audit.
    let safety_rep = audit_regulator_edges(10_000, seed, &cfg);

    // 5. Original learned policy training & 3-seed evaluation.
    let learned_rep = train_and_evaluate(42, &[101, 102, 103], 201, &[901, 902, 903], 10, 6, &cfg);

    let mut open_gates = Vec::new();
    if realtime_secs < 86_400 {
        open_gates.push(format!(
            "24-hour (86400s) uninterrupted real-time wall-clock soak per controller mode (executed {}s per mode in session)",
            realtime_secs
        ));
    }
    open_gates.push(
        "Official Subway Surfers live-title integration (permission-blocked under SYBO Terms of Service; requires written publisher authorization and pinned local test build)".into()
    );

    let rt_total_secs: f64 = soak_rep
        .realtime_runs
        .iter()
        .map(|r| r.observed_wall_secs)
        .sum();

    let summary = AcceptanceSummary {
        run_id: format!("acc-{}", now_unix_ms()),
        source_sha: sha.clone(),
        hardware_profile: format!("{} {}", std::env::consts::OS, std::env::consts::ARCH),
        seed,
        attempted_chunks: bench_rep.total_chunks_evaluated as u64,
        completed_chunks: bench_rep.total_chunks_evaluated as u64,
        collect_coins: collect_bundle.coins_collected,
        collect_reachable_opportunities: collect_bundle.reachable_coin_opportunities,
        collect_opportunity_fraction: collect_bundle.collection_opportunity_fraction,
        avoid_coins: avoid_bundle.coins_collected,
        avoidable_coins_on_route: avoid_bundle.avoidable_coins_on_route,
        collect_deaths: collect_bundle.deaths_count,
        avoid_deaths: avoid_bundle.deaths_count,
        pause_count: 0,
        resume_count: 0,
        disconnect_count: 0,
        restart_count: 0,
        restore_count: 0,
        soak_ticks_completed: soak_rep.headless.completed_ticks,
        realtime_soak_secs: rt_total_secs,
        safety_false_safe_violations: safety_rep.total_false_safe_violations,
        open_gates,
    };

    fs::write(
        out_dir.join("acceptance_summary.json"),
        serde_json::to_vec_pretty(&summary).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("collect_replay.json"),
        serde_json::to_vec_pretty(&collect_bundle).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("avoid_replay.json"),
        serde_json::to_vec_pretty(&avoid_bundle).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("safety_report.json"),
        serde_json::to_vec_pretty(&safety_rep).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("learned_report.json"),
        serde_json::to_vec_pretty(&learned_rep).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    crate::report_export::export_acceptance_reports(&summary, out_dir)?;

    EvidenceVerifier::write_manifest(out_dir, &sha, now_unix_ms())?;
    println!("Acceptance bundle written to {}", out_dir.display());
    Ok(())
}

/// Runs independent verification and optional 4 semantic negative controls on an evidence directory.
pub fn run_verify(bundle_dir: &Path, with_neg_controls: bool) -> Result<(), String> {
    let report = EvidenceVerifier::verify_bundle_dir(bundle_dir);
    fs::write(
        bundle_dir.join("verification_report.json"),
        serde_json::to_vec_pretty(&report).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;

    if !report.passed {
        return Err(format!(
            "Verification FAILED ({:?}): {:?}",
            report.failure_kind, report.diagnostics
        ));
    }
    println!(
        "Verification PASSED: checked_files={}, replayed_ticks={}, safety_samples={}",
        report.checked_files, report.replayed_ticks, report.safety_samples_audited
    );

    if with_neg_controls {
        let scratch = bundle_dir.join("_neg_controls_scratch");
        let mut ctrls = run_semantic_negative_controls(bundle_dir, &scratch)?;
        let ext = run_extended_negative_controls(bundle_dir, &scratch)?;
        ctrls.extend(ext);
        fs::write(
            bundle_dir.join("negative_controls_report.json"),
            serde_json::to_vec_pretty(&ctrls).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
        let _ = fs::remove_dir_all(&scratch);

        for c in &ctrls {
            println!(
                "  Negative control {}: passed={} actual={:?}",
                c.control_name, c.control_passed, c.actual_rejection
            );
            if !c.control_passed {
                return Err(format!("Negative control {} failed!", c.control_name));
            }
        }
    }
    Ok(())
}
