use std::fs;
use std::path::Path;

use tr_verify::AcceptanceSummary;

/// Writes a concise, publishable Markdown and CSV evidence rollup from `AcceptanceSummary`
/// without any fabricated metrics or prose embellishment.
pub fn export_acceptance_reports(summary: &AcceptanceSummary, out_dir: &Path) -> Result<(), String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;

    let md = format!(
        "# Acceptance Run Rollup (`{}`)\n\n\
        - Source SHA: `{}`\n\
        - Hardware profile: `{}`\n\
        - Master seed: `{}`\n\
        - Stratified chunks: `{} / {}` completed\n\
        - SurviveCollect coins: `{} / {}` reachable (`{:.1}%`), deaths: `{}`\n\
        - SurviveAvoidCoins coins: `{}` on route with `{}` avoidable coins, deaths: `{}`\n\
        - Headless soak ticks completed: `{}`\n\
        - Finite continuous realtime soak per run: `{:.2}s`\n\
        - Regulator safety false-safe violations: `{}`\n\
        - Lifecycle counters (pause/resume/disconnect/restart/restore): `{}/{}/{}/{}/{}`\n",
        summary.run_id,
        summary.source_sha,
        summary.hardware_profile,
        summary.seed,
        summary.completed_chunks,
        summary.attempted_chunks,
        summary.collect_coins,
        summary.collect_reachable_opportunities,
        summary.collect_opportunity_fraction * 100.0,
        summary.collect_deaths,
        summary.avoid_coins,
        summary.avoidable_coins_on_route,
        summary.avoid_deaths,
        summary.soak_ticks_completed,
        summary.realtime_soak_secs,
        summary.safety_false_safe_violations,
        summary.pause_count,
        summary.resume_count,
        summary.disconnect_count,
        summary.restart_count,
        summary.restore_count,
    );
    fs::write(out_dir.join("summary_rollup.md"), md).map_err(|e| e.to_string())?;

    let csv = format!(
        "run_id,source_sha,seed,attempted_chunks,completed_chunks,collect_coins,collect_reachable,collect_opp_frac,avoid_coins,avoidable_coins,collect_deaths,avoid_deaths,soak_ticks,realtime_secs,false_safe\n\
        {},{},{},{},{},{},{},{:.6},{},{},{},{},{},{:.3},{}\n",
        summary.run_id,
        summary.source_sha,
        summary.seed,
        summary.attempted_chunks,
        summary.completed_chunks,
        summary.collect_coins,
        summary.collect_reachable_opportunities,
        summary.collect_opportunity_fraction,
        summary.avoid_coins,
        summary.avoidable_coins_on_route,
        summary.collect_deaths,
        summary.avoid_deaths,
        summary.soak_ticks_completed,
        summary.realtime_soak_secs,
        summary.safety_false_safe_violations,
    );
    fs::write(out_dir.join("summary_rollup.csv"), csv).map_err(|e| e.to_string())?;
    Ok(())
}
