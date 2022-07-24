use std::fs;
use std::path::Path;

use tr_adapter::official_target_matrix;
use tr_gen::{audit_composite_suite, catalog_pattern_matrix};
use tr_safety::audit_regulator_edges;
use tr_world::WorldConfig;

use crate::demo::git_source_sha;

/// Exports deterministic reproducible Markdown & CSV fixture tables summarizing pattern witnesses,
/// composite scenarios, regulator conservatism audits, and target authorization status.
pub fn export_verified_doc_tables(out_dir: &Path) -> Result<(), String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let cfg = WorldConfig::default();
    let sha = git_source_sha();

    let patterns = catalog_pattern_matrix(20261206, &cfg);
    let mut pat_md = String::from(
        "| Pattern Archetype | Survival Certified | Avoid Witness Feasible |\n\
         |---|---|---|\n",
    );
    for &(pat, surv_ok, avoid_ok) in &patterns {
        pat_md.push_str(&format!(
            "| `{}` | {} | {} |\n",
            pat.as_str(),
            surv_ok,
            avoid_ok,
        ));
    }
    fs::write(out_dir.join("pattern_matrix.md"), pat_md).map_err(|e| e.to_string())?;

    let composite = audit_composite_suite(2026, &cfg);
    let mut comp_md = String::from(
        "| Composite Scenario | Certified | Dual-Feasible | Collect Coins | Min Clearance (m) |\n\
         |---|---|---|---|---|\n",
    );
    for sc in &composite.scenarios {
        comp_md.push_str(&format!(
            "| `{}` | {} | {} | {} | {:.3} |\n",
            sc.scenario.as_str(),
            sc.survival_certified,
            sc.avoid_coins_feasible,
            sc.collect_coins,
            sc.min_survival_clearance_m
        ));
    }
    fs::write(out_dir.join("composite_matrix.md"), comp_md).map_err(|e| e.to_string())?;

    let safety = audit_regulator_edges(400, 20261206, &cfg);
    let mut safe_md = String::from(
        "| Regulator Edge | Samples | Abstract Safe | False-Safe Violations | Conservative Overapprox |\n\
         |---|---|---|---|---|\n",
    );
    for cat in &safety.categories {
        safe_md.push_str(&format!(
            "| `{:?}` | {} | {} | {} | {} |\n",
            cat.edge,
            cat.samples_tested,
            cat.abstract_safe_count,
            cat.false_safe_violations,
            cat.conservative_overapprox_blocks
        ));
    }
    fs::write(out_dir.join("safety_edges.md"), safe_md).map_err(|e| e.to_string())?;

    let targets = official_target_matrix("workspace-head");
    let json = serde_json::to_vec_pretty(&serde_json::json!({
        "source_sha": sha,
        "patterns": patterns,
        "composite": composite,
        "safety_edge_audit": safety,
        "targets": targets,
    }))
    .map_err(|e| e.to_string())?;
    fs::write(out_dir.join("verified_tables.json"), json).map_err(|e| e.to_string())?;
    Ok(())
}
