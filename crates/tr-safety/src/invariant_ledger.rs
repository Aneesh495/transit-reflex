use serde::{Deserialize, Serialize};
use tr_world::{Action, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

use crate::boundary_fuzzer::run_boundary_manifold_fuzz;
use crate::cbf_certificate::certify_discrete_cbf_trace;
use crate::invariant::{audit_regulator_edges, check_domain_scope};
use crate::reachability_tree::verify_escape_reachability_tree;

/// Per-seed consolidated safety invariant audit row joining edge, fuzz, CBF, and escape checks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SeedInvariantRow {
    pub seed: u64,
    pub total_edges_checked: usize,
    pub edge_false_safe_violations: usize,
    pub boundary_fuzz_iterations: usize,
    pub boundary_false_safe_violations: usize,
    pub cbf_certified_steps: usize,
    pub cbf_all_certified: bool,
    pub escape_paths_verified: usize,
    pub in_declared_domain: bool,
    pub min_safe_margin_m: f64,
}

/// Multi-seed safety invariant ledger certifying zero false-safe edge or manifold violations.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GlobalInvariantLedger {
    pub seeds: Vec<u64>,
    pub rows: Vec<SeedInvariantRow>,
    pub total_checks_executed: usize,
    pub total_false_safe_violations: usize,
    pub global_min_margin_m: f64,
}

impl GlobalInvariantLedger {
    /// Renders a Markdown invariant verification summary table.
    pub fn to_markdown_table(&self) -> String {
        let mut out = String::from(
            "| Seed | Edges Checked | Fuzz Samples | False-Safe Violations | CBF Certified | Escape Paths | Min Margin (m) |\n| ---: | ---: | ---: | ---: | :---: | ---: | ---: |\n",
        );
        for r in &self.rows {
            out.push_str(&format!(
                "| `{}` | {} | {} | {} | {} | {} | {:.4} |\n",
                r.seed,
                r.total_edges_checked,
                r.boundary_fuzz_iterations,
                r.edge_false_safe_violations + r.boundary_false_safe_violations,
                r.cbf_all_certified,
                r.escape_paths_verified,
                r.min_safe_margin_m
            ));
        }
        out
    }

    /// Exports an escaped LaTeX tabular snippet for formal engineering proof appendices.
    pub fn to_latex_table(&self) -> String {
        let mut out = String::from(
            "\\begin{tabular}{rrrrrrr}\n\\toprule\nSeed & Edges & Fuzz & False-Safe & CBF Steps & Escape & Min Margin (m) \\\\\n\\midrule\n",
        );
        for r in &self.rows {
            out.push_str(&format!(
                "{} & {} & {} & {} & {} & {} & {:.4} \\\\\n",
                r.seed,
                r.total_edges_checked,
                r.boundary_fuzz_iterations,
                r.edge_false_safe_violations + r.boundary_false_safe_violations,
                r.cbf_certified_steps,
                r.escape_paths_verified,
                r.min_safe_margin_m
            ));
        }
        out.push_str("\\bottomrule\n\\end{tabular}\n");
        out
    }
}

/// Evaluates formal safety proofs across `seeds` and aggregates global false-safe tallies.
pub fn build_global_invariant_ledger(
    seeds: &[u64],
    edge_samples_per_seed: usize,
    fuzz_samples_per_seed: usize,
    config: &WorldConfig,
) -> GlobalInvariantLedger {
    let mut rows = Vec::with_capacity(seeds.len());
    let mut total_checks = 0usize;
    let mut total_violations = 0usize;
    let mut global_min_margin = f64::INFINITY;

    for &seed in seeds {
        let edge_rep = audit_regulator_edges(edge_samples_per_seed.max(10), seed, config);
        let fuzz_rep = run_boundary_manifold_fuzz(fuzz_samples_per_seed.max(20), seed, config);
        let w = WorldState::new(
            seed,
            DifficultyStratum::Standard,
            ThemeVariant::MagRailSector9,
            config.clone(),
        );
        let cbf = certify_discrete_cbf_trace(&w, &[Action::None; 12], 0.3, 0.1, config);
        let esc = verify_escape_reachability_tree(&w, 3, 4, config);
        let domain_ok = check_domain_scope(&w, config.control_latency_ticks).is_ok();

        let edge_count = edge_rep.total_samples;
        let row_violations =
            edge_rep.total_false_safe_violations + fuzz_rep.false_safe_violations;
        let min_margin = cbf.min_observed_barrier_h;

        total_checks += edge_count + fuzz_rep.iterations + cbf.total_steps;
        total_violations += row_violations;
        if min_margin.is_finite() {
            global_min_margin = global_min_margin.min(min_margin);
        }

        rows.push(SeedInvariantRow {
            seed,
            total_edges_checked: edge_count,
            edge_false_safe_violations: edge_rep.total_false_safe_violations,
            boundary_fuzz_iterations: fuzz_rep.iterations,
            boundary_false_safe_violations: fuzz_rep.false_safe_violations,
            cbf_certified_steps: cbf.total_steps,
            cbf_all_certified: cbf.all_steps_certified,
            escape_paths_verified: esc.surviving_leaf_paths,
            in_declared_domain: domain_ok,
            min_safe_margin_m: min_margin,
        });
    }

    GlobalInvariantLedger {
        seeds: seeds.to_vec(),
        rows,
        total_checks_executed: total_checks,
        total_false_safe_violations: total_violations,
        global_min_margin_m: if global_min_margin.is_finite() {
            global_min_margin
        } else {
            0.0
        },
    }
}
