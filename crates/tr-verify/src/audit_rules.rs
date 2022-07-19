use serde::{Deserialize, Serialize};
use tr_planner::PolicyMode;
use tr_replay::ReplayBundle;
use tr_world::DifficultyStratum;

use crate::AcceptanceSummary;

/// Outcome of a single formal compliance check rule inside the verifier.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AuditRuleVerdict {
    pub rule_id: String,
    pub description: String,
    pub passed: bool,
    pub detail: String,
}

/// Consolidated checklist report across structural, integrity, avoidance, and timekeeping rules.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComplianceChecklistReport {
    pub total_rules: usize,
    pub passed_rules: usize,
    pub all_passed: bool,
    pub verdicts: Vec<AuditRuleVerdict>,
}

/// Evaluates 12 explicit structural, cryptographic, statistical, and avoidance legality invariants
/// over a matched `(AcceptanceSummary, collect, avoid)` evidence triple.
pub fn evaluate_compliance_checklist(
    summary: &AcceptanceSummary,
    collect: &ReplayBundle,
    avoid: &ReplayBundle,
) -> ComplianceChecklistReport {
    let mut verdicts = Vec::with_capacity(12);
    let mut push = |rule_id: &str, description: &str, passed: bool, detail: String| {
        verdicts.push(AuditRuleVerdict {
            rule_id: rule_id.to_string(),
            description: description.to_string(),
            passed,
            detail,
        });
    };

    push(
        "TR-AUD-01",
        "Non-empty git source SHA pinned consistently across summary and bundles",
        !summary.source_sha.trim().is_empty()
            && collect.source_sha == summary.source_sha
            && avoid.source_sha == summary.source_sha,
        format!("sha={}", summary.source_sha),
    );
    push(
        "TR-AUD-02",
        "Collect policy mode is eligible for observation scoring",
        collect.policy_mode.is_scoring_eligible(),
        format!("policy={:?}", collect.policy_mode),
    );
    push(
        "TR-AUD-03",
        "Avoid policy mode is SurviveAvoidCoins",
        avoid.policy_mode == PolicyMode::SurviveAvoidCoins,
        format!("policy={:?}", avoid.policy_mode),
    );
    push(
        "TR-AUD-04",
        "Collector bundle payload SHA-256 validates",
        collect.bundle_sha256 == collect.compute_payload_sha256(),
        collect.bundle_sha256.chars().take(16).collect(),
    );
    push(
        "TR-AUD-05",
        "Avoidance bundle payload SHA-256 validates",
        avoid.bundle_sha256 == avoid.compute_payload_sha256(),
        avoid.bundle_sha256.chars().take(16).collect(),
    );
    push(
        "TR-AUD-06",
        "Zero coin contact on DualFeasible avoidance run with positive avoidable coins",
        avoid.stratum != DifficultyStratum::DualFeasible
            || (avoid.coins_collected == 0 && avoid.avoidable_coins_on_route > 0),
        format!(
            "avoid_coins={}, avoidable={}",
            avoid.coins_collected, avoid.avoidable_coins_on_route
        ),
    );
    push(
        "TR-AUD-07",
        "Acceptance summary rollup matches collect and avoid bundle counts",
        summary.collect_coins == collect.coins_collected
            && summary.avoid_coins == avoid.coins_collected
            && summary.collect_deaths == collect.deaths_count
            && summary.avoid_deaths == avoid.deaths_count,
        format!("collect={}/avoid={}", summary.collect_coins, summary.avoid_coins),
    );
    push(
        "TR-AUD-08",
        "Zero regulator edge false-safe violations reported",
        summary.safety_false_safe_violations == 0,
        format!("violations={}", summary.safety_false_safe_violations),
    );
    push(
        "TR-AUD-09",
        "Strictly positive finite wall time and simulation speed ratio in both bundles",
        collect.wall_elapsed_secs > 0.0
            && collect.speed_ratio.is_finite()
            && avoid.wall_elapsed_secs > 0.0
            && avoid.speed_ratio.is_finite(),
        format!("c_ratio={:.2}, a_ratio={:.2}", collect.speed_ratio, avoid.speed_ratio),
    );
    push(
        "TR-AUD-10",
        "Recorded death counts match emitted Crash event lengths",
        collect.deaths_count == collect.death_events.len() as u64
            && avoid.deaths_count == avoid.death_events.len() as u64,
        format!("deaths=({},{})", collect.deaths_count, avoid.deaths_count),
    );
    push(
        "TR-AUD-11",
        "Recorded coin counts match emitted CoinCollected event lengths",
        collect.coins_collected == collect.coin_events.len() as u64
            && avoid.coins_collected == avoid.coin_events.len() as u64,
        format!("coins=({},{})", collect.coins_collected, avoid.coins_collected),
    );
    push(
        "TR-AUD-12",
        "Action vectors match declared total tick counts in both replay bundles",
        collect.actions.len() as u64 == collect.total_ticks
            && avoid.actions.len() as u64 == avoid.total_ticks,
        format!("ticks=({},{})", collect.total_ticks, avoid.total_ticks),
    );

    let passed_rules = verdicts.iter().filter(|v| v.passed).count();
    let total_rules = verdicts.len();
    ComplianceChecklistReport {
        total_rules,
        passed_rules,
        all_passed: passed_rules == total_rules,
        verdicts,
    }
}
