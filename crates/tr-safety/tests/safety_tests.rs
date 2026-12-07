use tr_safety::{audit_regulator_edges, check_domain_scope, OutOfScopeReason};
use tr_world::{DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

#[test]
fn regulator_edge_audit_proves_zero_false_safe_violations() {
    let cfg = WorldConfig::default();
    let report = audit_regulator_edges(400, 20261206, &cfg);
    assert_eq!(report.total_samples, 2000);
    assert_eq!(
        report.total_false_safe_violations, 0,
        "interval abstraction must never miss a continuous swept collision"
    );
    assert!(report.closed_invariant_verified);
}

#[test]
fn out_of_scope_states_are_explicitly_reported() {
    let cfg = WorldConfig::default();
    let mut w = WorldState::new(1, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg.clone());
    assert!(check_domain_scope(&w, cfg.control_latency_ticks).is_ok());

    w.player.vel.z = cfg.v_fwd_max + 2.0;
    assert_eq!(
        check_domain_scope(&w, cfg.control_latency_ticks),
        Err(OutOfScopeReason::SpeedAboveMax)
    );

    w.player.vel.z = cfg.v_fwd_min;
    assert_eq!(
        check_domain_scope(&w, cfg.control_latency_ticks + 2),
        Err(OutOfScopeReason::LatencyExceededDeclaredMax)
    );
}
