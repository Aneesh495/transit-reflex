use tr_math::{Aabb3, Vec2, Vec3};
use tr_safety::{
    abstract_state_in_domain, analyze_speed_safety_envelope, audit_empty_track_invariant_core,
    audit_regulator_edges, build_global_invariant_ledger, certify_discrete_cbf_trace,
    check_domain_scope, check_straight_horizon_interval, compose_verified_tube_bundle,
    compute_viability_kernel, run_boundary_manifold_fuzz, verify_escape_reachability_tree,
    verify_inductive_tube, verify_longitudinal_safe_polytopes, AbstractState, ConvexPolygon2D,
    HalfPlane2D, OutOfScopeReason, Zonotope3,
};
use tr_world::{Action, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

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

#[test]
fn inductive_tube_verifier_encloses_multi_step_trajectory() {
    let cfg = WorldConfig::default();
    let w = WorldState::new(7, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg.clone());
    let abs = AbstractState::from_player(&w.player, 0.01, 0.01);
    assert!(abstract_state_in_domain(&abs, &cfg));

    let acts = vec![Action::None, Action::LaneLeft, Action::None, Action::Jump, Action::None, Action::None];
    let res = verify_inductive_tube(&w, &acts, cfg.control_latency_ticks);
    assert!(res.closed_invariant_holds, "tube failed at {:?}", res.failure_step);
    assert_eq!(res.steps_verified, acts.len());

    let kernel = compute_viability_kernel(0.0, 48.0, 4.0, &w.obstacles, &w.surfaces, &cfg);
    assert!(kernel.non_empty_kernel && kernel.entry_safe_states > 0);

    let fuzz = run_boundary_manifold_fuzz(1000, 777, &cfg);
    assert_eq!(fuzz.iterations, 1000);
    assert_eq!(fuzz.false_safe_violations, 0);

    let z0 = Zonotope3::from_center_radius(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.1, 0.05, 0.1));
    let z1 = z0.propagate_linear(Vec3::new(0.0, 0.0, 20.0), Vec3::new(0.2, 0.0, 0.5), 0.1);
    let far_box = Aabb3::new(Vec3::new(-0.9, 0.0, 8.0), Vec3::new(0.9, 1.5, 9.0));
    assert!(z1.strictly_clears_aabb(far_box, cfg.capsule_radius, cfg.standing_height));
    assert!(z1.separation_from_aabb(far_box) > 4.0);

    let poly = ConvexPolygon2D::from_rect(0.0, 10.0, 0.0, 3.0)
        .clip_half_plane(HalfPlane2D { a: 0.0, b: 1.0, c: 2.0 });
    assert!((poly.area() - 20.0).abs() < 1e-6);
    assert!(poly.interior_contains(Vec2::new(5.0, 1.0), 0.1));
    let slices = verify_longitudinal_safe_polytopes(0.0, 12.0, 4, 0.0, 3.5, Some((0.0, 0.0, 0.25)));
    assert_eq!(slices.len(), 4);
    assert!(slices.iter().all(|s| !s.empty));

    let cbf = certify_discrete_cbf_trace(&w, &[Action::None; 10], 0.3, 0.10, &cfg);
    assert!(cbf.all_steps_certified && cbf.total_steps == 10);

    let esc = verify_escape_reachability_tree(&w, 3, 5, &cfg);
    assert!(esc.escape_exists && esc.surviving_leaf_paths > 0);

    let ledger = build_global_invariant_ledger(&[42, 77], 20, 40, &cfg);
    assert_eq!(ledger.rows.len(), 2);
    assert_eq!(ledger.total_false_safe_violations, 0);
    assert!(ledger.to_markdown_table().contains("| Seed |"));
    assert!(ledger.to_latex_table().contains("\\begin{tabular}"));

    let tube = compose_verified_tube_bundle(&w, &[Action::None; 8], 0.3, &cfg);
    assert!(tube.all_tubes_connected && tube.segments.len() == 8);
    assert!(tube.to_markdown().contains("Corridor Safe Tube Bundle"));

    let far_box2 = Aabb3::new(Vec3::new(4.0, 0.0, 30.0), Vec3::new(5.0, 2.0, 32.0));
    let bnd = check_straight_horizon_interval(Vec3::ZERO, &far_box2, Vec3::ZERO, 1.5, &cfg);
    assert!(bnd.strictly_safe_after_radius && bnd.subdiv_iterations > 1);

    let cis = audit_empty_track_invariant_core(123, &cfg);
    assert!(cis.recurrent_safe_core_exists && cis.invariant_cells > 0);

    let env_audit = analyze_speed_safety_envelope(8, 22.0, &cfg);
    assert!(env_audit.all_declared_speeds_feasible && env_audit.theoretical_max_safe_speed_mps > cfg.v_fwd_max);
}
