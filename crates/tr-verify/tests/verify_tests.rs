use std::fs;

use tr_gen::ChunkGenerator;
use tr_obs::{LatencyBuffer, StructuredObs};
use tr_planner::{ObservationAgent, PlannerConfig, PolicyMode, SafeTimedPlanner};
use tr_replay::{
    replay_bundle, ReplayBundle, ReplayCheckpointRef, SessionLifecycleCounters, StorageRotator,
};
use tr_verify::{
    assemble_signed_attestation, audit_differential_stability, certify_soak_endurance,
    check_replay_structural_sanity, compare_evidence_manifests, evaluate_compliance_checklist,
    run_cross_mode_audit_matrix, run_extended_negative_controls, run_semantic_negative_controls,
    verify_independent_kinematics, AcceptanceSummary, EvidenceVerifier, FULL_ENDURANCE_GATE_SECS,
};
use tr_world::{step_world, DifficultyStratum, ThemeVariant, TickEvent, WorldConfig, WorldState};

fn record_bundle(seed: u64, stratum: DifficultyStratum, policy: PolicyMode, chunks: u64) -> ReplayBundle {
    let cfg = WorldConfig::default();
    let gen = ChunkGenerator::new(seed, stratum, cfg.clone());
    let mut world = WorldState::new(seed, stratum, ThemeVariant::MagRailSector9, cfg.clone());
    let mut lat = LatencyBuffer::new(cfg.control_latency_ticks);
    let mut agent: Box<dyn ObservationAgent> = match policy {
        PolicyMode::SurviveAvoidCoins => {
            Box::new(SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins()))
        }
        _ => Box::new(SafeTimedPlanner::new(PlannerConfig::survive_collect())),
    };

    let target_z = (chunks as f64) * cfg.chunk_length_m;
    let mut actions = Vec::new();
    let mut checkpoints = Vec::new();
    let mut death_events = Vec::new();
    let mut coin_events = Vec::new();
    let mut near_miss_events = Vec::new();

    while world.player.alive && world.player.pos.z < target_z && world.clock.tick < 6_000 {
        gen.ensure_horizon(&mut world);
        let obs = StructuredObs::extract(&world, lat.pending()).unwrap();
        let dec = agent.decide(&obs, &cfg);
        actions.push(dec.action.to_u8());
        let applied = lat.push_and_pop(dec.action);
        let out = step_world(&mut world, applied);
        for ev in out.events {
            match ev {
                TickEvent::CoinCollected { tick, coin_id, value, .. } => {
                    coin_events.push((tick, coin_id, value));
                }
                TickEvent::NearMiss { tick, obstacle_id, clearance_m } => {
                    near_miss_events.push((tick, obstacle_id, clearance_m));
                }
                TickEvent::Crash(c) => death_events.push(c),
                _ => {}
            }
        }
        if out.tick % 120 == 0 {
            checkpoints.push(ReplayCheckpointRef {
                tick: out.tick,
                state_hash: out.state_hash,
                distance_m: world.player.distance_m,
            });
        }
        world.prune_behind();
    }

    let total_ticks = actions.len() as u64;
    let mut bundle = ReplayBundle {
        format_version: 1,
        run_id: format!("test-{}", policy.as_str()),
        source_sha: "test-source-sha".into(),
        seed,
        stratum,
        theme: ThemeVariant::MagRailSector9,
        policy_mode: policy,
        config: cfg.clone(),
        wall_start_unix_ms: 1_000_000,
        wall_end_unix_ms: 1_001_000,
        wall_elapsed_secs: 1.0,
        sim_duration_secs: (total_ticks as f64) * cfg.dt_secs,
        speed_ratio: ((total_ticks as f64) * cfg.dt_secs) / 1.0,
        total_ticks,
        resets_count: 0,
        pause_count: 0,
        resume_count: 0,
        disconnect_count: 0,
        restart_count: 0,
        restore_count: 0,
        segmented_run: false,
        segment_index: 0,
        deaths_count: death_events.len() as u64,
        coins_collected: coin_events.len() as u64,
        reachable_coin_opportunities: (chunks * 3).max(coin_events.len() as u64),
        collection_opportunity_fraction: (coin_events.len() as f64) / ((chunks * 3).max(1) as f64),
        avoidable_coins_on_route: chunks * 2,
        near_misses: near_miss_events.len() as u64,
        actions,
        checkpoints,
        death_events,
        coin_events,
        near_miss_events,
        final_state_hash: world.state_hash_hex(),
        bundle_sha256: String::new(),
    };
    bundle.seal();
    bundle
}

#[test]
fn valid_bundle_passes_verifier_and_all_four_negative_controls_reject() {
    let dir = std::env::temp_dir().join("transit_reflex_verify_test");
    if dir.exists() {
        let _ = fs::remove_dir_all(&dir);
    }
    fs::create_dir_all(&dir).unwrap();

    let collect_bundle = record_bundle(20261206, DifficultyStratum::DualFeasible, PolicyMode::SurviveCollect, 5);
    let avoid_bundle = record_bundle(20261206, DifficultyStratum::DualFeasible, PolicyMode::SurviveAvoidCoins, 5);

    // Confirm replay_bundle works standalone too.
    let re = replay_bundle(&collect_bundle).unwrap();
    assert_eq!(re.final_state_hash, collect_bundle.final_state_hash);

    let summary = AcceptanceSummary {
        run_id: "test-acceptance".into(),
        source_sha: "test-source-sha".into(),
        hardware_profile: "test-host".into(),
        seed: 20261206,
        attempted_chunks: 5,
        completed_chunks: 5,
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
        soak_ticks_completed: 1000,
        realtime_soak_secs: 1.0,
        safety_false_safe_violations: 0,
        open_gates: vec![],
    };

    fs::write(dir.join("acceptance_summary.json"), serde_json::to_vec_pretty(&summary).unwrap()).unwrap();
    fs::write(dir.join("collect_replay.json"), serde_json::to_vec_pretty(&collect_bundle).unwrap()).unwrap();
    fs::write(dir.join("avoid_replay.json"), serde_json::to_vec_pretty(&avoid_bundle).unwrap()).unwrap();
    EvidenceVerifier::write_manifest(&dir, "test-source-sha", 1_001_000).unwrap();

    let report = EvidenceVerifier::verify_bundle_dir(&dir);
    assert!(report.passed, "valid bundle failed: {:?}", report.diagnostics);

    let neg_dir = dir.join("neg_scratch");
    let ctrls = run_semantic_negative_controls(&dir, &neg_dir).unwrap();
    assert_eq!(ctrls.len(), 4);
    for c in &ctrls {
        assert!(c.control_passed, "negative control {} failed: {:?}", c.control_name, c);
    }

    let ext_ctrls = run_extended_negative_controls(&dir, &dir.join("neg_ext")).unwrap();
    assert_eq!(ext_ctrls.len(), 2);
    for c in &ext_ctrls {
        assert!(c.control_passed, "extended control {} failed: {:?}", c.control_name, c);
    }

    let phys_audit = verify_independent_kinematics(&collect_bundle);
    assert!(phys_audit.passed, "independent physics audit failed: {:?}", phys_audit);
    let diff_audit = audit_differential_stability(&collect_bundle);
    assert!(diff_audit.exact_hash_reproducible);
    let chk = evaluate_compliance_checklist(&summary, &collect_bundle, &avoid_bundle);
    assert!(chk.all_passed, "compliance rules failed: {:?}", chk);

    let mut combined_neg = ctrls;
    combined_neg.extend(ext_ctrls);
    let attestation = assemble_signed_attestation(&dir, combined_neg).unwrap();
    assert!(attestation.overall_attested);
    assert_eq!(attestation.attestation_sha256.len(), 64);
    assert!(attestation.to_markdown().contains("Signed Evidence Attestation"));

    let matrix_audit = run_cross_mode_audit_matrix(&collect_bundle, &avoid_bundle, &WorldConfig::default());
    assert!(matrix_audit.all_passed, "audit matrix failed: {:?}", matrix_audit);

    let soak_cert = certify_soak_endurance(&collect_bundle, &[], SessionLifecycleCounters::default());
    assert!(soak_cert.merkle_verified && !soak_cert.full_24h_endurance_satisfied);
    assert!(soak_cert.remaining_endurance_secs <= FULL_ENDURANCE_GATE_SECS);
    assert!(soak_cert.to_markdown().contains("open remaining"));

    let mcmp = compare_evidence_manifests(&dir, &dir).unwrap();
    assert_eq!(mcmp.modified_count, 0);
    assert_eq!(mcmp.identical_count, mcmp.total_files_compared);

    let san = check_replay_structural_sanity(&collect_bundle);
    assert!(san.sanity_passed);

    // Storage rotator cap check.
    let rot_dir = dir.join("rot");
    let rot = StorageRotator::new(&rot_dir, 2, 20);
    rot.write_rotated("001.log", b"12345678").unwrap();
    rot.write_rotated("002.log", b"12345678").unwrap();
    let _ = rot.write_rotated("003.log", b"12345678").unwrap();
    let (cnt, bytes) = rot.enforce_limits().unwrap();
    assert!(cnt <= 2 && bytes <= 20);

    let _ = fs::remove_dir_all(&dir);
}
