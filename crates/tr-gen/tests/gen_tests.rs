use tr_gen::{
    audit_chunk_stream, audit_composite_suite, audit_generator_distribution, audit_handoff_chain,
    build_and_verify_motif_chain, build_difficulty_calibration_corpus, build_pattern_chunk,
    catalog_pattern_matrix, classify_failure, compile_motif_corpus,
    measure_generator_pairwise_coverage, run_generator_stress_matrix, run_seed_census,
    standard_adversarial_motif_sequence, ChunkGenerator, CorridorMotifKind, FailureTaxonomy,
    PatternKind, StressPointConfig, ViabilityProver,
};
use tr_world::{DifficultyStratum, WorldConfig};

#[test]
fn impossible_full_wall_is_rejected_by_viability_prover() {
    let cfg = WorldConfig::default();
    let mut chunk = build_pattern_chunk(
        0,
        42,
        DifficultyStratum::Adversarial,
        PatternKind::ImpossibleFullWall,
        0.0,
        &cfg,
    );
    let ok = ViabilityProver::certify_chunk(&mut chunk, &cfg);
    assert!(!ok);
    assert!(chunk.witness.is_none());
    assert_eq!(
        classify_failure(ok, cfg.control_latency_ticks, cfg.control_latency_ticks, true),
        FailureTaxonomy::PhysicallyImpossibleSeed
    );
}

#[test]
fn adversarial_patterns_all_carry_survival_witnesses() {
    let cfg = WorldConfig::default();
    let patterns = [
        PatternKind::OpenSlalom,
        PatternKind::SimultaneousHeadroomFloor,
        PatternKind::NarrowJumpWindow,
        PatternKind::LateralBlockageFork,
        PatternKind::DifferentialSpeedPinch,
        PatternKind::RampEndingHazard,
        PatternKind::OccludedBehindTram,
    ];
    for (i, &pat) in patterns.iter().enumerate() {
        let mut chunk = build_pattern_chunk(
            i as u64,
            2026,
            DifficultyStratum::Adversarial,
            pat,
            0.0,
            &cfg,
        );
        let ok = ViabilityProver::certify_chunk(&mut chunk, &cfg);
        assert!(ok, "pattern {:?} must be survivable with a witness", pat);
        let w = chunk.witness.expect("witness must be attached");
        assert!(w.min_clearance_m > 0.0);
    }
}

#[test]
fn dual_coin_conflict_exposes_avoidance_infeasibility() {
    let cfg = WorldConfig::default();
    let mut chunk = build_pattern_chunk(
        9,
        777,
        DifficultyStratum::Adversarial,
        PatternKind::DualCoinConflictWall,
        0.0,
        &cfg,
    );
    let ok = ViabilityProver::certify_chunk(&mut chunk, &cfg);
    assert!(ok, "survival must still be feasible");
    let w = chunk.witness.unwrap();
    assert!(!w.avoid_coins_feasible, "coin avoidance must be exposed as infeasible");
    assert!(w.conflict_reason.is_some());
}

#[test]
fn dual_feasible_generator_certifies_zero_coin_and_collect_witnesses() {
    let cfg = WorldConfig::default();
    let gen = ChunkGenerator::new(999, DifficultyStratum::DualFeasible, cfg);
    for idx in 0..25 {
        let chunk = gen.next_certified_chunk(idx, (idx as f64) * 48.0);
        let w = chunk.witness.expect("certified dual-feasible witness");
        assert!(w.avoid_coins_feasible, "chunk {} must allow zero-coin survival", idx);
        assert!(w.min_clearance_m > 0.0);
    }
}

#[test]
fn chunk_stream_audit_has_zero_lead_time_violations() {
    let cfg = WorldConfig::default();
    let audit = audit_chunk_stream(4242, DifficultyStratum::DualFeasible, 10, &cfg);
    assert_eq!(audit.lead_time_violations, 0);
    assert_eq!(audit.certified_survival_chunks, 10);
    assert_eq!(audit.dual_feasible_chunks, 10);

    let matrix = catalog_pattern_matrix(99, &cfg);
    assert_eq!(matrix.len(), 9);

    let gen = ChunkGenerator::new(1234, DifficultyStratum::Standard, cfg.clone());
    let chain: Vec<_> = (0..4)
        .map(|i| gen.next_certified_chunk(i, (i as f64) * cfg.chunk_length_m))
        .collect();
    let edges = audit_handoff_chain(&chain, &cfg);
    assert_eq!(edges.len(), 3);
    assert!(edges.iter().all(|e| e.handoff_connected));

    let composite = audit_composite_suite(2026, &cfg);
    assert_eq!(composite.scenarios.len(), 8);
    assert_eq!(composite.certified_count, 8, "all 8 composite scenarios must certify: {:?}", composite);
    assert_eq!(composite.dual_feasible_count, 8, "all 8 composite scenarios must be dual feasible");

    let (motif_chunks, fp) = compile_motif_corpus(
        CorridorMotifKind::ExpressBypassSiding,
        777,
        DifficultyStratum::DualFeasible,
        &cfg,
    );
    assert_eq!(motif_chunks.len(), 3);
    assert_eq!(fp.certified_survival_chunks, 3);

    let census = run_seed_census(100, DifficultyStratum::DualFeasible, 4, 3, &cfg);
    assert_eq!(census.total_chunks_sampled, 12);
    assert_eq!(census.dual_feasible_count, 12);

    let pts = &StressPointConfig::default_matrix()[..3];
    let stress = run_generator_stress_matrix(2026, 3, pts, &cfg);
    assert_eq!(stress.outcomes.len(), 3);
    assert_eq!(stress.total_lead_time_violations, 0);
    assert!(stress.to_markdown_table().contains("| Stress Profile |"));
    assert!(stress.to_csv().starts_with("label,stratum,latency_ticks"));

    let dist = audit_generator_distribution(555, DifficultyStratum::Standard, 18, &cfg);
    assert_eq!(dist.total_chunks, 18);
    assert!(dist.balanced_distribution_ok && dist.to_markdown().contains("Pattern"));

    let chain_res = build_and_verify_motif_chain(
        303,
        DifficultyStratum::DualFeasible,
        &standard_adversarial_motif_sequence(),
        &cfg,
    );
    assert!(chain_res.any_entry_reaches_exit && chain_res.reachable_lane_count() > 0);

    let cov = measure_generator_pairwise_coverage(888, DifficultyStratum::DualFeasible, 12, &cfg);
    assert!(cov.certified_ratio > 0.99 && cov.dual_feasible_ratio > 0.99);
    assert!(cov.to_markdown().contains("patterns="));

    let cal_corp = build_difficulty_calibration_corpus(404, 4, &cfg);
    assert_eq!(cal_corp.strata.len(), 4);
    assert!(cal_corp.to_markdown().contains("Stratum"));
    assert!(cal_corp.to_csv().starts_with("stratum,chunks"));
}
