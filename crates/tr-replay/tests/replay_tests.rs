use tr_math::Vec3;
use tr_replay::{
    analyze_paired_replay_divergence, audit_replay_forensics, audit_soak_continuity,
    build_merkle_replay_archive, build_replay_timeline, crc32_ieee, decode_binary_replay,
    diff_replay_bundles, encode_binary_replay, query_replay_window, rle_decode_actions, rle_encode_actions,
    verify_merkle_archive_integrity, DeltaSnapshotStream, ReplayBundle, ReplaySeekIndex,
    SessionLifecycleCounters, SoakSegmentRecord,
};
use tr_world::{DifficultyStratum, ThemeVariant, WorldConfig};

#[test]
fn rle_action_codec_round_trips_exact_ticks() {
    let mut seq = Vec::new();
    for i in 0..600u32 {
        seq.push((i % 5) as u8);
    }
    seq.extend(std::iter::repeat_n(0u8, 300));
    let enc = rle_encode_actions(&seq);
    assert!(enc.len() < seq.len() * 2);
    let dec = rle_decode_actions(&enc).unwrap();
    assert_eq!(dec, seq);

    let counters = SessionLifecycleCounters::default();
    assert!(counters.is_strictly_uninterrupted());

    let mut bundle = ReplayBundle {
        format_version: 1,
        run_id: "test".into(),
        source_sha: "abc".into(),
        seed: 7,
        stratum: DifficultyStratum::Standard,
        theme: ThemeVariant::MagRailSector9,
        policy_mode: tr_planner::PolicyMode::SurviveCollect,
        config: WorldConfig::default(),
        wall_start_unix_ms: 1000,
        wall_end_unix_ms: 2000,
        wall_elapsed_secs: 1.0,
        sim_duration_secs: 10.0,
        speed_ratio: 10.0,
        total_ticks: seq.len() as u64,
        resets_count: 0,
        pause_count: 0,
        resume_count: 0,
        disconnect_count: 0,
        restart_count: 0,
        restore_count: 0,
        segmented_run: false,
        segment_index: 0,
        deaths_count: 0,
        coins_collected: 0,
        reachable_coin_opportunities: 0,
        collection_opportunity_fraction: 0.0,
        avoidable_coins_on_route: 0,
        near_misses: 0,
        actions: seq.clone(),
        checkpoints: Vec::new(),
        death_events: Vec::new(),
        coin_events: Vec::new(),
        near_miss_events: Vec::new(),
        final_state_hash: "00".into(),
        bundle_sha256: String::new(),
    };
    bundle.seal();
    let bin = encode_binary_replay(&bundle);
    let (hdr, dec_acts, _) = decode_binary_replay(&bin).unwrap();
    assert_eq!(hdr.seed, 7);
    assert_eq!(dec_acts, seq);

    let segs = vec![
        SoakSegmentRecord {
            segment_index: 0,
            policy_mode: tr_planner::PolicyMode::SurviveCollect,
            seed: 7,
            start_tick: 0,
            end_tick: 600,
            wall_elapsed_secs: 1.0,
            sim_duration_secs: 10.0,
            distance_m: 190.0,
            coins_collected: 4,
            near_misses: 1,
            start_state_hash: "a".into(),
            end_state_hash: "b".into(),
        },
        SoakSegmentRecord {
            segment_index: 1,
            policy_mode: tr_planner::PolicyMode::SurviveCollect,
            seed: 7,
            start_tick: 600,
            end_tick: 1200,
            wall_elapsed_secs: 1.0,
            sim_duration_secs: 10.0,
            distance_m: 380.0,
            coins_collected: 8,
            near_misses: 2,
            start_state_hash: "b".into(),
            end_state_hash: "c".into(),
        },
    ];
    let soak = audit_soak_continuity(&segs, SessionLifecycleCounters::default());
    assert!(soak.continuous_tick_chain && soak.continuous_hash_chain && !soak.uninterrupted_24h_eligible);

    let idx = ReplaySeekIndex::build(&bundle, 100);
    assert!(!idx.anchors.is_empty());
    assert!(idx.lookup_anchor_before(250).unwrap().tick <= 250);
    let diff = diff_replay_bundles(&bundle, &bundle);
    assert!(diff.shared_seed && diff.total_action_diffs == 0);

    assert_ne!(crc32_ieee(b"transit-reflex"), 0);
    let mut ds = DeltaSnapshotStream::new(Vec3::ZERO, 16);
    for t in 1..=20u64 {
        ds.push_step(t, Vec3::new(0.0, 0.0, (t as f64) * 0.35), 0, true, true, false);
    }
    let (cnt, rec_pos) = ds.verify_and_reconstruct().unwrap();
    assert!(cnt <= 16 && (rec_pos.z - 7.0).abs() < 0.02);

    let forensics = audit_replay_forensics(&bundle, 16).unwrap();
    assert_eq!(forensics.total_ticks, bundle.total_ticks);
    assert!(forensics.to_markdown().contains("Replay Forensics"));

    let merkle = build_merkle_replay_archive(&bundle, 120);
    assert!(verify_merkle_archive_integrity(&merkle));

    let div = analyze_paired_replay_divergence(&bundle, &bundle, 120).unwrap();
    assert_eq!(div.total_action_diffs, 0);
    assert!(div.to_markdown().contains("Action diffs=`0`"));

    let qrep = query_replay_window(&bundle, 0, bundle.total_ticks);
    assert_eq!(qrep.window_ticks as u64, bundle.total_ticks);
    assert!(qrep.to_markdown().contains("Window"));

    let tl = build_replay_timeline(&bundle);
    assert!(tl.to_csv().starts_with("tick,sim_secs,category,detail"));
}
