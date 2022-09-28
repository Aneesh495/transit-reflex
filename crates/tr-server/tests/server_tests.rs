use tr_planner::PolicyMode;
use tr_server::health_diagnostics::build_detailed_health;
use tr_server::metrics_prom::render_prometheus_metrics;
use tr_server::session::{LiveSession, SessionCommand};
use tr_server::session_inspector::summarize_live_session_stats;
use tr_server::telemetry_stream::{
    build_adapter_status_payload, build_composite_suite_payload, build_safety_audit_payload,
};
use tr_server::ws::{base64_encode, compute_accept_key};
use tr_server::ws_protocol_ext::WsStreamSequencer;
use tr_world::{DifficultyStratum, ThemeVariant, WorldCheckpoint, WorldConfig};

#[test]
fn websocket_accept_key_matches_rfc6455_vector() {
    let accept = compute_accept_key("dGhlIHNhbXBsZSBub25jZQ==");
    assert_eq!(accept, "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
    assert_eq!(base64_encode(b"tr"), "dHI=");
}

#[test]
fn live_session_handles_pause_resume_checkpoint_and_replay_export() {
    let mut sess = LiveSession::new(
        20261206,
        DifficultyStratum::DualFeasible,
        ThemeVariant::MagRailSector9,
        true,
        PolicyMode::SurviveCollect,
        "test-sha",
    );

    for _ in 0..10 {
        sess.step_tick();
    }
    assert_eq!(sess.world.clock.tick, 10);

    sess.apply_command(SessionCommand::Pause).unwrap();
    assert_eq!(sess.counters.pauses, 1);
    sess.step_tick();
    assert_eq!(sess.world.clock.tick, 10);

    let cp: WorldCheckpoint = sess.export_checkpoint().unwrap();
    assert_eq!(cp.next_tick, 11);

    sess.apply_command(SessionCommand::Resume).unwrap();
    assert_eq!(sess.counters.resumes, 1);
    sess.step_tick();
    assert_eq!(sess.world.clock.tick, 11);

    sess.restore_checkpoint(cp).unwrap();
    assert_eq!(sess.counters.restores, 1);
    assert_eq!(sess.world.clock.tick, 10);

    let replay = sess.export_replay_bundle();
    assert_eq!(replay.pause_count, 1);
    assert_eq!(replay.resume_count, 1);
    assert_eq!(replay.restore_count, 1);
    assert!(replay.segmented_run);

    let cfg = WorldConfig::default();
    let safety = build_safety_audit_payload(77, &cfg);
    assert_eq!(safety.edge_audit.total_false_safe_violations, 0);
    assert_eq!(safety.boundary_fuzz.false_safe_violations, 0);
    let adapter = build_adapter_status_payload("test-sha");
    assert_eq!(adapter.targets.len(), 3);
    let composite = build_composite_suite_payload(77, &cfg);
    assert_eq!(composite.certified_count, 8);

    let metrics = render_prometheus_metrics(&sess);
    assert!(metrics.contains("transit_reflex_tick_total 10"));
    assert!(!sess.trace_recorder.steps.is_empty());
    assert!(sess.trace_recorder.to_csv().starts_with("tick,real_elapsed_secs"));
    assert!(!sess.trace_recorder.to_jsonl().is_empty());

    let health = build_detailed_health(&sess, &cfg);
    assert_eq!(health.tick, 10);
    assert_eq!(health.latency_ticks_configured, cfg.control_latency_ticks);
    assert!(sess.rate_limiter.try_acquire());

    let mut wseq = WsStreamSequencer::default();
    wseq.record_emit(1);
    wseq.record_emit(2);
    wseq.record_emit(4);
    assert_eq!(wseq.skipped_tick_gaps, 1);

    let st = summarize_live_session_stats(&sess);
    assert_eq!(st.tick, 10);
}
