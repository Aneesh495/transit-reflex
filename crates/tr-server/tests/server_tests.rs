use tr_planner::PolicyMode;
use tr_server::session::{LiveSession, SessionCommand};
use tr_server::ws::{base64_encode, compute_accept_key};
use tr_world::{DifficultyStratum, ThemeVariant, WorldCheckpoint};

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
}
