use tr_adapter::{
    fit_viewport_lane_calibration, official_target_matrix, run_adapter_compliance_harness,
    verify_calibration_classification, AdapterCommandPacket, AdapterHandshake,
    AdapterProtocolSession, AdapterRejectionReason, CaptureClockSynchronizer,
    CorridorViewportCalib, LaneCalibrationPoint, LocalTargetAdapter, PixelFrameBridge,
    TargetAuthorization, TargetCoverageStatus, ADAPTER_PROTOCOL_VERSION,
};
use tr_world::{Action, Lane, WorldConfig};

#[test]
fn public_web_and_livestream_targets_are_rejected() {
    let mut adapter = LocalTargetAdapter::new("local-testbed-0.1");
    let bad_auth = TargetAuthorization {
        target_build_id: "local-testbed-0.1".into(),
        endpoint: "https://subwaysurfers.com/play".into(),
        publisher_permission_ref: "none".into(),
        local_private_interface: false,
    };
    let hs = AdapterHandshake {
        protocol: ADAPTER_PROTOCOL_VERSION.into(),
        build_id: "local-testbed-0.1".into(),
        world_config: WorldConfig::default(),
    };
    assert_eq!(
        adapter.connect(&bad_auth, &hs),
        Err(AdapterRejectionReason::PublicPlayAutomationForbidden)
    );

    let good_auth = TargetAuthorization {
        target_build_id: "local-testbed-0.1".into(),
        endpoint: "ws://127.0.0.1:9001/private".into(),
        publisher_permission_ref: "PUB-LOCAL-DEV-2026".into(),
        local_private_interface: true,
    };
    assert!(adapter.connect(&good_auth, &hs).is_ok());

    let matrix = official_target_matrix("dev-sha");
    assert_eq!(matrix.len(), 3);
    assert_eq!(matrix[1].status, TargetCoverageStatus::PermissionBlocked);
    let calib = CorridorViewportCalib::default();
    assert_eq!(calib.map_norm_x_to_lane(0.5), Lane::CENTER);

    let mut bridge = PixelFrameBridge::new(calib, 4);
    let buf = vec![96u8; 160 * 120 * 3];
    bridge.ingest_rgb_frame(1, 160, 120, &buf).unwrap();
    assert_eq!(bridge.queued_len(), 1);
    assert!(bridge.pop_next().is_some());

    let pkt = AdapterCommandPacket {
        tick: 10,
        target_build_id: "local-testbed-0.1".into(),
        action: Action::Jump,
        hold_ms: 16,
    };
    let mut proto = AdapterProtocolSession::default();
    let frame_bytes = AdapterProtocolSession::encode_packet(1, &pkt);
    let parsed = proto.decode_and_accept(&frame_bytes).unwrap();
    assert_eq!(parsed.action, Action::Jump);
    assert!(proto.decode_and_accept(&frame_bytes).is_err());

    let harness = run_adapter_compliance_harness("dev-sha");
    assert!(harness.public_play_rejected && harness.missing_permission_rejected);
    assert!(harness.authorized_local_connected && harness.replay_attack_rejected);
    assert_eq!(harness.subway_surfers_status, TargetCoverageStatus::PermissionBlocked);

    let cal = fit_viewport_lane_calibration(&[
        LaneCalibrationPoint { norm_x: 0.20, target_lane_coord: 0.0 },
        LaneCalibrationPoint { norm_x: 0.50, target_lane_coord: 1.0 },
        LaneCalibrationPoint { norm_x: 0.80, target_lane_coord: 2.0 },
    ]).unwrap();
    assert!(verify_calibration_classification(&cal));

    let mut clk = CaptureClockSynchronizer::default();
    clk.observe_frame_timestamp(1000.0, 1);
    clk.observe_frame_timestamp(1016.7, 2);
    assert!(clk.status().synchronized);
}
