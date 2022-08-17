use serde::{Deserialize, Serialize};
use tr_world::{Action, WorldConfig};

use crate::frame_bridge::PixelFrameBridge;
use crate::protocol_codec::AdapterProtocolSession;
use crate::subway_profile::{official_target_matrix, AdapterCommandPacket, CorridorViewportCalib};
use crate::{
    AdapterHandshake, AdapterRejectionReason, LocalTargetAdapter, TargetAuthorization,
    TargetCoverageStatus, ADAPTER_PROTOCOL_VERSION,
};

/// Result of exercising an external target authorization policy and frame-action pipeline.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AdapterHarnessAudit {
    pub public_play_rejected: bool,
    pub missing_permission_rejected: bool,
    pub authorized_local_connected: bool,
    pub frames_ingested: usize,
    pub packets_dispatched: usize,
    pub replay_attack_rejected: bool,
    pub subway_surfers_status: TargetCoverageStatus,
}

/// Deterministic offline harness verifying that public targets are strictly blocked while
/// an authorized local/private testbed interface round-trips pixel capture and timed commands.
pub fn run_adapter_compliance_harness(source_sha: &'static str) -> AdapterHarnessAudit {
    let hs = AdapterHandshake {
        protocol: ADAPTER_PROTOCOL_VERSION.into(),
        build_id: "kestrel04-private-harness".into(),
        world_config: WorldConfig::default(),
    };

    let mut blocked_adapter = LocalTargetAdapter::new("kestrel04-private-harness");
    let public_url = TargetAuthorization {
        target_build_id: "kestrel04-private-harness".into(),
        endpoint: "https://subwaysurfers.com/play".into(),
        publisher_permission_ref: "".into(),
        local_private_interface: false,
    };
    let public_play_rejected = blocked_adapter.connect(&public_url, &hs)
        == Err(AdapterRejectionReason::PublicPlayAutomationForbidden);

    let missing_perm = TargetAuthorization {
        target_build_id: "kestrel04-private-harness".into(),
        endpoint: "ws://127.0.0.1:9444/local".into(),
        publisher_permission_ref: " ".into(),
        local_private_interface: true,
    };
    let missing_permission_rejected = blocked_adapter.connect(&missing_perm, &hs)
        == Err(AdapterRejectionReason::MissingPermissionReference);

    let mut local_adapter = LocalTargetAdapter::new("kestrel04-private-harness");
    let permitted = TargetAuthorization {
        target_build_id: "kestrel04-private-harness".into(),
        endpoint: "ws://127.0.0.1:9444/private-dev".into(),
        publisher_permission_ref: "LOCAL-DEV-PERMIT-01".into(),
        local_private_interface: true,
    };
    let authorized_local_connected = local_adapter.connect(&permitted, &hs).is_ok();

    let calib = CorridorViewportCalib::default();
    let mut bridge = PixelFrameBridge::new(calib, 8);
    let dummy_rgb = vec![120u8; 84 * 64 * 3];
    let mut frames_ingested = 0usize;
    for seq in 1..=6u64 {
        if bridge.ingest_rgb_frame(seq, 84, 64, &dummy_rgb).is_ok() {
            frames_ingested += 1;
        }
    }

    let mut proto = AdapterProtocolSession::default();
    let mut packets_dispatched = 0usize;
    let mut last_wire: Option<Vec<u8>> = None;
    for (seq, act) in [
        (1u64, Action::None),
        (2, Action::LaneLeft),
        (3, Action::Jump),
        (4, Action::Roll),
    ] {
        let pkt = AdapterCommandPacket {
            tick: seq * 10,
            target_build_id: "kestrel04-private-harness".into(),
            action: act,
            hold_ms: 16,
        };
        let wire = AdapterProtocolSession::encode_packet(seq, &pkt);
        if proto.decode_and_accept(&wire).is_ok() {
            packets_dispatched += 1;
        }
        last_wire = Some(wire);
    }

    // Resending identical sequence must be rejected to prevent duplicate execution.
    let replay_attack_rejected = last_wire
        .as_ref()
        .is_some_and(|w| proto.decode_and_accept(w).is_err());

    let matrix = official_target_matrix(source_sha);
    let subway_surfers_status = matrix
        .iter()
        .find(|d| d.id.contains("subway"))
        .map(|d| d.status)
        .unwrap_or(TargetCoverageStatus::PermissionBlocked);

    AdapterHarnessAudit {
        public_play_rejected,
        missing_permission_rejected,
        authorized_local_connected,
        frames_ingested,
        packets_dispatched,
        replay_attack_rejected,
        subway_surfers_status,
    }
}
