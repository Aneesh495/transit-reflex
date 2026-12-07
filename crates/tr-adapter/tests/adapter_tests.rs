use tr_adapter::{
    AdapterHandshake, AdapterRejectionReason, LocalTargetAdapter, TargetAuthorization,
    ADAPTER_PROTOCOL_VERSION,
};
use tr_world::WorldConfig;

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
}
