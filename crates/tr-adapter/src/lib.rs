//! Optional target adapter for a documented publisher-permitted private/local interface.
//! Public play pages, embedded promotional pages, and livestreams confer no automation access
//! and are explicitly rejected by `TargetAuthorization::validate`.

pub mod calib_solver;
pub mod frame_bridge;
pub mod live_bridge_harness;
pub mod protocol_codec;
pub mod subway_profile;
pub mod sync_clock;

pub use calib_solver::{
    fit_viewport_lane_calibration, verify_calibration_classification, LaneCalibrationPoint,
    LaneCalibrationSolution,
};
pub use frame_bridge::{CaptureBridgeStats, PixelFrameBridge};
pub use live_bridge_harness::{run_adapter_compliance_harness, AdapterHarnessAudit};
pub use protocol_codec::{AdapterProtocolSession, AdapterWireFrame};
pub use subway_profile::{
    official_target_matrix, AdapterCommandPacket, CorridorViewportCalib, TargetProfileDescriptor,
};
pub use sync_clock::{CaptureClockSynchronizer, ClockSyncStatus};

use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Action, WorldConfig};

/// Protocol identifier pinned to the Transit Reflex local testbed adapter interface.
pub const ADAPTER_PROTOCOL_VERSION: &str = "TransitReflexAdapter/1.0";

/// Official publisher terms reference prohibiting unauthorized bots and automation.
pub const SYBO_TERMS_URL: &str = "https://sybogames.com/terms-of-service/";

/// Target coverage status matching `docs/TARGETS.md`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum TargetCoverageStatus {
    Verified,
    PermissionBlocked,
    Unavailable,
    Unverified,
}

/// Capabilities required for an authorized exact-build external target.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AuthorizedTargetCapabilities {
    pub platform: String,
    pub exact_version: String,
    pub lane_swaps: bool,
    pub jumps: bool,
    pub rolls: bool,
    pub moving_trains: bool,
    pub ramps: bool,
    pub coin_paths: bool,
}

/// Explicit authorization descriptor required before connecting to an external local build.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TargetAuthorization {
    pub target_build_id: String,
    pub endpoint: String,
    pub publisher_permission_ref: String,
    pub local_private_interface: bool,
}

/// Reasons why an external target connection is refused.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum AdapterRejectionReason {
    PublicPlayAutomationForbidden,
    MissingPermissionReference,
    UnsupportedBuildId,
    ProtocolMismatch,
}

impl TargetAuthorization {
    /// Validates that the target is a documented publisher-permitted private/local interface.
    pub fn validate(&self, pinned_build_id: &str) -> Result<(), AdapterRejectionReason> {
        let lower = self.endpoint.to_ascii_lowercase();
        if !self.local_private_interface
            || lower.contains("http://") && !lower.contains("127.0.0.1") && !lower.contains("localhost")
            || lower.contains("https://")
            || lower.contains("twitch")
            || lower.contains("youtube")
            || lower.contains("subwaysurfers")
            || lower.contains("sybogames")
        {
            return Err(AdapterRejectionReason::PublicPlayAutomationForbidden);
        }
        if self.publisher_permission_ref.trim().is_empty() {
            return Err(AdapterRejectionReason::MissingPermissionReference);
        }
        if self.target_build_id != pinned_build_id {
            return Err(AdapterRejectionReason::UnsupportedBuildId);
        }
        Ok(())
    }
}

/// Handshake frame exchanged with a permitted local target process.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AdapterHandshake {
    pub protocol: String,
    pub build_id: String,
    pub world_config: WorldConfig,
}

/// Optional adapter session enforcing action contract and handshake pinning.
#[derive(Debug, Clone)]
pub struct LocalTargetAdapter {
    pub pinned_build_id: String,
    pub connected: bool,
}

impl LocalTargetAdapter {
    pub fn new(pinned_build_id: impl Into<String>) -> Self {
        Self {
            pinned_build_id: pinned_build_id.into(),
            connected: false,
        }
    }

    pub fn connect(&mut self, auth: &TargetAuthorization, hs: &AdapterHandshake) -> Result<(), AdapterRejectionReason> {
        auth.validate(&self.pinned_build_id)?;
        if hs.protocol != ADAPTER_PROTOCOL_VERSION {
            return Err(AdapterRejectionReason::ProtocolMismatch);
        }
        if hs.build_id != self.pinned_build_id {
            return Err(AdapterRejectionReason::UnsupportedBuildId);
        }
        self.connected = true;
        Ok(())
    }

    /// Validates incoming observation and returns sanitized discrete action wire code.
    pub fn bridge_step(&self, obs: &StructuredObs, cfg: &WorldConfig, action: Action) -> Result<u8, String> {
        if !self.connected {
            return Err("adapter not connected".into());
        }
        obs.validate(cfg).map_err(|e| format!("invalid target observation: {:?}", e))?;
        Ok(action.to_u8())
    }
}
