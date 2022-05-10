use serde::{Deserialize, Serialize};
use tr_obs::PIXEL_H;
use tr_obs::PIXEL_W;
use tr_world::{Action, Lane};

use crate::{TargetCoverageStatus, SYBO_TERMS_URL};

/// Target capability & compliance record matching `docs/TARGETS.md`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TargetProfileDescriptor {
    pub id: &'static str,
    pub display_name: &'static str,
    pub status: TargetCoverageStatus,
    pub exact_version_or_commit: &'static str,
    pub terms_reference: &'static str,
    pub note: &'static str,
}

/// Normalized normalized-viewport crop box for external local-build pixel capture calibration.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CorridorViewportCalib {
    pub lane_x_norm_edges: [f64; 4],
    pub horizon_y_norm: f64,
    pub player_anchor_y_norm: f64,
    pub frame_width: usize,
    pub frame_height: usize,
}

impl Default for CorridorViewportCalib {
    fn default() -> Self {
        Self {
            lane_x_norm_edges: [0.14, 0.38, 0.62, 0.86],
            horizon_y_norm: 0.28,
            player_anchor_y_norm: 0.86,
            frame_width: PIXEL_W,
            frame_height: PIXEL_H,
        }
    }
}

impl CorridorViewportCalib {
    /// Maps a normalized screen X coordinate `[0.0, 1.0]` into the closest corridor lane.
    pub fn map_norm_x_to_lane(&self, x_norm: f64) -> Lane {
        if x_norm < self.lane_x_norm_edges[1] {
            Lane::LEFT
        } else if x_norm < self.lane_x_norm_edges[2] {
            Lane::CENTER
        } else {
            Lane::RIGHT
        }
    }
}

/// Wire packet emitted over an authorized local/private adapter link (`TransitReflexAdapter/1.0`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AdapterCommandPacket {
    pub tick: u64,
    pub target_build_id: String,
    pub action: Action,
    pub hold_ms: u16,
}

/// Returns the static compliance matrix describing original testbed, official Subway Surfers, and local adapter targets.
pub fn official_target_matrix(source_sha: &'static str) -> Vec<TargetProfileDescriptor> {
    vec![
        TargetProfileDescriptor {
            id: "transit-reflex-original",
            display_name: "Transit Reflex Original Corridor",
            status: TargetCoverageStatus::Verified,
            exact_version_or_commit: source_sha,
            terms_reference: "Original MIT/Apache workspace source",
            note: "Fixed-step 60Hz deterministic simulation, offline headless verification, WebGL2 arena.",
        },
        TargetProfileDescriptor {
            id: "subway-surfers-official-live",
            display_name: "Subway Surfers Official Build",
            status: TargetCoverageStatus::PermissionBlocked,
            exact_version_or_commit: "unverified-public-release",
            terms_reference: SYBO_TERMS_URL,
            note: "Official live/web/APK builds disallow bots/automation under SYBO Terms of Service; requires publisher-permitted private test interface.",
        },
        TargetProfileDescriptor {
            id: "transit-reflex-local-adapter",
            display_name: "Local Private Adapter Target (TransitReflexAdapter/1.0)",
            status: TargetCoverageStatus::Unverified,
            exact_version_or_commit: "local-testbed-0.1",
            terms_reference: "Localhost / private documented publisher interface only",
            note: "Contract tested against mock localhost endpoint; live external private binary attach awaiting pinned target.",
        },
    ]
}
