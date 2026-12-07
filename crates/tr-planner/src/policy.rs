use serde::{Deserialize, Serialize};
use tr_math::Vec3;
use tr_obs::StructuredObs;
use tr_world::{Action, WorldConfig, WorldState};

/// Supported agent and baseline modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PolicyMode {
    SurviveCollect,
    SurviveAvoidCoins,
    GreedyReflex,
    CenterBaseline,
    LearnedScorer,
    PixelPlanner,
    PrivilegedOracle,
}

impl PolicyMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::SurviveCollect => "survive-collect",
            Self::SurviveAvoidCoins => "survive-avoid-coins",
            Self::GreedyReflex => "greedy-reflex",
            Self::CenterBaseline => "center-baseline",
            Self::LearnedScorer => "learned-scorer",
            Self::PixelPlanner => "pixel-planner",
            Self::PrivilegedOracle => "privileged-oracle",
        }
    }

    pub fn from_str_name(s: &str) -> Option<Self> {
        match s {
            "survive-collect" => Some(Self::SurviveCollect),
            "survive-avoid-coins" => Some(Self::SurviveAvoidCoins),
            "greedy-reflex" => Some(Self::GreedyReflex),
            "center-baseline" => Some(Self::CenterBaseline),
            "learned-scorer" => Some(Self::LearnedScorer),
            "pixel-planner" => Some(Self::PixelPlanner),
            "privileged-oracle" => Some(Self::PrivilegedOracle),
            _ => None,
        }
    }

    /// True if allowed to score in observation-limited leaderboards (Oracle is excluded).
    pub const fn is_scoring_eligible(self) -> bool {
        !matches!(self, Self::PrivilegedOracle)
    }
}

/// Decision output including safety slack, reachable lanes, and overlay geometry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlannerDecision {
    pub action: Action,
    pub mode: PolicyMode,
    pub safe_action_slack_secs: f64,
    pub min_clearance_m: f64,
    pub reachable_lanes_mask: u8,
    pub predicted_trajectory: Vec<Vec3>,
    pub expected_coins: u32,
    pub coin_conflict_detected: bool,
    pub used_fallback: bool,
}

/// Shared decision interface for all observation-limited policies.
pub trait ObservationAgent {
    fn mode(&self) -> PolicyMode;
    fn decide(&mut self, obs: &StructuredObs, config: &WorldConfig) -> PlannerDecision;
}

/// Privileged oracle interface (measures regret only; never scores as observation agent).
pub trait OracleEvaluator {
    fn decide_oracle(&mut self, world: &WorldState) -> PlannerDecision;
}
