use serde::{Deserialize, Serialize};
use tr_math::DT_SECS;

/// Number of parallel rail lanes in Transit Reflex.
pub const NUM_LANES: usize = 3;

/// Lateral center coordinate in meters for lane indices `0, 1, 2`.
pub const LANE_X: [f64; NUM_LANES] = [-2.5, 0.0, 2.5];

/// Width of each rail lane in meters.
pub const LANE_WIDTH: f64 = 2.5;

/// Half-width of the full three-lane corridor in meters.
pub const CORRIDOR_HALF_WIDTH: f64 = 3.75;

/// Difficulty stratification buckets for benchmark and generator evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum DifficultyStratum {
    Calm,
    Standard,
    Adversarial,
    DualFeasible,
}

impl DifficultyStratum {
    /// Returns all benchmark strata in canonical order.
    pub const ALL: [Self; 4] = [
        Self::Calm,
        Self::Standard,
        Self::Adversarial,
        Self::DualFeasible,
    ];

    /// Canonical lowercase identifier.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Calm => "calm",
            Self::Standard => "standard",
            Self::Adversarial => "adversarial",
            Self::DualFeasible => "dual-feasible",
        }
    }
}

/// Visual scenery and palette variant used for skin-independent vision tests.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ThemeVariant {
    MagRailSector9,
    CopperViaduct,
    FrostConduit,
    AmberYard,
}

impl ThemeVariant {
    pub const ALL: [Self; 4] = [
        Self::MagRailSector9,
        Self::CopperViaduct,
        Self::FrostConduit,
        Self::AmberYard,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::MagRailSector9 => "magrail-sector9",
            Self::CopperViaduct => "copper-viaduct",
            Self::FrostConduit => "frost-conduit",
            Self::AmberYard => "amber-yard",
        }
    }
}

/// Declared physical domain parameters and kinematic invariants.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorldConfig {
    /// Fixed simulation step in seconds (1/60 s).
    pub dt_secs: f64,
    /// Minimum forward speed in m/s.
    pub v_fwd_min: f64,
    /// Maximum declared forward speed in m/s (bounded domain for invariant proofs).
    pub v_fwd_max: f64,
    /// Longitudinal acceleration per meter of progress before clamping to `v_fwd_max`.
    pub accel_per_sec: f64,
    /// Standing capsule radius in meters.
    pub capsule_radius: f64,
    /// Standing capsule total height in meters.
    pub standing_height: f64,
    /// Rolling (crouch/slide) capsule total height in meters.
    pub rolling_height: f64,
    /// Duration of a single lane switch in fixed ticks.
    pub lane_switch_ticks: u16,
    /// Initial upward vertical velocity on jump in m/s.
    pub jump_velocity: f64,
    /// Downward gravitational acceleration in m/s^2 (negative).
    pub gravity: f64,
    /// Fast-fall target vertical velocity when rolling mid-air in m/s (negative).
    pub fast_fall_velocity: f64,
    /// Grounded roll posture duration in ticks.
    pub roll_duration_ticks: u16,
    /// Grace ticks after leaving a ledge where jump remains valid.
    pub coyote_ticks: u16,
    /// Maximum vertical step-up height onto ramp lips or deck edges in meters.
    pub max_step_up: f64,
    /// Clearance threshold in meters below which a safe pass counts as a near miss.
    pub near_miss_threshold: f64,
    /// Radius in meters for Flux Token (coin) pickup contact.
    pub coin_pickup_radius: f64,
    /// Observation horizon forward in meters.
    pub observation_horizon_m: f64,
    /// Declared sensor-plus-control latency in fixed ticks.
    pub control_latency_ticks: u16,
    /// Length of each generated track chunk in meters.
    pub chunk_length_m: f64,
}

impl Default for WorldConfig {
    fn default() -> Self {
        Self {
            dt_secs: DT_SECS,
            v_fwd_min: 18.0,
            v_fwd_max: 28.0,
            accel_per_sec: 0.08,
            capsule_radius: 0.35,
            standing_height: 1.75,
            rolling_height: 0.78,
            lane_switch_ticks: 10,
            jump_velocity: 11.4,
            gravity: -32.0,
            fast_fall_velocity: -22.0,
            roll_duration_ticks: 28,
            coyote_ticks: 3,
            max_step_up: 0.35,
            near_miss_threshold: 0.28,
            coin_pickup_radius: 0.58,
            observation_horizon_m: 72.0,
            control_latency_ticks: 2,
            chunk_length_m: 48.0,
        }
    }
}

impl WorldConfig {
    /// Validates that declared physical constants lie inside sound numerical bounds.
    pub fn validate(&self) -> Result<(), String> {
        if self.dt_secs <= 0.0 || !self.dt_secs.is_finite() {
            return Err("dt_secs must be positive and finite".into());
        }
        if self.v_fwd_min <= 0.0 || self.v_fwd_max < self.v_fwd_min {
            return Err("invalid forward speed bounds".into());
        }
        if self.capsule_radius <= 0.05 || self.rolling_height < 2.0 * self.capsule_radius {
            return Err("rolling_height must be at least 2 * capsule_radius".into());
        }
        if self.standing_height <= self.rolling_height {
            return Err("standing_height must exceed rolling_height".into());
        }
        if self.lane_switch_ticks == 0 || self.roll_duration_ticks == 0 {
            return Err("switch and roll tick durations must be positive".into());
        }
        if self.gravity >= 0.0 || self.jump_velocity <= 0.0 {
            return Err("gravity must be negative and jump_velocity positive".into());
        }
        Ok(())
    }

    /// Maximum jump apex height above take-off elevation in meters.
    pub fn max_jump_apex(&self) -> f64 {
        (self.jump_velocity * self.jump_velocity) / (-2.0 * self.gravity)
    }

    /// Approximate airborne duration in seconds for level jump take-off and landing.
    pub fn level_jump_airtime_secs(&self) -> f64 {
        (2.0 * self.jump_velocity) / (-self.gravity)
    }
}
