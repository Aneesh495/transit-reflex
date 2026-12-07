use serde::{Deserialize, Serialize};
use tr_math::{Aabb3, Vec3};

use crate::config::LANE_X;

/// Discrete lane index (`0 = Left`, `1 = Center`, `2 = Right`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Lane(pub u8);

impl Lane {
    pub const LEFT: Self = Self(0);
    pub const CENTER: Self = Self(1);
    pub const RIGHT: Self = Self(2);
    pub const ALL: [Self; 3] = [Self::LEFT, Self::CENTER, Self::RIGHT];

    #[inline]
    pub fn from_index(idx: usize) -> Option<Self> {
        match idx {
            0 => Some(Self::LEFT),
            1 => Some(Self::CENTER),
            2 => Some(Self::RIGHT),
            _ => None,
        }
    }

    #[inline]
    pub const fn index(self) -> usize {
        self.0 as usize
    }

    #[inline]
    pub fn x_center(self) -> f64 {
        LANE_X[self.index().min(2)]
    }

    #[inline]
    pub fn shift(self, delta: i8) -> Option<Self> {
        let next = (self.0 as i8) + delta;
        if (0..=2).contains(&next) {
            Some(Self(next as u8))
        } else {
            None
        }
    }
}

/// Obstacle archetype in the Transit Reflex rail corridor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ObstacleKind {
    /// Low ground barrier (jumpable or lane-switchable).
    LowHurdle,
    /// Overhead signal gantry (roll-under or lane-switchable).
    HighGantry,
    /// Full-height track abutment or pillar (must change lane or traverse elevated deck).
    FullPillar,
    /// Physical one-way fork divider placed on a lane seam.
    ForkDivider,
    /// High-speed oncoming express passenger tram (walkable roof via ramp).
    ExpressTram,
    /// Medium-speed oncoming freight car (walkable roof via ramp).
    FreightCar,
    /// Fast opposing maintenance sweep drone.
    SweepDrone,
}

impl ObstacleKind {
    /// True if the obstacle moves in world coordinates.
    pub const fn is_moving(self) -> bool {
        matches!(self, Self::ExpressTram | Self::FreightCar | Self::SweepDrone)
    }

    /// True if tall enough to cast line-of-sight occlusion shadows behind it.
    pub const fn is_occluder(self) -> bool {
        matches!(self, Self::FullPillar | Self::ExpressTram | Self::FreightCar)
    }

    /// True if the runner can land and run on the top surface of this obstacle.
    pub const fn has_walkable_roof(self) -> bool {
        matches!(self, Self::ExpressTram | Self::FreightCar)
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::LowHurdle => "low-hurdle",
            Self::HighGantry => "high-gantry",
            Self::FullPillar => "full-pillar",
            Self::ForkDivider => "fork-divider",
            Self::ExpressTram => "express-tram",
            Self::FreightCar => "freight-car",
            Self::SweepDrone => "sweep-drone",
        }
    }
}

/// Physical obstacle instance with deterministic linear motion.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Obstacle {
    pub id: u64,
    pub kind: ObstacleKind,
    pub lane: Lane,
    /// Current axis-aligned bounding box in world coordinates.
    pub bounds: Aabb3,
    /// Constant velocity in m/s (typically `(0, 0, v_z)` with `v_z <= 0` for oncoming cars).
    pub velocity: Vec3,
    /// Whether this obstacle is active in collision and observation queries.
    pub active: bool,
    /// Optional tag identifying composite adversarial patterns.
    pub pattern_tag: u16,
}

impl Obstacle {
    /// Returns the obstacle's AABB after advancing by `dt` seconds.
    #[inline]
    pub fn bounds_after(&self, dt: f64) -> Aabb3 {
        self.bounds.translated(self.velocity * dt)
    }

    /// Returns obstacle speed magnitude toward the runner (positive if oncoming).
    #[inline]
    pub fn oncoming_speed(&self) -> f64 {
        (-self.velocity.z).max(0.0)
    }
}

/// Elevated track deck, ramp, or gap surface segment.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum SurfaceKind {
    /// Inclined ramp rising or descending between `y_start` and `y_end`.
    Ramp,
    /// Flat elevated catwalk or viaduct deck at `y_start == y_end`.
    ElevatedDeck,
    /// Structural rail bed gap requiring jump or elevated bypass.
    DeckGap,
}

/// Walkable or hazardous track surface feature.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SurfaceSegment {
    pub id: u64,
    pub kind: SurfaceKind,
    pub lane: Lane,
    pub z_start: f64,
    pub z_end: f64,
    pub y_start: f64,
    pub y_end: f64,
    /// Minimum safe height above `0` if `kind == DeckGap`.
    pub gap_floor_y: f64,
}

impl SurfaceSegment {
    /// Evaluates surface elevation at longitudinal coordinate `z` inside `[z_start, z_end]`.
    pub fn elevation_at(&self, z: f64) -> Option<f64> {
        if z < self.z_start || z > self.z_end {
            return None;
        }
        let len = (self.z_end - self.z_start).max(1e-6);
        let t = ((z - self.z_start) / len).clamp(0.0, 1.0);
        Some(match self.kind {
            SurfaceKind::Ramp => self.y_start + (self.y_end - self.y_start) * t,
            SurfaceKind::ElevatedDeck => self.y_start,
            SurfaceKind::DeckGap => self.gap_floor_y,
        })
    }
}

/// One-way directional switch/fork restricting lane transitions over `[z_start, z_end]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OneWayFork {
    pub id: u64,
    pub z_start: f64,
    pub z_end: f64,
    /// Seam index (`0` = boundary between Left and Center at x=-1.25; `1` = between Center and Right at x=+1.25).
    pub seam: u8,
    /// Allowed crossing direction across the seam (`+1` = left-to-right only, `-1` = right-to-left only).
    pub allowed_dir: i8,
}

impl OneWayFork {
    /// Checks whether moving from `from_lane` toward `from_lane + dir` crosses this fork illegally.
    pub fn blocks_transition(&self, z: f64, from_lane: Lane, dir: i8) -> bool {
        if z < self.z_start || z > self.z_end || dir == 0 {
            return false;
        }
        let crossing_seam = match (from_lane.0, dir) {
            (0, 1) | (1, -1) => 0u8,
            (1, 1) | (2, -1) => 1u8,
            _ => return false,
        };
        crossing_seam == self.seam && dir != self.allowed_dir
    }
}

/// Classification of coin placement relative to dual-feasibility.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CoinPlacementKind {
    /// Placed in an open pocket that is trivially avoidable and collectable.
    OptionalSafe,
    /// Placed along a tight jump/roll arc requiring commitment.
    RiskReward,
    /// Placed inside a corridor bottleneck where coin avoidance may conflict with survival.
    DualConflict,
}

/// Collectible Flux Token entity.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FluxCoin {
    pub id: u64,
    pub lane: Lane,
    pub pos: Vec3,
    pub radius: f64,
    pub value: u32,
    pub collected: bool,
    pub placement: CoinPlacementKind,
}
