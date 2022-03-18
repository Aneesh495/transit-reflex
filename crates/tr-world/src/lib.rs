//! Deterministic fixed-step 3D world physics, corridor entities,
//! swept collision resolution, and atomic checkpoint recovery for Transit Reflex.

pub mod actions;
pub mod checkpoint;
pub mod config;
pub mod entities;
pub mod world;

pub use actions::{Action, Posture};
pub use checkpoint::{WorldCheckpoint, CHECKPOINT_FORMAT_VERSION};
pub use config::{
    DifficultyStratum, ThemeVariant, WorldConfig, CORRIDOR_HALF_WIDTH, LANE_WIDTH, LANE_X,
    NUM_LANES,
};
pub use entities::{
    CoinPlacementKind, FluxCoin, Lane, Obstacle, ObstacleKind, OneWayFork, SurfaceKind,
    SurfaceSegment,
};
pub use world::{
    nearest_lane, step_world, CrashInfo, CrashReason, PlayerState, StepOutcome, TickEvent,
    WorldState,
};
