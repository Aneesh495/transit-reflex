//! Deterministic fixed-step 3D world physics, corridor entities,
//! swept collision resolution, and atomic checkpoint recovery for Transit Reflex.

pub mod actions;
pub mod biome_lighting;
pub mod checkpoint;
pub mod checkpoint_ledger;
pub mod config;
pub mod corridor_events;
pub mod corridor_physics_audit;
pub mod entities;
pub mod event_log;
pub mod kinematics_profile;
pub mod kinematics_table;
pub mod metrics;
pub mod multi_track_scheduler;
pub mod physics_substep;
pub mod ring_history;
pub mod scenery;
pub mod spatial_grid;
pub mod telemetry_aggregator;
pub mod world;

pub use actions::{Action, Posture};
pub use biome_lighting::{
    compute_atmosphere_lut, generate_catenary_spans, AtmosphereBand, CameraRigState,
    CatenaryGantrySpan,
};
pub use checkpoint::{WorldCheckpoint, CHECKPOINT_FORMAT_VERSION};
pub use checkpoint_ledger::{CheckpointAnchorEntry, CheckpointAnchorLedger};
pub use config::{
    DifficultyStratum, ThemeVariant, WorldConfig, CORRIDOR_HALF_WIDTH, LANE_WIDTH, LANE_X,
    NUM_LANES,
};
pub use corridor_events::{ChunkActivityBin, EpisodeActivityProfiler};
pub use corridor_physics_audit::{
    audit_corridor_physics_continuity, lane_transition_lateral_bound_m,
    CorridorPhysicsAuditReport, PhysicsAuditAnomaly,
};
pub use entities::{
    CoinPlacementKind, FluxCoin, Lane, Obstacle, ObstacleKind, OneWayFork, SurfaceKind,
    SurfaceSegment,
};
pub use event_log::EventLedger;
pub use kinematics_profile::{
    build_motion_profile_table, minimum_reaction_distance_m, runner_specific_energy,
    MotionProfileTable, MotionSamplePoint,
};
pub use kinematics_table::KinematicEnvelope;
pub use metrics::CoinOpportunityAudit;
pub use multi_track_scheduler::{
    audit_opposing_vehicle_spacing, predict_tram_arrival_slots, RailTimetableWindow,
    ScheduleConflictMatrix,
};
pub use physics_substep::{audit_480hz_substep_parity, SubstepParityReport};
pub use ring_history::{CollisionReviewBuffer, ReviewFrame};
pub use scenery::{generate_viaduct_bays, RunnerPose, ThemeLightingProfile, ViaductBay};
pub use spatial_grid::{CorridorSpatialGrid, GridCellDensity, GRID_CELL_LEN_M};
pub use telemetry_aggregator::{
    summarize_episode_cohort, CohortTelemetrySummary, EpisodeKpiCollector, EpisodeKpiSummary,
};
pub use world::{
    nearest_lane, step_world, CrashInfo, CrashReason, PlayerState, StepOutcome, TickEvent,
    WorldState,
};
