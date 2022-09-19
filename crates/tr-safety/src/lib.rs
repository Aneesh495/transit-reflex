//! Discrete interval abstraction, closed safety invariant verification,
//! and boundary edge conservatism auditor for Transit Reflex.

pub mod abstraction;
pub mod boundary_fuzzer;
pub mod cbf_certificate;
pub mod inductive;
pub mod interval_solver;
pub mod invariant;
pub mod invariant_ledger;
pub mod polytope_reach;
pub mod reach_lattice;
pub mod reachability_tree;
pub mod set_invariance;
pub mod speed_envelope;
pub mod tube_composer;
pub mod zonotope;

pub use abstraction::{
    check_abstract_step_safety, step_abstract, AbstractSafetyResult, AbstractState, PostureMask,
};
pub use zonotope::Zonotope3;
pub use boundary_fuzzer::{
    run_boundary_manifold_fuzz, BoundaryFuzzReport, BoundaryHistogram,
};
pub use cbf_certificate::{
    certify_discrete_cbf_trace, BarrierStepWitness, CbfSafetyCertificate,
};
pub use inductive::{abstract_state_in_domain, verify_inductive_tube, InductiveTubeResult};
pub use interval_solver::{
    branch_and_prune_min_separation, check_straight_horizon_interval, IntervalSeparationBound,
};
pub use invariant::{
    audit_regulator_edges, check_domain_scope, EdgeAuditReport, EdgeCategoryStats,
    OutOfScopeReason, RegulatorEdgeKind,
};
pub use invariant_ledger::{
    build_global_invariant_ledger, GlobalInvariantLedger, SeedInvariantRow,
};
pub use polytope_reach::{
    verify_longitudinal_safe_polytopes, ConvexPolygon2D, HalfPlane2D, PolytopeTubeSlice,
};
pub use reach_lattice::{
    compute_viability_kernel, ElevationBand, LatticeNode, ViabilityKernelReport,
};
pub use reachability_tree::{verify_escape_reachability_tree, EscapeTreeAudit};
pub use set_invariance::{
    audit_empty_track_invariant_core, compute_discrete_control_invariant_set, CisCellSummary,
    ControlInvariantSetReport,
};
pub use speed_envelope::{
    analyze_speed_safety_envelope, SpeedEnvelopeAudit, SpeedSafetyEnvelopePoint,
};
pub use tube_composer::{
    compose_verified_tube_bundle, ChainedTubeSegment, CorridorTubeBundle,
};
