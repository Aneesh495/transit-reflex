//! Discrete interval abstraction, closed safety invariant verification,
//! and boundary edge conservatism auditor for Transit Reflex.

pub mod abstraction;
pub mod inductive;
pub mod invariant;
pub mod reach_lattice;

pub use abstraction::{
    check_abstract_step_safety, step_abstract, AbstractSafetyResult, AbstractState, PostureMask,
};
pub use inductive::{abstract_state_in_domain, verify_inductive_tube, InductiveTubeResult};
pub use invariant::{
    audit_regulator_edges, check_domain_scope, EdgeAuditReport, EdgeCategoryStats,
    OutOfScopeReason, RegulatorEdgeKind,
};
pub use reach_lattice::{
    compute_viability_kernel, ElevationBand, LatticeNode, ViabilityKernelReport,
};
