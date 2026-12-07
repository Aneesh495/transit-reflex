//! Discrete interval abstraction, closed safety invariant verification,
//! and boundary edge conservatism auditor for Transit Reflex.

pub mod abstraction;
pub mod invariant;

pub use abstraction::{
    check_abstract_step_safety, step_abstract, AbstractSafetyResult, AbstractState, PostureMask,
};
pub use invariant::{
    audit_regulator_edges, check_domain_scope, EdgeAuditReport, EdgeCategoryStats,
    OutOfScopeReason, RegulatorEdgeKind,
};
