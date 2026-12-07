//! Constrained track chunk generation, adversarial patterns, failure taxonomy,
//! and witness-carrying viability & dual-feasibility provers.

pub mod diagnostics;
pub mod overlap_graph;
pub mod patterns;
pub mod taxonomy;
pub mod viability;

pub use diagnostics::{audit_chunk_stream, catalog_pattern_matrix, ChunkBoundaryAudit};
pub use overlap_graph::{audit_handoff_chain, verify_chunk_handoff, ChunkHandoffEdge};
pub use patterns::{build_pattern_chunk, ChunkWitness, PatternKind, TrackChunk};
pub use taxonomy::{classify_failure, FailureTaxonomy};
pub use viability::{ChunkGenerator, ViabilityProver};
