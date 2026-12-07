//! Constrained track chunk generation, adversarial patterns, failure taxonomy,
//! and witness-carrying viability & dual-feasibility provers.

pub mod patterns;
pub mod taxonomy;
pub mod viability;

pub use patterns::{build_pattern_chunk, ChunkWitness, PatternKind, TrackChunk};
pub use taxonomy::{classify_failure, FailureTaxonomy};
pub use viability::{ChunkGenerator, ViabilityProver};
