//! Constrained track chunk generation, adversarial patterns, failure taxonomy,
//! and witness-carrying viability & dual-feasibility provers.

pub mod adversarial_suite;
pub mod coverage_tracker;
pub mod diagnostics;
pub mod grammar_corpus;
pub mod motif_combinator;
pub mod overlap_graph;
pub mod patterns;
pub mod seed_census;
pub mod statistical_validator;
pub mod stress_matrix;
pub mod taxonomy;
pub mod telemetry_corpus;
pub mod viability;

pub use adversarial_suite::{
    audit_composite_suite, build_composite_scenario, CompositeScenarioAudit,
    CompositeScenarioKind, CompositeSuiteReport,
};
pub use coverage_tracker::{measure_generator_pairwise_coverage, PairwiseCoverageReport};
pub use diagnostics::{audit_chunk_stream, catalog_pattern_matrix, ChunkBoundaryAudit};
pub use grammar_corpus::{compile_motif_corpus, CorpusFingerprint, CorridorMotifKind};
pub use motif_combinator::{
    build_and_verify_motif_chain, standard_adversarial_motif_sequence, StitchedMotifChain,
};
pub use overlap_graph::{audit_handoff_chain, verify_chunk_handoff, ChunkHandoffEdge};
pub use patterns::{build_pattern_chunk, ChunkWitness, PatternKind, TrackChunk};
pub use seed_census::{run_seed_census, SeedCensusReport};
pub use statistical_validator::{audit_generator_distribution, ChunkDistributionReport};
pub use stress_matrix::{
    run_generator_stress_matrix, GeneratorStressMatrix, StressPointConfig, StressPointOutcome,
};
pub use taxonomy::{classify_failure, FailureTaxonomy};
pub use telemetry_corpus::{
    build_difficulty_calibration_corpus, DifficultyCalibrationCorpus, StratumDensityPoint,
};
pub use viability::{ChunkGenerator, ViabilityProver};
