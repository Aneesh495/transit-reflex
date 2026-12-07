use serde::{Deserialize, Serialize};

/// Canonical separation of failure causes across seeds, agents, latency, and harness.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FailureTaxonomy {
    /// No legal trajectory survives the chunk even under full-information witness search.
    PhysicallyImpossibleSeed,
    /// A valid witness exists under declared bounds, but the evaluated policy crashed.
    PolicyLoss,
    /// Actual sensor/control delay exceeded the declared `control_latency_ticks` budget.
    LatencyFault,
    /// Harness supplied corrupted, out-of-domain, NaN, or truncated observations.
    InvalidHarnessObservation,
    /// Policy survived, but touched a Flux Token during a certified zero-coin benchmark.
    CoinAvoidanceViolation,
}

impl FailureTaxonomy {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::PhysicallyImpossibleSeed => "physically-impossible-seed",
            Self::PolicyLoss => "policy-loss",
            Self::LatencyFault => "latency-fault",
            Self::InvalidHarnessObservation => "invalid-harness-observation",
            Self::CoinAvoidanceViolation => "coin-avoidance-violation",
        }
    }
}

/// Classifies an episode failure given chunk viability, measured latency, and observation health.
pub fn classify_failure(
    chunk_has_witness: bool,
    measured_latency_ticks: u16,
    declared_latency_ticks: u16,
    observation_valid: bool,
) -> FailureTaxonomy {
    if !observation_valid {
        FailureTaxonomy::InvalidHarnessObservation
    } else if !chunk_has_witness {
        FailureTaxonomy::PhysicallyImpossibleSeed
    } else if measured_latency_ticks > declared_latency_ticks {
        FailureTaxonomy::LatencyFault
    } else {
        FailureTaxonomy::PolicyLoss
    }
}
