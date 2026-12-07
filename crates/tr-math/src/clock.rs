use serde::{Deserialize, Serialize};

/// Rational fixed-step numerator (1 second).
pub const DT_NUM: u64 = 1;
/// Rational fixed-step denominator (60 ticks per second).
pub const DT_DEN: u64 = 60;
/// Exact fixed simulation step duration in seconds.
pub const DT_SECS: f64 = (DT_NUM as f64) / (DT_DEN as f64);

/// Deterministic tick-based simulation clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct TickClock {
    pub tick: u64,
}

impl TickClock {
    /// Creates a clock starting at `tick`.
    #[inline]
    pub const fn new(tick: u64) -> Self {
        Self { tick }
    }

    /// Advances the clock by one fixed step.
    #[inline]
    pub fn advance(&mut self) -> u64 {
        self.tick = self.tick.saturating_add(1);
        self.tick
    }

    /// Exact simulated elapsed time in seconds.
    #[inline]
    pub fn elapsed_secs(self) -> f64 {
        (self.tick as f64) * DT_SECS
    }

    /// Exact integer milliseconds (truncated) for display and ledger checks.
    #[inline]
    pub fn elapsed_millis(self) -> u64 {
        (self.tick * 1000) / DT_DEN
    }
}
