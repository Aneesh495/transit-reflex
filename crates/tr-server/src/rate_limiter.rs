use serde::{Deserialize, Serialize};

/// Token-bucket command admission governor protecting `LiveSession` from burst floods.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommandRateLimiter {
    pub capacity_tokens: f64,
    pub tokens: f64,
    pub refill_per_tick: f64,
    pub accepted_commands: u64,
    pub throttled_commands: u64,
}

impl Default for CommandRateLimiter {
    fn default() -> Self {
        Self::new(16.0, 0.5)
    }
}

impl CommandRateLimiter {
    /// Creates a new limiter holding at most `capacity_tokens` refilled by `refill_per_tick`.
    pub fn new(capacity_tokens: f64, refill_per_tick: f64) -> Self {
        let cap = capacity_tokens.max(1.0);
        Self {
            capacity_tokens: cap,
            tokens: cap,
            refill_per_tick: refill_per_tick.max(0.01),
            accepted_commands: 0,
            throttled_commands: 0,
        }
    }

    /// Advances refill by `ticks` and resets/caps tokens at capacity.
    pub fn advance_ticks(&mut self, ticks: u64) {
        let gain = (ticks as f64) * self.refill_per_tick;
        self.tokens = (self.tokens + gain).min(self.capacity_tokens);
    }

    /// Attempts to consume one token for an interactive REST/WS control packet.
    pub fn try_acquire(&mut self) -> bool {
        if self.tokens >= 1.0 {
            self.tokens -= 1.0;
            self.accepted_commands += 1;
            true
        } else {
            self.throttled_commands += 1;
            false
        }
    }

    /// Returns fraction of submitted commands accepted cleanly.
    pub fn admission_rate(&self) -> f64 {
        let tot = self.accepted_commands + self.throttled_commands;
        if tot == 0 {
            1.0
        } else {
            (self.accepted_commands as f64) / (tot as f64)
        }
    }
}
