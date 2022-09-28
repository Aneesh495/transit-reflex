use serde::{Deserialize, Serialize};

/// Real-time WebSocket stream sequence tracking for gap and jitter telemetry.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct WsStreamSequencer {
    pub last_sent_tick: u64,
    pub total_frames_emitted: u64,
    pub skipped_tick_gaps: u64,
    pub dropped_slow_clients: u64,
}

impl WsStreamSequencer {
    /// Registers one outgoing `BroadcastFrame` tick and counts any skipped ticks.
    pub fn record_emit(&mut self, tick: u64) {
        if self.total_frames_emitted > 0 && tick > self.last_sent_tick + 1 {
            self.skipped_tick_gaps += tick - (self.last_sent_tick + 1);
        }
        self.last_sent_tick = tick;
        self.total_frames_emitted += 1;
    }

    /// Increments slow-consumer drop count when socket write blocks past budget.
    pub fn record_slow_drop(&mut self) {
        self.dropped_slow_clients += 1;
    }

    /// Computes frame delivery continuity fraction `[0.0, 1.0]`.
    pub fn delivery_continuity(&self) -> f64 {
        let total = self.total_frames_emitted + self.skipped_tick_gaps;
        if total == 0 {
            1.0
        } else {
            (self.total_frames_emitted as f64) / (total as f64)
        }
    }
}
