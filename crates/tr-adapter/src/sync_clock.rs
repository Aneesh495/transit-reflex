use serde::{Deserialize, Serialize};

/// Phase-locked capture synchronizer tracking latency drift between external render intervals
/// and canonical `16.667 ms` (`60 Hz`) Transit Reflex fixed simulation ticks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CaptureClockSynchronizer {
    pub nominal_step_ms: f64,
    pub estimated_offset_ms: f64,
    pub estimated_drift_ppm: f64,
    pub samples_observed: u64,
    pub max_phase_error_ms: f64,
    last_host_ms: Option<f64>,
    last_target_tick: Option<u64>,
}

/// Snapshot of current clock discipline health for local-dev adapter streams.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ClockSyncStatus {
    pub synchronized: bool,
    pub estimated_offset_ms: f64,
    pub estimated_drift_ppm: f64,
    pub recommended_lead_ticks: u16,
}

impl Default for CaptureClockSynchronizer {
    fn default() -> Self {
        Self {
            nominal_step_ms: 1000.0 / 60.0,
            estimated_offset_ms: 0.0,
            estimated_drift_ppm: 0.0,
            samples_observed: 0,
            max_phase_error_ms: 0.0,
            last_host_ms: None,
            last_target_tick: None,
        }
    }
}

impl CaptureClockSynchronizer {
    /// Updates second-order PLL estimate from an incoming `(host_timestamp_ms, target_tick)` pair.
    pub fn observe_frame_timestamp(&mut self, host_timestamp_ms: f64, target_tick: u64) {
        if !host_timestamp_ms.is_finite() {
            return;
        }
        self.samples_observed += 1;

        if let (Some(prev_ms), Some(prev_tick)) = (self.last_host_ms, self.last_target_tick) {
            if target_tick > prev_tick && host_timestamp_ms > prev_ms {
                let d_ticks = (target_tick - prev_tick) as f64;
                let expected_dt = d_ticks * self.nominal_step_ms;
                let observed_dt = host_timestamp_ms - prev_ms;
                let phase_err = observed_dt - expected_dt;

                if phase_err.abs() > self.max_phase_error_ms {
                    self.max_phase_error_ms = phase_err.abs();
                }

                // First-order exponential filter + drift ppm integration clamped to safe range.
                self.estimated_offset_ms = 0.8 * self.estimated_offset_ms + 0.2 * phase_err;
                let inst_ppm = (phase_err / expected_dt.max(1e-3)) * 1_000_000.0;
                self.estimated_drift_ppm =
                    (0.9 * self.estimated_drift_ppm + 0.1 * inst_ppm).clamp(-50_000.0, 50_000.0);
            }
        }

        self.last_host_ms = Some(host_timestamp_ms);
        self.last_target_tick = Some(target_tick);
    }

    /// Reports clock synchronization quality and integer lead compensation under bounded latency.
    pub fn status(&self) -> ClockSyncStatus {
        let abs_off = self.estimated_offset_ms.abs();
        let synchronized = self.samples_observed >= 2 && abs_off < self.nominal_step_ms * 1.5;
        let extra_ticks = if abs_off > self.nominal_step_ms * 0.6 {
            1
        } else {
            0
        };
        ClockSyncStatus {
            synchronized,
            estimated_offset_ms: self.estimated_offset_ms,
            estimated_drift_ppm: self.estimated_drift_ppm,
            recommended_lead_ticks: 2 + extra_ticks,
        }
    }
}
