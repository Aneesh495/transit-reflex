use serde::{Deserialize, Serialize};

use crate::ReplayBundle;

/// Normalized timeline entry extracted across coins, near misses, checkpoints, and crashes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TimelineEventRecord {
    pub tick: u64,
    pub sim_secs: f64,
    pub category: String,
    pub detail: String,
}

/// Chronological audit timeline constructed from a deterministic `ReplayBundle`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReplayEventTimeline {
    pub run_id: String,
    pub seed: u64,
    pub dt_secs: f64,
    pub total_events: usize,
    pub entries: Vec<TimelineEventRecord>,
}

impl ReplayEventTimeline {
    /// Exports chronological timeline events as CSV.
    pub fn to_csv(&self) -> String {
        let mut s = String::from("tick,sim_secs,category,detail\n");
        for e in &self.entries {
            s.push_str(&format!(
                "{},{:.4},{},{}\n",
                e.tick, e.sim_secs, e.category, e.detail
            ));
        }
        s
    }

    /// Computes inter-event average tick interval across recorded timeline entries.
    pub fn mean_event_spacing_ticks(&self) -> f64 {
        if self.entries.len() < 2 {
            return 0.0;
        }
        let span = self
            .entries
            .last()
            .unwrap()
            .tick
            .saturating_sub(self.entries.first().unwrap().tick);
        (span as f64) / ((self.entries.len() - 1) as f64)
    }
}

/// Builds a strictly tick-sorted timeline merging all observable events in `bundle`.
pub fn build_replay_timeline(bundle: &ReplayBundle) -> ReplayEventTimeline {
    let dt = bundle.config.dt_secs;
    let mut entries = Vec::new();

    for &(t, id, val) in &bundle.coin_events {
        entries.push(TimelineEventRecord {
            tick: t,
            sim_secs: (t as f64) * dt,
            category: "coin".into(),
            detail: format!("coin_id={} value={}", id, val),
        });
    }
    for &(t, id, clr) in &bundle.near_miss_events {
        entries.push(TimelineEventRecord {
            tick: t,
            sim_secs: (t as f64) * dt,
            category: "near-miss".into(),
            detail: format!("obstacle_id={} clearance_m={:.3}", id, clr),
        });
    }
    for cp in &bundle.checkpoints {
        entries.push(TimelineEventRecord {
            tick: cp.tick,
            sim_secs: (cp.tick as f64) * dt,
            category: "checkpoint".into(),
            detail: format!("dist_m={:.1} hash={:.10}", cp.distance_m, cp.state_hash),
        });
    }
    for d in &bundle.death_events {
        entries.push(TimelineEventRecord {
            tick: d.tick,
            sim_secs: (d.tick as f64) * dt,
            category: "crash".into(),
            detail: format!("reason={:?} toi={:.3}", d.reason, d.toi),
        });
    }

    entries.sort_by(|a, b| a.tick.cmp(&b.tick).then_with(|| a.category.cmp(&b.category)));
    let total_events = entries.len();
    ReplayEventTimeline {
        run_id: bundle.run_id.clone(),
        seed: bundle.seed,
        dt_secs: dt,
        total_events,
        entries,
    }
}
