use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_obs::{LatencyBuffer, StructuredObs};
use tr_world::{step_world, Action, CrashReason, WorldState};

use crate::ReplayBundle;

/// Root-cause fault category assigned to a death or tight near-miss window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum AttributionClass {
    SafeNoFault,
    LatencyEnvelopeBreach,
    ObservationOcclusionBlindspot,
    PolicySuboptimalChoice,
    CoinConflictTrap,
}

impl AttributionClass {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::SafeNoFault => "safe-no-fault",
            Self::LatencyEnvelopeBreach => "latency-envelope-breach",
            Self::ObservationOcclusionBlindspot => "occlusion-blindspot",
            Self::PolicySuboptimalChoice => "policy-suboptimal-choice",
            Self::CoinConflictTrap => "coin-conflict-trap",
        }
    }
}

/// Forensic post-mortem record captured for one crash or critical near-miss event.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ForensicIncidentWindow {
    pub incident_tick: u64,
    pub is_fatal: bool,
    pub reason: Option<CrashReason>,
    pub distance_m: f64,
    pub occluded_obstacles_at_decision: usize,
    pub latency_ticks: u16,
    pub counterfactual_lookback_ticks: u64,
    pub survival_alternative_exists: bool,
    pub counterfactual_safe_action: Option<Action>,
    pub attribution: AttributionClass,
}

/// Clearance quantile distribution collected across an entire replay run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ClearanceQuantiles {
    pub sample_count: usize,
    pub min_m: f64,
    pub p05_m: f64,
    pub p50_m: f64,
    pub p95_m: f64,
}

/// Complete forensic failure and margin attribution summary for a `ReplayBundle`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReplayForensicSummary {
    pub run_id: String,
    pub seed: u64,
    pub total_ticks: u64,
    pub fatal_incidents: usize,
    pub near_miss_incidents: usize,
    pub attribution_counts: BTreeMap<String, usize>,
    pub clearance_quantiles: ClearanceQuantiles,
    pub windows: Vec<ForensicIncidentWindow>,
}

impl ReplayForensicSummary {
    /// Renders a structured Markdown forensic summary table.
    pub fn to_markdown(&self) -> String {
        let mut s = format!(
            "### Replay Forensics (`{}` / seed `{}`)\n\n- Ticks: `{}` | Fatalities: `{}` | Critical Near-Misses: `{}`\n- Clearance quantiles (m): min `{:.3}`, p05 `{:.3}`, p50 `{:.3}`, p95 `{:.3}`\n\n| Tick | Fatal | Distance (m) | Occluded | Survival Alt | Counterfactual Action | Attribution |\n| ---: | :---: | ---: | ---: | :---: | --- | --- |\n",
            self.run_id,
            self.seed,
            self.total_ticks,
            self.fatal_incidents,
            self.near_miss_incidents,
            self.clearance_quantiles.min_m,
            self.clearance_quantiles.p05_m,
            self.clearance_quantiles.p50_m,
            self.clearance_quantiles.p95_m
        );
        for w in &self.windows {
            let alt = w
                .counterfactual_safe_action
                .map(|a| a.as_str())
                .unwrap_or("none");
            s.push_str(&format!(
                "| {} | {} | {:.1} | {} | {} | `{}` | `{}` |\n",
                w.incident_tick,
                w.is_fatal,
                w.distance_m,
                w.occluded_obstacles_at_decision,
                w.survival_alternative_exists,
                alt,
                w.attribution.as_str()
            ));
        }
        s
    }
}

fn find_counterfactual_survival_action(
    snapshot_world: &WorldState,
    snapshot_gen: &ChunkGenerator,
    horizon_ticks: u64,
) -> Option<Action> {
    for &candidate in &Action::ALL {
        let mut w = snapshot_world.clone();
        let g = snapshot_gen.clone();
        let mut survived = true;
        for step_idx in 0..horizon_ticks {
            g.ensure_horizon(&mut w);
            let act = if step_idx == 0 { candidate } else { Action::None };
            let out = step_world(&mut w, act);
            if !out.alive {
                survived = false;
                break;
            }
        }
        if survived {
            return Some(candidate);
        }
    }
    None
}

fn compute_quantiles(mut values: Vec<f64>) -> ClearanceQuantiles {
    if values.is_empty() {
        return ClearanceQuantiles {
            sample_count: 0,
            min_m: 0.0,
            p05_m: 0.0,
            p50_m: 0.0,
            p95_m: 0.0,
        };
    }
    values.sort_by(|a, b| a.total_cmp(b));
    let n = values.len();
    let idx = |pct: f64| -> usize { ((pct * ((n - 1) as f64)).round() as usize).min(n - 1) };
    ClearanceQuantiles {
        sample_count: n,
        min_m: values[0],
        p05_m: values[idx(0.05)],
        p50_m: values[idx(0.50)],
        p95_m: values[idx(0.95)],
    }
}

/// Re-executes `bundle` and performs counterfactual root-cause analysis on any crash or near-miss.
pub fn audit_replay_forensics(
    bundle: &ReplayBundle,
    max_incident_windows: usize,
) -> Result<ReplayForensicSummary, String> {
    if bundle.actions.len() as u64 != bundle.total_ticks {
        return Err(format!(
            "replay action count {} != declared ticks {}",
            bundle.actions.len(),
            bundle.total_ticks
        ));
    }

    let lookback = (bundle.config.lane_switch_ticks as u64)
        .max(bundle.config.control_latency_ticks as u64 + 6)
        .min(24);

    let mut gen = ChunkGenerator::new(bundle.seed, bundle.stratum, bundle.config.clone());
    let mut world = WorldState::new(
        bundle.seed,
        bundle.stratum,
        bundle.theme,
        bundle.config.clone(),
    );
    let mut lat = LatencyBuffer::new(bundle.config.control_latency_ticks);

    let mut history: Vec<(WorldState, ChunkGenerator, usize)> = Vec::new();
    let mut clearances: Vec<f64> = Vec::with_capacity(bundle.actions.len());
    let mut windows = Vec::new();
    let mut attribution_counts: BTreeMap<String, usize> = BTreeMap::new();
    let mut fatal_incidents = 0usize;
    let mut near_miss_incidents = 0usize;

    for (t_idx, &act_u8) in bundle.actions.iter().enumerate() {
        if !world.player.alive {
            let next_seed = bundle.seed.wrapping_add(t_idx as u64 + 1);
            world = WorldState::new(next_seed, bundle.stratum, bundle.theme, bundle.config.clone());
            gen = ChunkGenerator::new(next_seed, bundle.stratum, bundle.config.clone());
            lat = LatencyBuffer::new(bundle.config.control_latency_ticks);
        }
        gen.ensure_horizon(&mut world);

        let occluded = StructuredObs::extract(&world, lat.pending())
            .map(|o| o.occluded_count)
            .unwrap_or(0);

        if history.len() >= (lookback as usize) + 1 {
            history.remove(0);
        }
        history.push((world.clone(), gen.clone(), occluded));

        let cmd = Action::from_u8(act_u8).unwrap_or(Action::None);
        let applied = lat.push_and_pop(cmd);
        let out = step_world(&mut world, applied);

        if out.min_obstacle_clearance.is_finite() {
            clearances.push(out.min_obstacle_clearance);
        }

        let is_fatal = !out.alive;
        let is_critical_near_miss = out.near_miss_delta > 0 && out.min_obstacle_clearance < 0.35;

        if (is_fatal || is_critical_near_miss) && windows.len() < max_incident_windows {
            if is_fatal {
                fatal_incidents += 1;
            } else {
                near_miss_incidents += 1;
            }

            let (snap_world, snap_gen, snap_occluded) = history
                .first()
                .expect("history populated on every step")
                .clone();

            let cf_action =
                find_counterfactual_survival_action(&snap_world, &snap_gen, lookback + 6);
            let attribution = if !is_fatal {
                AttributionClass::SafeNoFault
            } else if snap_occluded > 0 {
                AttributionClass::ObservationOcclusionBlindspot
            } else if cf_action.is_some() {
                if !world.coins.is_empty() && bundle.avoidable_coins_on_route > 0 {
                    AttributionClass::CoinConflictTrap
                } else {
                    AttributionClass::PolicySuboptimalChoice
                }
            } else {
                AttributionClass::LatencyEnvelopeBreach
            };

            *attribution_counts
                .entry(attribution.as_str().to_string())
                .or_insert(0) += 1;

            windows.push(ForensicIncidentWindow {
                incident_tick: out.tick,
                is_fatal,
                reason: world.player.crash.as_ref().map(|c| c.reason),
                distance_m: world.player.distance_m,
                occluded_obstacles_at_decision: snap_occluded,
                latency_ticks: bundle.config.control_latency_ticks,
                counterfactual_lookback_ticks: lookback,
                survival_alternative_exists: cf_action.is_some(),
                counterfactual_safe_action: cf_action,
                attribution,
            });
        }

        world.prune_behind();
    }

    Ok(ReplayForensicSummary {
        run_id: bundle.run_id.clone(),
        seed: bundle.seed,
        total_ticks: bundle.total_ticks,
        fatal_incidents,
        near_miss_incidents,
        attribution_counts,
        clearance_quantiles: compute_quantiles(clearances),
        windows,
    })
}
