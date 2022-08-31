use serde::{Deserialize, Serialize};
use tr_math::Vec3;
use tr_world::{Action, WorldConfig, WorldState};

use crate::cbf_certificate::{certify_discrete_cbf_trace, CbfSafetyCertificate};
use crate::polytope_reach::{verify_longitudinal_safe_polytopes, PolytopeTubeSlice};
use crate::zonotope::Zonotope3;

/// Single corridor segment tube joining spatial zonotope bounds with vertical polytope clearances.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChainedTubeSegment {
    pub segment_index: usize,
    pub z_start: f64,
    pub z_end: f64,
    pub zonotope_center: Vec3,
    pub zonotope_max_extent_m: f64,
    pub polytope_slice: PolytopeTubeSlice,
    pub min_separation_m: f64,
    pub step_certified: bool,
}

/// Complete end-to-end invariant tube bundle bridging continuous physics, polytope slices,
/// zonotopes, and discrete CBF steps across a multi-step schedule.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CorridorTubeBundle {
    pub seed: u64,
    pub segments: Vec<ChainedTubeSegment>,
    pub cbf_certificate: CbfSafetyCertificate,
    pub all_tubes_connected: bool,
    pub global_min_clearance_m: f64,
}

impl CorridorTubeBundle {
    /// Renders a Markdown summary table of corridor reachability tube slices.
    pub fn to_markdown(&self) -> String {
        let mut out = format!(
            "### Corridor Safe Tube Bundle (seed `{}`)\n\n- Connected: `{}` | Global Min Clearance: `{:.3} m` | CBF All Certified: `{}`\n\n| Segment | z Range (m) | Polytope Area | Zonotope Max Radius | Separation (m) |\n| ---: | --- | ---: | ---: | ---: |\n",
            self.seed,
            self.all_tubes_connected,
            self.global_min_clearance_m,
            self.cbf_certificate.all_steps_certified
        );
        for seg in &self.segments {
            out.push_str(&format!(
                "| {} | [{:.2}, {:.2}] | {:.3} | {:.3} | {:.3} |\n",
                seg.segment_index,
                seg.z_start,
                seg.z_end,
                seg.polytope_slice.area_m2,
                seg.zonotope_max_extent_m,
                seg.min_separation_m
            ));
        }
        out
    }
}

/// Composes a verified chain of spatial `Zonotope3` hulls, 2D `PolytopeTubeSlice` envelopes,
/// and discrete CBF certificates over `actions` starting from `world`.
pub fn compose_verified_tube_bundle(
    world: &WorldState,
    actions: &[Action],
    alpha_cbf: f64,
    config: &WorldConfig,
) -> CorridorTubeBundle {
    let dt = config.dt_secs;
    let total_steps = actions.len().max(1);
    let step_z = world.player.vel.z.max(config.v_fwd_min) * dt;
    let z0 = world.player.pos.z;
    let z1 = z0 + step_z * (total_steps as f64);

    let ceiling = world
        .obstacles
        .iter()
        .filter(|o| o.active && o.bounds.min.y > 0.9 && o.lane == world.player.target_lane)
        .map(|o| o.bounds.min.y)
        .fold(4.0f64, f64::min);

    let poly_slices = verify_longitudinal_safe_polytopes(z0, z1, total_steps, 0.0, ceiling, None);
    let cbf_cert = certify_discrete_cbf_trace(world, actions, alpha_cbf, 0.05, config);

    let mut segments = Vec::with_capacity(poly_slices.len());
    let mut zono = Zonotope3::from_center_radius(
        world.player.pos,
        Vec3::new(0.05, 0.05, 0.05),
    );
    let mut all_ok = cbf_cert.all_steps_certified;
    let mut global_min = f64::INFINITY;

    for (idx, slice) in poly_slices.iter().enumerate() {
        let act = actions.get(idx).copied().unwrap_or(Action::None);
        let lat_vel = match act {
            Action::LaneLeft => -2.5 / ((config.lane_switch_ticks as f64) * dt),
            Action::LaneRight => 2.5 / ((config.lane_switch_ticks as f64) * dt),
            _ => 0.0,
        };
        let vert_vel = match act {
            Action::Jump => 3.5,
            Action::Roll => -2.0,
            _ => 0.0,
        };
        let step_disp = Vec3::new(lat_vel * dt, vert_vel * dt, step_z);
        let inflation = Vec3::new(0.025, 0.02, 0.03);
        zono = zono.propagate_linear(step_disp, inflation, 0.0);

        let mut min_sep = 25.0f64;
        for obs in &world.obstacles {
            if !obs.active {
                continue;
            }
            let sep = zono.separation_from_aabb(obs.bounds);
            if sep < min_sep {
                min_sep = sep;
            }
        }
        if min_sep < global_min {
            global_min = min_sep;
        }
        let seg_ok = !slice.empty && min_sep >= -config.capsule_radius;
        if !seg_ok {
            all_ok = false;
        }

        let max_ext = zono
            .generators
            .iter()
            .map(|g| g.x.abs() + g.y.abs() + g.z.abs())
            .sum::<f64>();

        let seg_z0 = z0 + (idx as f64) * step_z;
        let seg_z1 = seg_z0 + step_z;
        segments.push(ChainedTubeSegment {
            segment_index: idx,
            z_start: seg_z0,
            z_end: seg_z1,
            zonotope_center: zono.center,
            zonotope_max_extent_m: max_ext,
            polytope_slice: slice.clone(),
            min_separation_m: min_sep,
            step_certified: seg_ok,
        });
    }

    CorridorTubeBundle {
        seed: world.seed,
        segments,
        cbf_certificate: cbf_cert,
        all_tubes_connected: all_ok,
        global_min_clearance_m: if global_min.is_finite() { global_min } else { 0.0 },
    }
}
