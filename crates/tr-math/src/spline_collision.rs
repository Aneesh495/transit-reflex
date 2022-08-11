use serde::{Deserialize, Serialize};

use crate::bspline_path::{CorridorSpline, FrenetFrame};
use crate::geometry::Aabb3;
use crate::vec::Vec3;

/// Frenet-coordinate corridor bounding envelope along a smooth horizontal/vertical spline.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FrenetCorridorEnvelope {
    pub s_min: f64,
    pub s_max: f64,
    pub lateral_half_width_m: f64,
    pub min_ceiling_m: f64,
    pub max_bank_rad: f64,
}

/// Result of projecting a 3D trajectory step or world box into curved corridor coordinates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FrenetClearanceSample {
    pub s_m: f64,
    pub lateral_offset_m: f64,
    pub elevation_m: f64,
    pub boundary_margin_m: f64,
    pub ceiling_margin_m: f64,
    pub inside_envelope: bool,
}

impl FrenetCorridorEnvelope {
    /// Evaluates whether a world-space point `p` remains strictly inside the curved rail tunnel.
    pub fn evaluate_point(
        &self,
        spline: &CorridorSpline,
        p: Vec3,
        capsule_height_m: f64,
        capsule_radius_m: f64,
    ) -> FrenetClearanceSample {
        let mut best_s = self.s_min;
        let mut best_dist_sq = f64::INFINITY;
        let mut best_frame = spline.frenet_at_distance(self.s_min);

        let steps = 24usize;
        let span = (self.s_max - self.s_min).max(1.0);
        for i in 0..=steps {
            let s = self.s_min + span * ((i as f64) / (steps as f64));
            let fr = spline.frenet_at_distance(s);
            let d = p - fr.pos;
            let dist_sq = d.dot(d);
            if dist_sq < best_dist_sq {
                best_dist_sq = dist_sq;
                best_s = s;
                best_frame = fr;
            }
        }

        // Local two-round Newton-like refinement along tangent direction.
        for _ in 0..3 {
            let delta = p - best_frame.pos;
            let proj = delta.dot(best_frame.tangent);
            best_s = (best_s + proj).clamp(self.s_min, self.s_max);
            best_frame = spline.frenet_at_distance(best_s);
        }

        let rel = p - best_frame.pos;
        let lateral_offset_m = rel.dot(best_frame.normal);
        let elevation_m = rel.dot(best_frame.binormal);
        let boundary_margin_m =
            self.lateral_half_width_m - (lateral_offset_m.abs() + capsule_radius_m);
        let ceiling_margin_m = self.min_ceiling_m - (elevation_m + capsule_height_m);
        let s_ok = best_s >= self.s_min && best_s <= self.s_max;
        let inside_envelope = s_ok && boundary_margin_m >= 0.0 && ceiling_margin_m >= 0.0;

        FrenetClearanceSample {
            s_m: best_s,
            lateral_offset_m,
            elevation_m,
            boundary_margin_m,
            ceiling_margin_m,
            inside_envelope,
        }
    }
}

/// Computes minimum Frenet-projected radial + vertical clearance between a moving capsule sweep
/// `(p0 -> p1)` and an axis-aligned box translated along `spline`.
pub fn compute_curved_swept_clearance(
    spline: &CorridorSpline,
    envelope: &FrenetCorridorEnvelope,
    p0: Vec3,
    p1: Vec3,
    radius_m: f64,
    height_m: f64,
    hazard: &Aabb3,
    samples: usize,
) -> (f64, bool, Vec<FrenetClearanceSample>) {
    let n = samples.max(2);
    let mut trace = Vec::with_capacity(n);
    let mut min_clearance = f64::INFINITY;
    let mut any_violation = false;

    for i in 0..n {
        let alpha = (i as f64) / ((n - 1) as f64);
        let pos = p0.lerp(p1, alpha);
        let env_sample = envelope.evaluate_point(spline, pos, height_m, radius_m);
        if !env_sample.inside_envelope {
            any_violation = true;
        }

        // Exact point-to-AABB separation in world space for the capsule column `[y, y + height]`.
        let dx = if pos.x < hazard.min.x {
            hazard.min.x - pos.x
        } else if pos.x > hazard.max.x {
            pos.x - hazard.max.x
        } else {
            0.0
        };
        let dz = if pos.z < hazard.min.z {
            hazard.min.z - pos.z
        } else if pos.z > hazard.max.z {
            pos.z - hazard.max.z
        } else {
            0.0
        };
        let cap_y0 = pos.y;
        let cap_y1 = pos.y + height_m;
        let dy = if cap_y1 < hazard.min.y {
            hazard.min.y - cap_y1
        } else if cap_y0 > hazard.max.y {
            cap_y0 - hazard.max.y
        } else {
            0.0
        };
        let surface_dist = (dx * dx + dy * dy + dz * dz).sqrt() - radius_m;
        if surface_dist < min_clearance {
            min_clearance = surface_dist;
        }
        if surface_dist <= 0.0 {
            any_violation = true;
        }
        trace.push(env_sample);
    }

    (min_clearance, any_violation, trace)
}

/// Evaluates peak banking tilt along a discretized corridor curve.
pub fn max_corridor_curvature_rad(spline: &CorridorSpline, s_start: f64, s_end: f64, steps: usize) -> f64 {
    let n = steps.max(2);
    let ds = (s_end - s_start).max(1e-3) / (n as f64);
    let mut max_turn = 0.0f64;
    let mut prev: Option<FrenetFrame> = None;

    for i in 0..=n {
        let fr = spline.frenet_at_distance(s_start + ds * (i as f64));
        if let Some(p) = prev {
            let dot = p.tangent.dot(fr.tangent).clamp(-1.0, 1.0);
            let angle = dot.acos();
            if angle > max_turn {
                max_turn = angle;
            }
        }
        prev = Some(fr);
    }
    max_turn
}
