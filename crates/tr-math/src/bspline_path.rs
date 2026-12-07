use serde::{Deserialize, Serialize};

use crate::geometry::Aabb3;
use crate::vec::Vec3;

/// Frenet-Serret orthonormal triad along a parameterized 3D corridor spline.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FrenetFrame {
    pub pos: Vec3,
    pub tangent: Vec3,
    pub normal: Vec3,
    pub binormal: Vec3,
    pub curvature: f64,
}

/// Arc-length LUT entry mapping cumulative distance `s_m` to spline segment index & local parameter `u`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ArcLengthSample {
    pub distance_m: f64,
    pub seg_index: usize,
    pub local_u: f64,
    pub pos: Vec3,
}

/// Uniform Catmull-Rom / cubic B-spline 3D corridor path with arc-length lookup table.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CorridorSpline {
    pub control_points: Vec<Vec3>,
    pub arc_lut: Vec<ArcLengthSample>,
    pub total_length_m: f64,
}

impl CorridorSpline {
    /// Builds a corridor spline and uniform `steps_per_seg` arc-length table from control points.
    pub fn from_control_points(points: Vec<Vec3>, steps_per_seg: usize) -> Self {
        let mut pts = points;
        if pts.is_empty() {
            pts.push(Vec3::ZERO);
        }
        if pts.len() == 1 {
            pts.push(pts[0] + Vec3::new(0.0, 0.0, 10.0));
        }

        let num_segs = pts.len() - 1;
        let steps = steps_per_seg.max(4);
        let mut arc_lut = Vec::with_capacity(num_segs * steps + 1);
        let mut accum_len = 0.0_f64;
        let mut prev_pos = eval_catmull_segment(&pts, 0, 0.0);

        arc_lut.push(ArcLengthSample {
            distance_m: 0.0,
            seg_index: 0,
            local_u: 0.0,
            pos: prev_pos,
        });

        for seg in 0..num_segs {
            for k in 1..=steps {
                let u = (k as f64) / (steps as f64);
                let pos = eval_catmull_segment(&pts, seg, u);
                accum_len += (pos - prev_pos).len();
                arc_lut.push(ArcLengthSample {
                    distance_m: accum_len,
                    seg_index: seg,
                    local_u: u,
                    pos,
                });
                prev_pos = pos;
            }
        }

        Self {
            control_points: pts,
            arc_lut,
            total_length_m: accum_len,
        }
    }

    /// Evaluates position at arc length `s_m` clamped to `[0.0, total_length_m]`.
    pub fn sample_at_distance(&self, s_m: f64) -> Vec3 {
        if self.arc_lut.is_empty() {
            return Vec3::ZERO;
        }
        let target = s_m.clamp(0.0, self.total_length_m);
        let idx = self
            .arc_lut
            .partition_point(|row| row.distance_m < target)
            .min(self.arc_lut.len() - 1);
        if idx == 0 {
            return self.arc_lut[0].pos;
        }
        let a = self.arc_lut[idx - 1];
        let b = self.arc_lut[idx];
        let span = (b.distance_m - a.distance_m).max(1e-9);
        let t = ((target - a.distance_m) / span).clamp(0.0, 1.0);
        a.pos.lerp(b.pos, t)
    }

    /// Computes discrete Frenet triad and signed horizontal curvature at arc length `s_m`.
    pub fn frenet_at_distance(&self, s_m: f64) -> FrenetFrame {
        let eps = 0.15_f64;
        let p_prev = self.sample_at_distance((s_m - eps).max(0.0));
        let pos = self.sample_at_distance(s_m);
        let p_next = self.sample_at_distance((s_m + eps).min(self.total_length_m));

        let d1 = p_next - p_prev;
        let tangent = if d1.len_sq() > 1e-12 {
            d1.normalized()
        } else {
            Vec3::UNIT_Z
        };
        let d2 = p_next - pos * 2.0 + p_prev;
        let denom = ((d1.len() * 0.5).powi(2)).max(1e-8);
        let curvature = (d2.len() / denom).min(2.0);

        let up_ref = if tangent.y.abs() > 0.92 {
            Vec3::UNIT_X
        } else {
            Vec3::UNIT_Y
        };
        let normal = tangent.cross(up_ref).normalized();
        let binormal = normal.cross(tangent).normalized();

        FrenetFrame {
            pos,
            tangent,
            normal,
            binormal,
            curvature,
        }
    }

    /// Returns a conservative world AABB enclosing the swept corridor spline +/- lateral margin.
    pub fn bounding_hull(&self, half_width_m: f64, height_m: f64) -> Aabb3 {
        let mut min_v = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut max_v = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for row in &self.arc_lut {
            min_v.x = min_v.x.min(row.pos.x - half_width_m);
            min_v.y = min_v.y.min(row.pos.y);
            min_v.z = min_v.z.min(row.pos.z);
            max_v.x = max_v.x.max(row.pos.x + half_width_m);
            max_v.y = max_v.y.max(row.pos.y + height_m);
            max_v.z = max_v.z.max(row.pos.z);
        }
        Aabb3::new(min_v, max_v)
    }
}

fn eval_catmull_segment(pts: &[Vec3], seg: usize, u: f64) -> Vec3 {
    let n = pts.len();
    let p0 = if seg == 0 { pts[0] } else { pts[seg - 1] };
    let p1 = pts[seg];
    let p2 = pts[(seg + 1).min(n - 1)];
    let p3 = pts[(seg + 2).min(n - 1)];

    let u2 = u * u;
    let u3 = u2 * u;

    let term = |a: f64, b: f64, c: f64, d: f64| -> f64 {
        0.5 * ((2.0 * b)
            + (-a + c) * u
            + (2.0 * a - 5.0 * b + 4.0 * c - d) * u2
            + (-a + 3.0 * b - 3.0 * c + d) * u3)
    };

    Vec3::new(
        term(p0.x, p1.x, p2.x, p3.x),
        term(p0.y, p1.y, p2.y, p3.y),
        term(p0.z, p1.z, p2.z, p3.z),
    )
}
