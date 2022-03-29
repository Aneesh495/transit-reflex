use serde::{Deserialize, Serialize};

use crate::geometry::Capsule3;
use crate::interval::Interval;
use crate::vec::{Mat4, Vec3};

/// Six frustum half-space planes `(nx, ny, nz, d)` extracted from a view-projection matrix.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FrustumPlanes {
    pub planes: [[f64; 4]; 6],
}

impl FrustumPlanes {
    /// Extracts normalized Gribb-Hartmann frustum planes from a column-major view-projection matrix.
    pub fn from_view_proj(vp: Mat4) -> Self {
        let m = vp.m;
        let row = |r: usize| [m[r], m[4 + r], m[8 + r], m[12 + r]];
        let r0 = row(0);
        let r1 = row(1);
        let r2 = row(2);
        let r3 = row(3);

        let raw = [
            [r3[0] + r0[0], r3[1] + r0[1], r3[2] + r0[2], r3[3] + r0[3]], // Left
            [r3[0] - r0[0], r3[1] - r0[1], r3[2] - r0[2], r3[3] - r0[3]], // Right
            [r3[0] + r1[0], r3[1] + r1[1], r3[2] + r1[2], r3[3] + r1[3]], // Bottom
            [r3[0] - r1[0], r3[1] - r1[1], r3[2] - r1[2], r3[3] - r1[3]], // Top
            [r3[0] + r2[0], r3[1] + r2[1], r3[2] + r2[2], r3[3] + r2[3]], // Near
            [r3[0] - r2[0], r3[1] - r2[1], r3[2] - r2[2], r3[3] - r2[3]], // Far
        ];

        let mut planes = [[0.0_f64; 4]; 6];
        for (i, p) in raw.iter().enumerate() {
            let len = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1e-12);
            planes[i] = [p[0] / len, p[1] / len, p[2] / len, p[3] / len];
        }
        Self { planes }
    }

    /// Conservative AABB visibility test against all six frustum planes.
    pub fn intersects_aabb(&self, min: Vec3, max: Vec3) -> bool {
        for &[nx, ny, nz, d] in &self.planes {
            let px = if nx >= 0.0 { max.x } else { min.x };
            let py = if ny >= 0.0 { max.y } else { min.y };
            let pz = if nz >= 0.0 { max.z } else { min.z };
            if nx * px + ny * py + nz * pz + d < 0.0 {
                return false;
            }
        }
        true
    }
}

/// Evaluates conservative interval enclosure for the cosine-eased lane switch curve
/// `f(s) = 0.5 - 0.5 * cos(pi * s)` over `s in [s_interval.min, s_interval.max]`.
pub fn cosine_ease_interval(s: Interval) -> Interval {
    let clamped = s.clamp_bounds(0.0, 1.0);
    let eval = |u: f64| 0.5 - 0.5 * (std::f64::consts::PI * u).cos();
    let v0 = eval(clamped.min);
    let v1 = eval(clamped.max);
    // `f(u)` is monotonically non-decreasing on `[0, 1]`.
    Interval::new(v0, v1).inflate(1e-11)
}

/// Exact distance between two vertical capsules at a static instant.
pub fn capsule_vs_capsule_clearance(a: Capsule3, b: Capsule3) -> f64 {
    let ay0 = a.base.y + a.radius;
    let ay1 = a.base.y + a.height - a.radius;
    let by0 = b.base.y + b.radius;
    let by1 = b.base.y + b.height - b.radius;

    let dy = if ay1 < by0 {
        by0 - ay1
    } else if by1 < ay0 {
        ay0 - by1
    } else {
        0.0
    };
    let dx = a.base.x - b.base.x;
    let dz = a.base.z - b.base.z;
    (dx * dx + dy * dy + dz * dz).sqrt() - (a.radius + b.radius)
}

/// Swept vertical-capsule vs vertical-capsule test over `tau in [0, 1]` using 16-sample
/// convex refinement, returning `(hit, toi, min_clearance)`.
pub fn swept_capsule_vs_capsule(
    a0: Capsule3,
    a1: Capsule3,
    b0: Capsule3,
    b1: Capsule3,
) -> (bool, f64, f64) {
    let eval = |t: f64| -> f64 {
        let ca = Capsule3::new(
            a0.base.lerp(a1.base, t),
            a0.radius + (a1.radius - a0.radius) * t,
            a0.height + (a1.height - a0.height) * t,
        );
        let cb = Capsule3::new(
            b0.base.lerp(b1.base, t),
            b0.radius + (b1.radius - b0.radius) * t,
            b0.height + (b1.height - b0.height) * t,
        );
        capsule_vs_capsule_clearance(ca, cb)
    };

    let mut best_t = 0.0;
    let mut best_c = eval(0.0);
    let mut first_hit: Option<f64> = if best_c <= 0.0 { Some(0.0) } else { None };
    let steps = 16usize;
    for i in 1..=steps {
        let t = (i as f64) / (steps as f64);
        let c = eval(t);
        if c < best_c {
            best_c = c;
            best_t = t;
        }
        if first_hit.is_none() && c <= 0.0 {
            let mut lo = ((i - 1) as f64) / (steps as f64);
            let mut hi = t;
            for _ in 0..20 {
                let mid = 0.5 * (lo + hi);
                if eval(mid) <= 0.0 {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            first_hit = Some(hi);
        }
    }
    (first_hit.is_some() || best_c <= 0.0, first_hit.unwrap_or(best_t), best_c)
}

/// Deterministic spatial hash cell index for broad-phase Z-band queries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct LongitudinalBucket(pub i64);

impl LongitudinalBucket {
    /// Maps coordinate `z` into a bucket of width `bucket_m`.
    #[inline]
    pub fn from_z(z: f64, bucket_m: f64) -> Self {
        Self((z / bucket_m.max(0.5)).floor() as i64)
    }

    /// Inclusive bucket span covering `[z_min, z_max]`.
    pub fn range_for_span(z_min: f64, z_max: f64, bucket_m: f64) -> (i64, i64) {
        let a = Self::from_z(z_min, bucket_m).0;
        let b = Self::from_z(z_max, bucket_m).0;
        (a.min(b), a.max(b))
    }
}
