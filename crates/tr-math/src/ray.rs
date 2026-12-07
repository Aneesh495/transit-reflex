use serde::{Deserialize, Serialize};

use crate::geometry::Aabb3;
use crate::vec::Vec3;

/// Three-dimensional ray `origin + t * dir` with `t >= 0`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Ray3 {
    pub origin: Vec3,
    pub dir: Vec3,
}

impl Ray3 {
    /// Creates a normalized ray from `origin` toward `target`.
    pub fn from_to(origin: Vec3, target: Vec3) -> Self {
        Self {
            origin,
            dir: (target - origin).normalized(),
        }
    }

    /// Slab ray-vs-AABB intersection returning `(t_near, t_far)` if intersected in front of origin.
    pub fn intersect_aabb(self, aabb: Aabb3, max_dist: f64) -> Option<(f64, f64)> {
        let mut tmin = 0.0_f64;
        let mut tmax = max_dist;

        let axes = [
            (self.origin.x, self.dir.x, aabb.min.x, aabb.max.x),
            (self.origin.y, self.dir.y, aabb.min.y, aabb.max.y),
            (self.origin.z, self.dir.z, aabb.min.z, aabb.max.z),
        ];

        for (o, d, bmin, bmax) in axes {
            if d.abs() < 1e-12 {
                if o < bmin || o > bmax {
                    return None;
                }
            } else {
                let inv_d = 1.0 / d;
                let mut t1 = (bmin - o) * inv_d;
                let mut t2 = (bmax - o) * inv_d;
                if t1 > t2 {
                    std::mem::swap(&mut t1, &mut t2);
                }
                tmin = tmin.max(t1);
                tmax = tmax.min(t2);
                if tmin > tmax {
                    return None;
                }
            }
        }
        Some((tmin, tmax))
    }
}

/// Sensor visibility result for an obstacle or collectible.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OcclusionResult {
    /// Fraction of sample rays from sensor eye to target AABB that arrive unobstructed `[0.0, 1.0]`.
    pub visible_fraction: f64,
    /// True if `visible_fraction == 0.0` (completely hidden behind occluders).
    pub fully_occluded: bool,
    /// True if within sensor range and at least partially visible.
    pub detected: bool,
}

/// Camera / sensor eye specification for finite-horizon occlusion checks.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FrustumSensor {
    pub eye: Vec3,
    pub max_range: f64,
    pub min_visibility_threshold: f64,
}

impl FrustumSensor {
    /// Evaluates line-of-sight visibility of `target` against a list of `occluders`
    /// using a deterministic 5-point target sampling stencil (center + 4 upper/side corners).
    pub fn evaluate_visibility(self, target: Aabb3, occluders: &[Aabb3]) -> OcclusionResult {
        let c = target.center();
        if target.max.z < self.eye.z - 0.5 || (target.min.z - self.eye.z) > self.max_range {
            return OcclusionResult {
                visible_fraction: 0.0,
                fully_occluded: true,
                detected: false,
            };
        }

        // Five deterministic sample points spanning the target silhouette ahead/alongside eye.
        let face_z = (target.min.z + 0.05)
            .max(self.eye.z + 0.1)
            .min(target.max.z - 0.01);
        let center_z = c.z.max(self.eye.z + 0.1).min(target.max.z);
        let samples = [
            Vec3::new(c.x, c.y, center_z),
            Vec3::new(target.min.x + 0.12, target.max.y - 0.12, face_z),
            Vec3::new(target.max.x - 0.12, target.max.y - 0.12, face_z),
            Vec3::new(target.min.x + 0.12, target.min.y + 0.15, face_z),
            Vec3::new(target.max.x - 0.12, target.min.y + 0.15, face_z),
        ];

        let mut unoccluded = 0usize;
        for &pt in &samples {
            let ray = Ray3::from_to(self.eye, pt);
            let target_dist = (pt - self.eye).len();
            let mut blocked = false;
            for &occ in occluders {
                if let Some((t_near, _)) = ray.intersect_aabb(occ, target_dist - 1e-4) {
                    if t_near > 1e-4 && t_near < target_dist - 1e-4 {
                        blocked = true;
                        break;
                    }
                }
            }
            if !blocked {
                unoccluded += 1;
            }
        }

        let frac = (unoccluded as f64) / (samples.len() as f64);
        OcclusionResult {
            visible_fraction: frac,
            fully_occluded: unoccluded == 0,
            detected: frac >= self.min_visibility_threshold,
        }
    }
}
