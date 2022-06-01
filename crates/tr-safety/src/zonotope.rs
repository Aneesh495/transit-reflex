use serde::{Deserialize, Serialize};
use tr_math::{Aabb3, Box3Interval, Interval, Vec3};

/// 3D Affine Zonotope `Z = c + sum_{i} g_i * eps_i` for `eps_i in [-1, 1]`.
/// Preserves linear state-transition correlations tighter than axis-aligned intervals.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Zonotope3 {
    pub center: Vec3,
    pub generators: Vec<Vec3>,
}

impl Zonotope3 {
    pub fn from_center_radius(center: Vec3, half_extents: Vec3) -> Self {
        Self {
            center,
            generators: vec![
                Vec3::new(half_extents.x.abs(), 0.0, 0.0),
                Vec3::new(0.0, half_extents.y.abs(), 0.0),
                Vec3::new(0.0, 0.0, half_extents.z.abs()),
            ],
        }
    }

    pub fn from_box_interval(b: Box3Interval) -> Self {
        let center = Vec3::new(
            0.5 * (b.x.min + b.x.max),
            0.5 * (b.y.min + b.y.max),
            0.5 * (b.z.min + b.z.max),
        );
        let rad = Vec3::new(
            0.5 * (b.x.max - b.x.min),
            0.5 * (b.y.max - b.y.min),
            0.5 * (b.z.max - b.z.min),
        );
        Self::from_center_radius(center, rad)
    }

    /// Computes exact interval bounding box hull `Box3Interval` enclosing this zonotope.
    pub fn to_box_interval(&self) -> Box3Interval {
        let mut rx = 0.0_f64;
        let mut ry = 0.0_f64;
        let mut rz = 0.0_f64;
        for g in &self.generators {
            rx += g.x.abs();
            ry += g.y.abs();
            rz += g.z.abs();
        }
        Box3Interval {
            x: Interval::new(self.center.x - rx, self.center.x + rx),
            y: Interval::new(self.center.y - ry, self.center.y + ry),
            z: Interval::new(self.center.z - rz, self.center.z + rz),
        }
    }

    /// Minkowski sum `Z_a (+) Z_b` combining disturbance generators and summing centers.
    pub fn minkowski_sum(&self, other: &Self) -> Self {
        let mut gens = self.generators.clone();
        gens.extend_from_slice(&other.generators);
        Self {
            center: self.center + other.center,
            generators: gens,
        }
    }

    /// Applies an affine velocity-position integration map `p' = p + v * dt + w_noise`.
    pub fn propagate_linear(&self, vel_mean: Vec3, vel_uncertainty: Vec3, dt: f64) -> Self {
        let mut gens = Vec::with_capacity(self.generators.len() + 3);
        for &g in &self.generators {
            gens.push(g);
        }
        if vel_uncertainty.x.abs() > 0.0 {
            gens.push(Vec3::new(vel_uncertainty.x.abs() * dt, 0.0, 0.0));
        }
        if vel_uncertainty.y.abs() > 0.0 {
            gens.push(Vec3::new(0.0, vel_uncertainty.y.abs() * dt, 0.0));
        }
        if vel_uncertainty.z.abs() > 0.0 {
            gens.push(Vec3::new(0.0, 0.0, vel_uncertainty.z.abs() * dt));
        }
        let mut out = Self {
            center: self.center + vel_mean * dt,
            generators: gens,
        };
        out.reduce_generators(12);
        out
    }

    /// Order reduction collapsing smallest generators into an exact diagonal axis-aligned box generator.
    pub fn reduce_generators(&mut self, max_gens: usize) {
        if self.generators.len() <= max_gens {
            return;
        }
        self.generators
            .sort_by(|a, b| b.len_sq().total_cmp(&a.len_sq()));
        let mut tail = Vec3::ZERO;
        for g in self.generators.drain(max_gens..) {
            tail.x += g.x.abs();
            tail.y += g.y.abs();
            tail.z += g.z.abs();
        }
        self.generators.push(Vec3::new(tail.x, 0.0, 0.0));
        self.generators.push(Vec3::new(0.0, tail.y, 0.0));
        self.generators.push(Vec3::new(0.0, 0.0, tail.z));
    }

    /// Signed hyperplane separating distance against an axis-aligned obstacle AABB.
    /// Positive output guarantees zero overlap across all points inside this zonotope.
    pub fn separation_from_aabb(&self, aabb: Aabb3) -> f64 {
        let bx = self.to_box_interval();
        let dx = (aabb.min.x - bx.x.max).max(bx.x.min - aabb.max.x).max(0.0);
        let dy = (aabb.min.y - bx.y.max).max(bx.y.min - aabb.max.y).max(0.0);
        let dz = (aabb.min.z - bx.z.max).max(bx.z.min - aabb.max.z).max(0.0);
        if dx > 0.0 || dy > 0.0 || dz > 0.0 {
            (dx * dx + dy * dy + dz * dz).sqrt()
        } else {
            let pen_x = (aabb.max.x - bx.x.min).min(bx.x.max - aabb.min.x);
            let pen_y = (aabb.max.y - bx.y.min).min(bx.y.max - aabb.min.y);
            let pen_z = (aabb.max.z - bx.z.min).min(bx.z.max - aabb.min.z);
            -pen_x.min(pen_y).min(pen_z).max(0.0)
        }
    }

    /// Checks whether every point inside `self` avoids `aabb` inflated by `capsule_r`.
    pub fn strictly_clears_aabb(&self, aabb: Aabb3, capsule_r: f64, player_height: f64) -> bool {
        let bx = self.to_box_interval();
        let cap_hull = Aabb3::new(
            Vec3::new(bx.x.min - capsule_r, bx.y.min, bx.z.min - capsule_r),
            Vec3::new(bx.x.max + capsule_r, bx.y.max + player_height, bx.z.max + capsule_r),
        );
        cap_hull.max.x < aabb.min.x
            || cap_hull.min.x > aabb.max.x
            || cap_hull.max.y < aabb.min.y
            || cap_hull.min.y > aabb.max.y
            || cap_hull.max.z < aabb.min.z
            || cap_hull.min.z > aabb.max.z
    }
}
