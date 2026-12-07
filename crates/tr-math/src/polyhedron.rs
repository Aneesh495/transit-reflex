use serde::{Deserialize, Serialize};

use crate::interval::Interval;
use crate::vec::Vec3;

/// Deterministic Q32.32 fixed-point scalar used to cross-verify IEEE-754 floating-point
/// trajectory arithmetic against exact integer-scaled kinematics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
pub struct Fixed32_32(pub i64);

impl Fixed32_32 {
    pub const SHIFT: u32 = 32;
    pub const ONE: i64 = 1_i64 << 32;

    /// Converts an `f64` to Q32.32 fixed-point, saturating cleanly on extreme inputs.
    #[inline]
    pub fn from_f64(v: f64) -> Self {
        let scaled = (v * (Self::ONE as f64)).round();
        if scaled >= (i64::MAX as f64) {
            Self(i64::MAX)
        } else if scaled <= (i64::MIN as f64) {
            Self(i64::MIN)
        } else {
            Self(scaled as i64)
        }
    }

    /// Converts back to `f64`.
    #[inline]
    pub fn to_f64(self) -> f64 {
        (self.0 as f64) / (Self::ONE as f64)
    }

    #[inline]
    pub fn saturating_add(self, rhs: Self) -> Self {
        Self(self.0.saturating_add(rhs.0))
    }

    #[inline]
    pub fn saturating_sub(self, rhs: Self) -> Self {
        Self(self.0.saturating_sub(rhs.0))
    }

    #[inline]
    pub fn mul(self, rhs: Self) -> Self {
        let prod = (self.0 as i128) * (rhs.0 as i128);
        Self((prod >> Self::SHIFT) as i64)
    }
}

/// Three-dimensional fixed-point position/velocity vector for cross-platform parity audits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct FixedVec3 {
    pub x: Fixed32_32,
    pub y: Fixed32_32,
    pub z: Fixed32_32,
}

impl FixedVec3 {
    pub fn from_vec3(v: Vec3) -> Self {
        Self {
            x: Fixed32_32::from_f64(v.x),
            y: Fixed32_32::from_f64(v.y),
            z: Fixed32_32::from_f64(v.z),
        }
    }

    pub fn to_vec3(self) -> Vec3 {
        Vec3::new(self.x.to_f64(), self.y.to_f64(), self.z.to_f64())
    }

    pub fn add(self, rhs: Self) -> Self {
        Self {
            x: self.x.saturating_add(rhs.x),
            y: self.y.saturating_add(rhs.y),
            z: self.z.saturating_add(rhs.z),
        }
    }
}

/// Oriented 3D prism / ramp wedge representation for exact Separating Axis Theorem (SAT) checks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RampWedge3 {
    pub x_min: f64,
    pub x_max: f64,
    pub z_start: f64,
    pub z_end: f64,
    pub y_start: f64,
    pub y_end: f64,
}

impl RampWedge3 {
    /// Returns the 6 triangular/quad vertices of the ramp wedge.
    pub fn vertices(&self) -> [Vec3; 6] {
        [
            Vec3::new(self.x_min, self.y_start, self.z_start),
            Vec3::new(self.x_max, self.y_start, self.z_start),
            Vec3::new(self.x_min, self.y_start, self.z_end),
            Vec3::new(self.x_max, self.y_start, self.z_end),
            Vec3::new(self.x_min, self.y_end, self.z_end),
            Vec3::new(self.x_max, self.y_end, self.z_end),
        ]
    }

    /// Evaluates exact outward slope normal of the inclined ramp deck.
    pub fn slope_normal(&self) -> Vec3 {
        let dz = (self.z_end - self.z_start).max(1e-6);
        let dy = self.y_end - self.y_start;
        Vec3::new(0.0, dz, -dy).normalized()
    }

    /// Evaluates conservative vertical elevation interval over a longitudinal interval `z_span`.
    pub fn elevation_interval(&self, z_span: Interval) -> Option<Interval> {
        let ramp_z = Interval::new(self.z_start, self.z_end);
        let overlap = ramp_z.intersect(z_span)?;
        let len = (self.z_end - self.z_start).max(1e-6);
        let t0 = ((overlap.min - self.z_start) / len).clamp(0.0, 1.0);
        let t1 = ((overlap.max - self.z_start) / len).clamp(0.0, 1.0);
        let y0 = self.y_start + (self.y_end - self.y_start) * t0;
        let y1 = self.y_start + (self.y_end - self.y_start) * t1;
        Some(Interval::new(y0, y1).inflate(1e-9))
    }
}

/// Evaluates a cubic Hermite spline at `t in [0, 1]` between `(p0, m0)` and `(p1, m1)`.
pub fn cubic_hermite_vec3(p0: Vec3, m0: Vec3, p1: Vec3, m1: Vec3, t: f64) -> Vec3 {
    let s = t.clamp(0.0, 1.0);
    let s2 = s * s;
    let s3 = s2 * s;
    let h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
    let h10 = s3 - 2.0 * s2 + s;
    let h01 = -2.0 * s3 + 3.0 * s2;
    let h11 = s3 - s2;
    p0 * h00 + m0 * h10 + p1 * h01 + m1 * h11
}

/// Samples `n` evenly spaced points along a cubic Hermite arc.
pub fn sample_hermite_arc(p0: Vec3, m0: Vec3, p1: Vec3, m1: Vec3, n: usize) -> Vec<Vec3> {
    let count = n.max(2);
    (0..count)
        .map(|i| {
            let t = (i as f64) / ((count - 1) as f64);
            cubic_hermite_vec3(p0, m0, p1, m1, t)
        })
        .collect()
}
