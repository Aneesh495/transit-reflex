use serde::{Deserialize, Serialize};

use crate::geometry::Aabb3;
use crate::vec::{Mat4, Vec3};

/// Unit quaternion `(w, x, y, z)` representing smooth SO(3) spatial orientation.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Quat {
    pub const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    #[inline]
    pub fn from_axis_angle(axis: Vec3, angle_rad: f64) -> Self {
        let u = axis.normalized();
        let half = 0.5 * angle_rad;
        let s = half.sin();
        Self {
            w: half.cos(),
            x: u.x * s,
            y: u.y * s,
            z: u.z * s,
        }
        .normalized()
    }

    pub fn from_euler_yxz(yaw: f64, pitch: f64, roll: f64) -> Self {
        let qy = Self::from_axis_angle(Vec3::UNIT_Y, yaw);
        let qx = Self::from_axis_angle(Vec3::UNIT_X, pitch);
        let qz = Self::from_axis_angle(Vec3::UNIT_Z, roll);
        qy.mul(qx).mul(qz).normalized()
    }

    #[inline]
    pub fn norm_sq(self) -> f64 {
        self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z
    }

    #[inline]
    pub fn normalized(self) -> Self {
        let n = self.norm_sq().sqrt();
        if n <= 1e-12 {
            Self::IDENTITY
        } else {
            let inv = 1.0 / n;
            Self {
                w: self.w * inv,
                x: self.x * inv,
                y: self.y * inv,
                z: self.z * inv,
            }
        }
    }

    #[inline]
    pub fn conjugate(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    #[inline]
    pub fn mul(self, rhs: Self) -> Self {
        Self {
            w: self.w * rhs.w - self.x * rhs.x - self.y * rhs.y - self.z * rhs.z,
            x: self.w * rhs.x + self.x * rhs.w + self.y * rhs.z - self.z * rhs.y,
            y: self.w * rhs.y - self.x * rhs.z + self.y * rhs.w + self.z * rhs.x,
            z: self.w * rhs.z + self.x * rhs.y - self.y * rhs.x + self.z * rhs.w,
        }
    }

    #[inline]
    pub fn rotate_vec(self, v: Vec3) -> Vec3 {
        let qv = Self {
            w: 0.0,
            x: v.x,
            y: v.y,
            z: v.z,
        };
        let res = self.mul(qv).mul(self.conjugate());
        Vec3::new(res.x, res.y, res.z)
    }

    pub fn dot(self, other: Self) -> f64 {
        self.w * other.w + self.x * other.x + self.y * other.y + self.z * other.z
    }

    /// Shortest-arc spherical linear interpolation (`t in [0, 1]`).
    pub fn slerp(self, mut other: Self, t: f64) -> Self {
        let u = t.clamp(0.0, 1.0);
        let mut d = self.dot(other);
        if d < 0.0 {
            other = Self {
                w: -other.w,
                x: -other.x,
                y: -other.y,
                z: -other.z,
            };
            d = -d;
        }
        if d > 0.9995 {
            return Self {
                w: self.w + u * (other.w - self.w),
                x: self.x + u * (other.x - self.x),
                y: self.y + u * (other.y - self.y),
                z: self.z + u * (other.z - self.z),
            }
            .normalized();
        }
        let theta0 = d.clamp(-1.0, 1.0).acos();
        let theta = theta0 * u;
        let sin_theta = theta.sin();
        let sin_theta0 = theta0.sin();
        let s0 = theta.cos() - d * sin_theta / sin_theta0;
        let s1 = sin_theta / sin_theta0;
        Self {
            w: s0 * self.w + s1 * other.w,
            x: s0 * self.x + s1 * other.x,
            y: s0 * self.y + s1 * other.y,
            z: s0 * self.z + s1 * other.z,
        }
        .normalized()
    }

    /// Converts unit quaternion into column-major `Mat4` rotation matrix.
    pub fn to_mat4(self) -> Mat4 {
        let q = self.normalized();
        let xx = q.x * q.x;
        let yy = q.y * q.y;
        let zz = q.z * q.z;
        let xy = q.x * q.y;
        let xz = q.x * q.z;
        let yz = q.y * q.z;
        let wx = q.w * q.x;
        let wy = q.w * q.y;
        let wz = q.w * q.z;

        Mat4 {
            m: [
                1.0 - 2.0 * (yy + zz), 2.0 * (xy + wz), 2.0 * (xz - wy), 0.0,
                2.0 * (xy - wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz + wx), 0.0,
                2.0 * (xz + wy), 2.0 * (yz - wx), 1.0 - 2.0 * (xx + yy), 0.0,
                0.0, 0.0, 0.0, 1.0,
            ],
        }
    }

    /// Computes conservative world-space AABB enclosing a rotated local box `[center +/- half_ext]`.
    pub fn rotated_aabb(self, center: Vec3, half_ext: Vec3) -> Aabb3 {
        let abs_v = |v: Vec3| Vec3::new(v.x.abs(), v.y.abs(), v.z.abs());
        let ax = abs_v(self.rotate_vec(Vec3::new(half_ext.x, 0.0, 0.0)));
        let ay = abs_v(self.rotate_vec(Vec3::new(0.0, half_ext.y, 0.0)));
        let az = abs_v(self.rotate_vec(Vec3::new(0.0, 0.0, half_ext.z)));
        let extent = Vec3::new(ax.x + ay.x + az.x, ax.y + ay.y + az.y, ax.z + ay.z + az.z);
        Aabb3::from_center_half_extents(center, extent)
    }
}
