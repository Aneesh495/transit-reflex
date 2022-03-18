use serde::{Deserialize, Serialize};

/// Sound outward rounding epsilon used to preserve conservative interval enclosure.
const OUTWARD_EPS: f64 = 1e-11;

/// Closed real interval `[min, max]` with conservative outward-rounded arithmetic.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Interval {
    pub min: f64,
    pub max: f64,
}

impl Interval {
    /// Creates an interval `[min, max]`, enforcing `min <= max`.
    #[inline]
    pub fn new(a: f64, b: f64) -> Self {
        if a <= b {
            Self { min: a, max: b }
        } else {
            Self { min: b, max: a }
        }
    }

    /// Degenerate point interval `[v, v]`.
    #[inline]
    pub const fn point(v: f64) -> Self {
        Self { min: v, max: v }
    }

    /// Interval from center and non-negative radius.
    #[inline]
    pub fn from_center_radius(center: f64, radius: f64) -> Self {
        let r = radius.abs();
        Self {
            min: center - r,
            max: center + r,
        }
    }

    /// Interval width (`max - min`).
    #[inline]
    pub fn width(self) -> f64 {
        (self.max - self.min).max(0.0)
    }

    /// Midpoint of the interval.
    #[inline]
    pub fn midpoint(self) -> f64 {
        0.5 * (self.min + self.max)
    }

    /// Half-width (radius) around midpoint.
    #[inline]
    pub fn radius(self) -> f64 {
        0.5 * self.width()
    }

    /// Expands the interval symmetrically by `margin` (if positive).
    #[inline]
    pub fn inflate(self, margin: f64) -> Self {
        let m = margin.max(0.0);
        Self {
            min: self.min - m,
            max: self.max + m,
        }
    }

    /// Returns true if `value` is inside `[min, max]`.
    #[inline]
    pub fn contains(self, value: f64) -> bool {
        value >= self.min && value <= self.max
    }

    /// Returns true if `self` encloses `other` completely.
    #[inline]
    pub fn encloses(self, other: Self) -> bool {
        self.min <= other.min && self.max >= other.max
    }

    /// Returns true if `self` and `other` share at least one point.
    #[inline]
    pub fn overlaps(self, other: Self) -> bool {
        self.min <= other.max && other.min <= self.max
    }

    /// Minimum gap distance between two intervals (`0.0` if overlapping).
    #[inline]
    pub fn separation(self, other: Self) -> f64 {
        if self.max < other.min {
            other.min - self.max
        } else if other.max < self.min {
            self.min - other.max
        } else {
            0.0
        }
    }

    /// Smallest interval enclosing both `self` and `other`.
    #[inline]
    pub fn hull(self, other: Self) -> Self {
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }

    /// Intersection of two intervals, or `None` if disjoint.
    #[inline]
    pub fn intersect(self, other: Self) -> Option<Self> {
        let lo = self.min.max(other.min);
        let hi = self.max.min(other.max);
        if lo <= hi {
            Some(Self { min: lo, max: hi })
        } else {
            None
        }
    }

    /// Conservative interval addition with outward rounding margin.
    #[inline]
    pub fn add(self, rhs: Self) -> Self {
        Self {
            min: (self.min + rhs.min) - OUTWARD_EPS,
            max: (self.max + rhs.max) + OUTWARD_EPS,
        }
    }

    /// Conservative interval subtraction with outward rounding margin.
    #[inline]
    pub fn sub(self, rhs: Self) -> Self {
        Self {
            min: (self.min - rhs.max) - OUTWARD_EPS,
            max: (self.max - rhs.min) + OUTWARD_EPS,
        }
    }

    /// Conservative interval multiplication with outward rounding margin.
    #[inline]
    pub fn mul(self, rhs: Self) -> Self {
        let p1 = self.min * rhs.min;
        let p2 = self.min * rhs.max;
        let p3 = self.max * rhs.min;
        let p4 = self.max * rhs.max;
        Self {
            min: p1.min(p2).min(p3).min(p4) - OUTWARD_EPS,
            max: p1.max(p2).max(p3).max(p4) + OUTWARD_EPS,
        }
    }

    /// Scales interval by a scalar constant conservatively.
    #[inline]
    pub fn scale(self, s: f64) -> Self {
        self.mul(Self::point(s))
    }

    /// Clamps every point in the interval to `[lo, hi]`.
    #[inline]
    pub fn clamp_bounds(self, lo: f64, hi: f64) -> Self {
        Self::new(self.min.clamp(lo, hi), self.max.clamp(lo, hi))
    }
}

/// Three-dimensional axis-aligned interval box for abstract reachable tubes.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Box3Interval {
    pub x: Interval,
    pub y: Interval,
    pub z: Interval,
}

impl Box3Interval {
    /// Creates a 3D interval box.
    pub const fn new(x: Interval, y: Interval, z: Interval) -> Self {
        Self { x, y, z }
    }

    /// Creates a 3D interval box from a swept step `p0 -> p1` with radial padding.
    pub fn from_swept_capsule(
        min_x: f64,
        max_x: f64,
        min_y: f64,
        max_y: f64,
        min_z: f64,
        max_z: f64,
        radius: f64,
        height: f64,
    ) -> Self {
        Self {
            x: Interval::new(min_x - radius, max_x + radius),
            y: Interval::new(min_y, max_y + height),
            z: Interval::new(min_z - radius, max_z + radius),
        }
    }

    /// Checks whether two 3D interval boxes intersect.
    #[inline]
    pub fn overlaps(self, other: Self) -> bool {
        self.x.overlaps(other.x) && self.y.overlaps(other.y) && self.z.overlaps(other.z)
    }

    /// Returns the minimum axis-aligned separation distance between two 3D interval boxes.
    #[inline]
    pub fn separation(self, other: Self) -> f64 {
        let dx = self.x.separation(other.x);
        let dy = self.y.separation(other.y);
        let dz = self.z.separation(other.z);
        (dx * dx + dy * dy + dz * dz).sqrt()
    }

    /// Hull enclosing both boxes.
    #[inline]
    pub fn hull(self, other: Self) -> Self {
        Self {
            x: self.x.hull(other.x),
            y: self.y.hull(other.y),
            z: self.z.hull(other.z),
        }
    }

    /// Inflates all axes by `margin`.
    #[inline]
    pub fn inflate(self, margin: f64) -> Self {
        Self {
            x: self.x.inflate(margin),
            y: self.y.inflate(margin),
            z: self.z.inflate(margin),
        }
    }
}
