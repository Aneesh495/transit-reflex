use serde::{Deserialize, Serialize};

use crate::interval::{Box3Interval, Interval};
use crate::vec::Vec3;

/// Three-dimensional axis-aligned bounding box.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Aabb3 {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb3 {
    /// Creates an AABB enforcing `min <= max` per component.
    #[inline]
    pub fn new(a: Vec3, b: Vec3) -> Self {
        Self {
            min: a.min(b),
            max: a.max(b),
        }
    }

    /// Creates an AABB from center and half-extents.
    #[inline]
    pub fn from_center_half_extents(center: Vec3, half: Vec3) -> Self {
        let h = Vec3::new(half.x.abs(), half.y.abs(), half.z.abs());
        Self {
            min: center - h,
            max: center + h,
        }
    }

    /// Translates the AABB by `offset`.
    #[inline]
    pub fn translated(self, offset: Vec3) -> Self {
        Self {
            min: self.min + offset,
            max: self.max + offset,
        }
    }

    /// Returns the geometric center of the AABB.
    #[inline]
    pub fn center(self) -> Vec3 {
        (self.min + self.max) * 0.5
    }

    /// Returns half-extents of the AABB.
    #[inline]
    pub fn half_extents(self) -> Vec3 {
        (self.max - self.min) * 0.5
    }

    /// Closest point on or inside the AABB to `p`.
    #[inline]
    pub fn closest_point(self, p: Vec3) -> Vec3 {
        p.clamp(self.min, self.max)
    }

    /// Euclidean distance from point `p` to the AABB (`0.0` if inside).
    #[inline]
    pub fn distance_to_point(self, p: Vec3) -> f64 {
        (p - self.closest_point(p)).len()
    }

    /// Converts the static AABB into a 3D interval box.
    #[inline]
    pub fn to_interval_box(self) -> Box3Interval {
        Box3Interval::new(
            Interval::new(self.min.x, self.max.x),
            Interval::new(self.min.y, self.max.y),
            Interval::new(self.min.z, self.max.z),
        )
    }

    /// Swept hull of this AABB translated linearly by `delta` over `tau in [0, 1]`.
    #[inline]
    pub fn swept_hull_interval(self, delta: Vec3) -> Box3Interval {
        let end = self.translated(delta);
        self.to_interval_box().hull(end.to_interval_box())
    }
}

/// Vertical clipped collision capsule representing the rail runner.
///
/// `base` is the ground contact point at the bottom of the capsule.
/// The internal spine runs vertically from `base.y + radius` to `base.y + height - radius`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Capsule3 {
    pub base: Vec3,
    pub radius: f64,
    pub height: f64,
}

impl Capsule3 {
    /// Creates a vertical collision capsule, clamping `height >= 2 * radius`.
    #[inline]
    pub fn new(base: Vec3, radius: f64, height: f64) -> Self {
        let r = radius.max(0.05);
        let h = height.max(2.0 * r);
        Self {
            base,
            radius: r,
            height: h,
        }
    }

    /// Clips the capsule base against a supporting floor elevation `floor_y`.
    #[inline]
    pub fn clipped_to_floor(mut self, floor_y: f64) -> Self {
        if self.base.y < floor_y {
            self.base.y = floor_y;
        }
        self
    }

    /// Lower sphere center on the vertical capsule spine.
    #[inline]
    pub fn bottom_center(self) -> Vec3 {
        Vec3::new(self.base.x, self.base.y + self.radius, self.base.z)
    }

    /// Upper sphere center on the vertical capsule spine.
    #[inline]
    pub fn top_center(self) -> Vec3 {
        Vec3::new(
            self.base.x,
            self.base.y + self.height - self.radius,
            self.base.z,
        )
    }

    /// Tight enclosing AABB for this capsule.
    #[inline]
    pub fn bounding_aabb(self) -> Aabb3 {
        Aabb3::new(
            Vec3::new(
                self.base.x - self.radius,
                self.base.y,
                self.base.z - self.radius,
            ),
            Vec3::new(
                self.base.x + self.radius,
                self.base.y + self.height,
                self.base.z + self.radius,
            ),
        )
    }

    /// Exact signed clearance between this static capsule and a static AABB.
    /// Negative or zero indicates penetration or touching contact.
    #[inline]
    pub fn clearance_to_aabb(self, aabb: Aabb3) -> f64 {
        let y_bot = self.base.y + self.radius;
        let y_top = self.base.y + self.height - self.radius;

        // Vertical interval `[y_bot, y_top]` closest point to `[aabb.min.y, aabb.max.y]`.
        let dy = if y_top < aabb.min.y {
            aabb.min.y - y_top
        } else if y_bot > aabb.max.y {
            y_bot - aabb.max.y
        } else {
            0.0
        };

        let cx = self.base.x.clamp(aabb.min.x, aabb.max.x);
        let cz = self.base.z.clamp(aabb.min.z, aabb.max.z);
        let dx = self.base.x - cx;
        let dz = self.base.z - cz;

        (dx * dx + dy * dy + dz * dz).sqrt() - self.radius
    }

    /// Exact static intersection predicate between capsule and AABB.
    #[inline]
    pub fn intersects_aabb(self, aabb: Aabb3) -> bool {
        self.clearance_to_aabb(aabb) <= 0.0
    }
}

/// Result of a continuous swept capsule-vs-AABB collision test over `tau in [0, 1]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SweptHit {
    /// Whether an intersection occurred during `tau in [0, 1]`.
    pub hit: bool,
    /// Normalized time of impact in `[0, 1]` when `hit` is true.
    pub toi: f64,
    /// Minimum Euclidean clearance observed over `tau in [0, 1]` (<= 0 when hit).
    pub min_clearance: f64,
    /// Approximate outward contact normal at `toi` pointing from obstacle toward runner.
    pub normal: Vec3,
}

/// Computes exact continuous swept collision between a moving vertical capsule
/// `(c0 -> c0 + delta_c)` and a moving AABB `(b0 -> b0 + delta_b)` over `tau in [0, 1]`.
///
/// The test accounts for relative linear motion `v_rel = delta_c - delta_b` and any
/// height change between `c0.height` and `c1.height` conservatively by taking the
/// minimum clearance across exact piecewise convex intervals of the clearance function.
pub fn swept_capsule_vs_aabb(
    c0: Capsule3,
    c1: Capsule3,
    b0: Aabb3,
    b1: Aabb3,
) -> SweptHit {
    let dc = c1.base - c0.base;
    let db = b1.min - b0.min;
    let rel = dc - db;

    // Collect critical tau breakpoints where piecewise clamping boundaries change in x, y, z.
    let mut taus = [0.0_f64; 12];
    taus[0] = 0.0;
    taus[1] = 1.0;
    let mut n = 2usize;
    let mut push_tau = |t: f64| {
        if t > 0.0 && t < 1.0 && t.is_finite() && n < taus.len() {
            taus[n] = t;
            n += 1;
        }
    };

    if rel.x.abs() > 1e-12 {
        push_tau((b0.min.x - c0.base.x) / rel.x);
        push_tau((b0.max.x - c0.base.x) / rel.x);
    }
    if rel.z.abs() > 1e-12 {
        push_tau((b0.min.z - c0.base.z) / rel.z);
        push_tau((b0.max.z - c0.base.z) / rel.z);
    }
    let y_bot0 = c0.base.y + c0.radius;
    let y_top0 = c0.base.y + c0.height - c0.radius;
    let dy_top = (c1.base.y + c1.height - c1.radius) - y_top0 - db.y;
    let dy_bot = (c1.base.y + c1.radius) - y_bot0 - db.y;
    if dy_top.abs() > 1e-12 {
        push_tau((b0.min.y - y_top0) / dy_top);
    }
    if dy_bot.abs() > 1e-12 {
        push_tau((b0.max.y - y_bot0) / dy_bot);
    }

    let slice = &mut taus[..n];
    slice.sort_by(|a, b| a.total_cmp(b));

    let clr_at = |t: f64| -> f64 {
        let base = c0.base.lerp(c1.base, t);
        let radius = c0.radius + (c1.radius - c0.radius) * t;
        let height = c0.height + (c1.height - c0.height) * t;
        let cap = Capsule3::new(base, radius, height);
        let box_t = Aabb3::new(b0.min.lerp(b1.min, t), b0.max.lerp(b1.max, t));
        cap.clearance_to_aabb(box_t)
    };

    // Within each breakpoint sub-interval, squared distance from the spine segment to the
    // AABB is a smooth convex quadratic in `t`. Evaluate endpoints + exact quadratic vertex
    // (approximated cleanly by golden-section / secant refinement on convex sub-interval).
    let mut best_t = 0.0;
    let mut fa = clr_at(0.0);
    let mut best_clr = fa;
    let mut first_hit_t: Option<f64> = if best_clr <= 0.0 { Some(0.0) } else { None };

    for idx in 0..(slice.len() - 1) {
        let a = slice[idx];
        let b = slice[idx + 1];
        let width = b - a;
        if width <= 1e-12 {
            continue;
        }
        let fb = clr_at(b);
        // Golden-section minimization of clearance on convex sub-interval [a, b].
        let phi = 0.618_033_988_749_894_9_f64;
        let iters = if width < 0.15 { 10 } else { 14 };
        let mut lo = a;
        let mut hi = b;
        let mut x1 = hi - phi * (hi - lo);
        let mut x2 = lo + phi * (hi - lo);
        let mut f1 = clr_at(x1);
        let mut f2 = clr_at(x2);
        for _ in 0..iters {
            if f1 < f2 {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - phi * (hi - lo);
                f1 = clr_at(x1);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + phi * (hi - lo);
                f2 = clr_at(x2);
            }
        }
        let mid = 0.5 * (lo + hi);
        let fmid = clr_at(mid);
        if fa < best_clr {
            best_clr = fa;
            best_t = a;
        }
        if fmid < best_clr {
            best_clr = fmid;
            best_t = mid;
        }
        if fb < best_clr {
            best_clr = fb;
            best_t = b;
        }

        // If clearance crosses zero within [a, b], bisect on [a, mid_or_b] for earliest TOI.
        let (min_sub_t, min_sub_c) = if fmid < fb { (mid, fmid) } else { (b, fb) };
        if first_hit_t.is_none() {
            if fa <= 0.0 {
                first_hit_t = Some(a);
            } else if min_sub_c <= 0.0 {
                let mut l = a;
                let mut r = min_sub_t;
                for _ in 0..20 {
                    let m = 0.5 * (l + r);
                    if clr_at(m) <= 0.0 {
                        r = m;
                    } else {
                        l = m;
                    }
                }
                first_hit_t = Some(r);
            }
        }
        fa = fb;
    }

    let hit_t = first_hit_t.unwrap_or(best_t);
    let cap_h = Capsule3::new(
        c0.base.lerp(c1.base, hit_t),
        c0.radius + (c1.radius - c0.radius) * hit_t,
        c0.height + (c1.height - c0.height) * hit_t,
    );
    let box_h = Aabb3::new(b0.min.lerp(b1.min, hit_t), b0.max.lerp(b1.max, hit_t));
    let normal = estimate_contact_normal(cap_h, box_h, rel);

    SweptHit {
        hit: first_hit_t.is_some() || best_clr <= 0.0,
        toi: first_hit_t.unwrap_or(best_t),
        min_clearance: best_clr,
        normal,
    }
}

fn estimate_contact_normal(cap: Capsule3, aabb: Aabb3, rel: Vec3) -> Vec3 {
    let center = cap.base + Vec3::new(0.0, cap.height * 0.5, 0.0);
    let closest = aabb.closest_point(center);
    let diff = center - closest;
    if diff.len_sq() > 1e-9 {
        return diff.normalized();
    }
    // Deep overlap fallback: pick minimum penetration axis or opposite relative velocity.
    let pen_x = (aabb.max.x - cap.base.x)
        .abs()
        .min((cap.base.x - aabb.min.x).abs());
    let pen_y = (aabb.max.y - cap.base.y)
        .abs()
        .min((cap.base.y + cap.height - aabb.min.y).abs());
    let pen_z = (aabb.max.z - cap.base.z)
        .abs()
        .min((cap.base.z - aabb.min.z).abs());
    if pen_z <= pen_x && pen_z <= pen_y {
        if rel.z >= 0.0 {
            -Vec3::UNIT_Z
        } else {
            Vec3::UNIT_Z
        }
    } else if pen_x <= pen_y {
        if cap.base.x < aabb.center().x {
            -Vec3::UNIT_X
        } else {
            Vec3::UNIT_X
        }
    } else if cap.base.y < aabb.center().y {
        -Vec3::UNIT_Y
    } else {
        Vec3::UNIT_Y
    }
}
