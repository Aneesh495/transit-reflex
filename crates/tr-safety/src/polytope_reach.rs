use serde::{Deserialize, Serialize};
use tr_math::Vec2;

/// Closed half-plane constraint `a * z + b * y <= c`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HalfPlane2D {
    pub a: f64,
    pub b: f64,
    pub c: f64,
}

impl HalfPlane2D {
    #[inline]
    pub fn contains(&self, p: Vec2) -> bool {
        self.a * p.x + self.b * p.y <= self.c + 1e-11
    }

    #[inline]
    pub fn eval(&self, p: Vec2) -> f64 {
        self.a * p.x + self.b * p.y - self.c
    }
}

/// Convex polygon in 2D `(z, y)` longitudinal-vertical state coordinates via V-representation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConvexPolygon2D {
    pub vertices: Vec<Vec2>,
}

impl ConvexPolygon2D {
    /// Creates an axis-aligned rectangle `[z_min, z_max] x [y_min, y_max]`.
    pub fn from_rect(z_min: f64, z_max: f64, y_min: f64, y_max: f64) -> Self {
        if z_min > z_max || y_min > y_max {
            return Self { vertices: Vec::new() };
        }
        Self {
            vertices: vec![
                Vec2::new(z_min, y_min),
                Vec2::new(z_max, y_min),
                Vec2::new(z_max, y_max),
                Vec2::new(z_min, y_max),
            ],
        }
    }

    pub fn is_empty(&self) -> bool {
        self.vertices.len() < 3
    }

    /// Clips `self` against `plane` (`a*z + b*y <= c`) via Sutherland-Hodgman polygon clipping.
    pub fn clip_half_plane(&self, plane: HalfPlane2D) -> Self {
        let n = self.vertices.len();
        if n == 0 {
            return Self { vertices: Vec::new() };
        }
        let mut out = Vec::with_capacity(n + 2);
        for i in 0..n {
            let cur = self.vertices[i];
            let nxt = self.vertices[(i + 1) % n];
            let cur_in = plane.contains(cur);
            let nxt_in = plane.contains(nxt);

            if cur_in && nxt_in {
                out.push(nxt);
            } else if cur_in && !nxt_in {
                if let Some(pt) = intersect_edge(cur, nxt, plane) {
                    out.push(pt);
                }
            } else if !cur_in && nxt_in {
                if let Some(pt) = intersect_edge(cur, nxt, plane) {
                    out.push(pt);
                }
                out.push(nxt);
            }
        }
        Self { vertices: out }
    }

    /// Clips against `z - dz <= c` / ramp inclination `(y_end - y_start) * (z - z0) <= ...` etc.
    pub fn clip_many(&self, planes: &[HalfPlane2D]) -> Self {
        let mut cur = self.clone();
        for &pl in planes {
            cur = cur.clip_half_plane(pl);
            if cur.is_empty() {
                break;
            }
        }
        cur
    }

    /// Signed area computed via shoelace formula `(m^2)`.
    pub fn area(&self) -> f64 {
        let n = self.vertices.len();
        if n < 3 {
            return 0.0;
        }
        let mut sum = 0.0_f64;
        for i in 0..n {
            let p = self.vertices[i];
            let q = self.vertices[(i + 1) % n];
            sum += p.x * q.y - q.x * p.y;
        }
        0.5 * sum.abs()
    }

    /// Bounding `(z_min, z_max, y_min, y_max)` extents enclosing the clipped safe polytope.
    pub fn extents(&self) -> Option<(f64, f64, f64, f64)> {
        if self.vertices.is_empty() {
            return None;
        }
        let mut z0 = f64::INFINITY;
        let mut z1 = f64::NEG_INFINITY;
        let mut y0 = f64::INFINITY;
        let mut y1 = f64::NEG_INFINITY;
        for v in &self.vertices {
            z0 = z0.min(v.x);
            z1 = z1.max(v.x);
            y0 = y0.min(v.y);
            y1 = y1.max(v.y);
        }
        Some((z0, z1, y0, y1))
    }

    /// Checks whether point `(z, y)` lies strictly inside every edge normal by at least `margin`.
    pub fn interior_contains(&self, pt: Vec2, margin: f64) -> bool {
        let n = self.vertices.len();
        if n < 3 {
            return false;
        }
        for i in 0..n {
            let a = self.vertices[i];
            let b = self.vertices[(i + 1) % n];
            let edge = Vec2::new(b.x - a.x, b.y - a.y);
            let len = (edge.x * edge.x + edge.y * edge.y).sqrt().max(1e-12);
            // Cross product > 0 for CCW winding
            let cross = edge.x * (pt.y - a.y) - edge.y * (pt.x - a.x);
            if cross / len < margin {
                return false;
            }
        }
        true
    }
}

fn intersect_edge(a: Vec2, b: Vec2, plane: HalfPlane2D) -> Option<Vec2> {
    let fa = plane.eval(a);
    let fb = plane.eval(b);
    let denom = fa - fb;
    if denom.abs() <= 1e-14 {
        return None;
    }
    let t = (fa / denom).clamp(0.0, 1.0);
    Some(Vec2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t))
}

/// Longitudinal-vertical `(z, y)` safe polytope tube sliced under overhead gantry or above low hurdle.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PolytopeTubeSlice {
    pub slice_index: usize,
    pub safe_region: ConvexPolygon2D,
    pub area_m2: f64,
    pub empty: bool,
}

/// Computes clipped 2D safe regions across longitudinal slices respecting floor, ceiling, ramp slope,
/// and hazard clearance half-planes.
pub fn verify_longitudinal_safe_polytopes(
    z_start: f64,
    z_end: f64,
    slices: usize,
    floor_y: f64,
    ceiling_y: f64,
    ramp_slope: Option<(f64, f64, f64)>,
) -> Vec<PolytopeTubeSlice> {
    let n = slices.max(1);
    let dz = (z_end - z_start) / (n as f64);
    let mut out = Vec::with_capacity(n);

    for i in 0..n {
        let za = z_start + (i as f64) * dz;
        let zb = za + dz;
        let mut poly = ConvexPolygon2D::from_rect(za, zb, floor_y, ceiling_y);
        if let Some((z0, y0, slope)) = ramp_slope {
            // Require y >= y0 + slope * (z - z0)  => slope * z - y <= slope * z0 - y0
            poly = poly.clip_half_plane(HalfPlane2D {
                a: slope,
                b: -1.0,
                c: slope * z0 - y0,
            });
        }
        let area_m2 = poly.area();
        let empty = poly.is_empty() || area_m2 <= 1e-9;
        out.push(PolytopeTubeSlice {
            slice_index: i,
            safe_region: poly,
            area_m2,
            empty,
        });
    }
    out
}
