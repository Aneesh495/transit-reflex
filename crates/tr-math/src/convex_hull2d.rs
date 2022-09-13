use serde::{Deserialize, Serialize};

use crate::vec::Vec2;

/// Closed 2D convex polygon constructed via Andrew's monotone chain algorithm.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConvexHull2D {
    pub vertices: Vec<Vec2>,
}

fn cross_2d(o: Vec2, a: Vec2, b: Vec2) -> f64 {
    (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)
}

fn dist_2d(a: Vec2, b: Vec2) -> f64 {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    (dx * dx + dy * dy).sqrt()
}

fn segment_point_dist(a: Vec2, b: Vec2, p: Vec2) -> f64 {
    let abx = b.x - a.x;
    let aby = b.y - a.y;
    let len_sq = abx * abx + aby * aby;
    let t = if len_sq > 1e-12 {
        (((p.x - a.x) * abx + (p.y - a.y) * aby) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let px = a.x + abx * t;
    let py = a.y + aby * t;
    let dx = p.x - px;
    let dy = p.y - py;
    (dx * dx + dy * dy).sqrt()
}

impl ConvexHull2D {
    /// Constructs a CCW convex hull enclosing `pts` in `O(N log N)`.
    pub fn from_points(pts: &[Vec2]) -> Self {
        if pts.len() <= 2 {
            return Self {
                vertices: pts.to_vec(),
            };
        }
        let mut sorted = pts.to_vec();
        sorted.sort_by(|a, b| a.x.total_cmp(&b.x).then_with(|| a.y.total_cmp(&b.y)));
        sorted.dedup_by(|a, b| (a.x - b.x).abs() < 1e-12 && (a.y - b.y).abs() < 1e-12);

        if sorted.len() <= 2 {
            return Self { vertices: sorted };
        }

        let mut hull: Vec<Vec2> = Vec::with_capacity(sorted.len() * 2);
        for &p in &sorted {
            while hull.len() >= 2 && cross_2d(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0 {
                hull.pop();
            }
            hull.push(p);
        }
        let lower_len = hull.len() + 1;
        for &p in sorted.iter().rev() {
            while hull.len() >= lower_len
                && cross_2d(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0
            {
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
        Self { vertices: hull }
    }

    /// Computes exact signed area via the shoelace formula.
    pub fn area(&self) -> f64 {
        let n = self.vertices.len();
        if n < 3 {
            return 0.0;
        }
        let mut sum = 0.0f64;
        for i in 0..n {
            let a = self.vertices[i];
            let b = self.vertices[(i + 1) % n];
            sum += a.x * b.y - b.x * a.y;
        }
        0.5 * sum.abs()
    }

    /// Returns true if point `p` lies inside or on the hull boundary within tolerance `eps`.
    pub fn contains(&self, p: Vec2, eps: f64) -> bool {
        let n = self.vertices.len();
        if n == 0 {
            return false;
        }
        if n == 1 {
            return dist_2d(self.vertices[0], p) <= eps;
        }
        if n == 2 {
            return segment_point_dist(self.vertices[0], self.vertices[1], p) <= eps;
        }
        for i in 0..n {
            let a = self.vertices[i];
            let b = self.vertices[(i + 1) % n];
            if cross_2d(a, b, p) < -eps {
                return false;
            }
        }
        true
    }

    /// Computes exact minimum Euclidean distance from query `p` to the hull perimeter (`0.0` if inside).
    pub fn distance_to_point(&self, p: Vec2) -> f64 {
        if self.vertices.is_empty() {
            return f64::INFINITY;
        }
        if self.contains(p, 0.0) {
            return 0.0;
        }
        let n = self.vertices.len();
        let mut min_d = f64::INFINITY;
        for i in 0..n {
            let d = segment_point_dist(self.vertices[i], self.vertices[(i + 1) % n], p);
            if d < min_d {
                min_d = d;
            }
        }
        min_d
    }

    /// Expands the convex hull uniformly outward via octagon Minkowski pad vertices of radius `r`.
    pub fn minkowski_inflate(&self, r: f64) -> Self {
        let pad = r.max(0.0);
        if self.vertices.is_empty() || pad <= 0.0 {
            return self.clone();
        }
        let mut expanded = Vec::with_capacity(self.vertices.len() * 8);
        for &v in &self.vertices {
            for k in 0..8 {
                let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
                expanded.push(Vec2::new(v.x + pad * ang.cos(), v.y + pad * ang.sin()));
            }
        }
        Self::from_points(&expanded)
    }
}
