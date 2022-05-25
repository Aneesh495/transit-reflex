use serde::{Deserialize, Serialize};

use crate::geometry::Aabb3;
use crate::ray::Ray3;
use crate::vec::Vec3;

/// Tagged spatial item stored inside a bounding volume hierarchy node.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BvhItem {
    pub id: u64,
    pub bounds: Aabb3,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct BvhNode {
    bounds: Aabb3,
    left: Option<usize>,
    right: Option<usize>,
    item_start: usize,
    item_count: usize,
}

/// Axis-aligned 3D Bounding Volume Hierarchy with median-longest-axis partitioning.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct AabbBvh {
    nodes: Vec<BvhNode>,
    items: Vec<BvhItem>,
}

impl AabbBvh {
    /// Builds a balanced BVH over `items`.
    pub fn build(mut items: Vec<BvhItem>) -> Self {
        let mut bvh = Self {
            nodes: Vec::with_capacity(items.len() * 2 + 1),
            items: Vec::new(),
        };
        if !items.is_empty() {
            let n = items.len();
            Self::build_recursive(&mut bvh.nodes, &mut items, 0, n);
            bvh.items = items;
        }
        bvh
    }

    pub fn len(&self) -> usize {
        self.items.len()
    }

    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    fn build_recursive(
        nodes: &mut Vec<BvhNode>,
        items: &mut [BvhItem],
        global_start: usize,
        len: usize,
    ) -> usize {
        let mut hull = items[0].bounds;
        for item in &items[1..len] {
            hull = merge_aabb(hull, item.bounds);
        }

        let node_idx = nodes.len();
        if len <= 4 {
            nodes.push(BvhNode {
                bounds: hull,
                left: None,
                right: None,
                item_start: global_start,
                item_count: len,
            });
            return node_idx;
        }

        let ext = hull.max - hull.min;
        let axis = if ext.z >= ext.x && ext.z >= ext.y {
            2
        } else if ext.x >= ext.y {
            0
        } else {
            1
        };
        items[0..len].sort_by(|a, b| {
            let ca = axis_coord(a.bounds.center(), axis);
            let cb = axis_coord(b.bounds.center(), axis);
            ca.total_cmp(&cb)
        });
        let mid = len / 2;
        nodes.push(BvhNode {
            bounds: hull,
            left: None,
            right: None,
            item_start: 0,
            item_count: 0,
        });
        let left_idx = Self::build_recursive(nodes, &mut items[0..mid], global_start, mid);
        let right_idx =
            Self::build_recursive(nodes, &mut items[mid..len], global_start + mid, len - mid);
        nodes[node_idx].left = Some(left_idx);
        nodes[node_idx].right = Some(right_idx);
        node_idx
    }

    /// Returns all item IDs whose bounding volumes overlap `query`.
    pub fn query_aabb(&self, query: Aabb3) -> Vec<u64> {
        let mut out = Vec::new();
        if self.nodes.is_empty() {
            return out;
        }
        let mut stack = vec![0usize];
        while let Some(idx) = stack.pop() {
            let n = &self.nodes[idx];
            if !aabb_overlaps(n.bounds, query) {
                continue;
            }
            if n.item_count > 0 {
                for item in &self.items[n.item_start..n.item_start + n.item_count] {
                    if aabb_overlaps(item.bounds, query) {
                        out.push(item.id);
                    }
                }
            } else {
                if let Some(l) = n.left {
                    stack.push(l);
                }
                if let Some(r) = n.right {
                    stack.push(r);
                }
            }
        }
        out
    }

    /// Returns the closest intersected `(item_id, hit_t)` along `ray` within `[0.0, max_dist]`.
    pub fn raycast(&self, ray: Ray3, max_dist: f64) -> Option<(u64, f64)> {
        if self.nodes.is_empty() {
            return None;
        }
        let mut best: Option<(u64, f64)> = None;
        let mut best_t = max_dist;
        let mut stack = vec![0usize];
        while let Some(idx) = stack.pop() {
            let n = &self.nodes[idx];
            if ray.intersect_aabb(n.bounds, best_t).is_none() {
                continue;
            }
            if n.item_count > 0 {
                for item in &self.items[n.item_start..n.item_start + n.item_count] {
                    if let Some((t_near, _)) = ray.intersect_aabb(item.bounds, best_t) {
                        if t_near < best_t {
                            best_t = t_near;
                            best = Some((item.id, t_near));
                        }
                    }
                }
            } else {
                if let Some(l) = n.left {
                    stack.push(l);
                }
                if let Some(r) = n.right {
                    stack.push(r);
                }
            }
        }
        best
    }
}

fn axis_coord(v: Vec3, axis: usize) -> f64 {
    match axis {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

fn merge_aabb(a: Aabb3, b: Aabb3) -> Aabb3 {
    Aabb3::new(
        Vec3::new(a.min.x.min(b.min.x), a.min.y.min(b.min.y), a.min.z.min(b.min.z)),
        Vec3::new(a.max.x.max(b.max.x), a.max.y.max(b.max.y), a.max.z.max(b.max.z)),
    )
}

fn aabb_overlaps(a: Aabb3, b: Aabb3) -> bool {
    a.max.x >= b.min.x
        && a.min.x <= b.max.x
        && a.max.y >= b.min.y
        && a.min.y <= b.max.y
        && a.max.z >= b.min.z
        && a.min.z <= b.max.z
}
