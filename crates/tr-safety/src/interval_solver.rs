use serde::{Deserialize, Serialize};
use tr_math::{Aabb3, Interval, Vec3};
use tr_world::WorldConfig;

/// Certified minimum separation interval along relative trajectory step `[0.0, horizon_secs]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IntervalSeparationBound {
    pub t_star_secs: f64,
    pub min_distance_interval: Interval,
    pub strictly_safe_after_radius: bool,
    pub subdiv_iterations: usize,
}

fn eval_aabb_dist_sq_interval(
    px: Interval,
    py: Interval,
    pz: Interval,
    box3: &Aabb3,
) -> Interval {
    let gap_1d = |iv: Interval, bmin: f64, bmax: f64| -> Interval {
        let mut lo = 0.0f64;
        if iv.max < bmin {
            lo = bmin - iv.max;
        } else if iv.min > bmax {
            lo = iv.min - bmax;
        }
        let hi = (bmin - iv.min).abs().max((iv.max - bmax).abs());
        Interval::new(lo * lo, hi * hi)
    };
    let dx2 = gap_1d(px, box3.min.x, box3.max.x);
    let dy2 = gap_1d(py, box3.min.y, box3.max.y);
    let dz2 = gap_1d(pz, box3.min.z, box3.max.z);
    dx2.add(dy2).add(dz2)
}

/// Executes deterministic branch-and-prune interval subdivision over `t in [0, horizon_secs]`
/// proving exact rigorous lower bounds on distance between a moving capsule and moving hazard.
pub fn branch_and_prune_min_separation(
    p0: Vec3,
    v_player: Vec3,
    hazard0: &Aabb3,
    v_hazard: Vec3,
    horizon_secs: f64,
    capsule_radius_m: f64,
    capsule_height_m: f64,
    max_iters: usize,
) -> IntervalSeparationBound {
    let rel_v = v_player - v_hazard;
    let t_max = horizon_secs.max(1e-3);
    let mut stack: Vec<(f64, f64, Interval)> = Vec::with_capacity(64);

    let eval_interval = |t0: f64, t1: f64| -> Interval {
        let dt_iv = Interval::new(t0, t1);
        let px = Interval::new(p0.x, p0.x).add(dt_iv.mul(Interval::new(rel_v.x, rel_v.x)));
        let py = Interval::new(p0.y, p0.y + capsule_height_m)
            .add(dt_iv.mul(Interval::new(rel_v.y, rel_v.y)));
        let pz = Interval::new(p0.z, p0.z).add(dt_iv.mul(Interval::new(rel_v.z, rel_v.z)));
        let d2 = eval_aabb_dist_sq_interval(px, py, pz, hazard0);
        Interval::new(d2.min.max(0.0).sqrt(), d2.max.max(0.0).sqrt())
    };

    let init_iv = eval_interval(0.0, t_max);
    let mut best_ub = init_iv.max;
    let mut best_t = 0.5 * t_max;
    let mut best_lb = init_iv.min;
    stack.push((0.0, t_max, init_iv));

    let mut iters = 0usize;
    while let Some((t0, t1, iv)) = stack.pop() {
        iters += 1;
        if iv.min > best_ub || iters >= max_iters.max(8) {
            continue;
        }
        let tm = 0.5 * (t0 + t1);
        let mid_iv = eval_interval(tm, tm);
        if mid_iv.max < best_ub {
            best_ub = mid_iv.max;
            best_t = tm;
        }
        if iv.min < best_lb {
            best_lb = iv.min;
        }
        if (t1 - t0) > 1e-4 {
            let l_iv = eval_interval(t0, tm);
            let r_iv = eval_interval(tm, t1);
            if l_iv.min <= best_ub {
                stack.push((t0, tm, l_iv));
            }
            if r_iv.min <= best_ub {
                stack.push((tm, t1, r_iv));
            }
        }
    }

    let final_lb = (best_lb - capsule_radius_m).max(-capsule_radius_m);
    let final_ub = best_ub - capsule_radius_m;
    IntervalSeparationBound {
        t_star_secs: best_t,
        min_distance_interval: Interval::new(final_lb, final_ub.max(final_lb)),
        strictly_safe_after_radius: final_lb > 0.0,
        subdiv_iterations: iters,
    }
}

/// Convenience checker verifying whether staying centered stays strictly safe over `[0, lookahead_secs]`.
pub fn check_straight_horizon_interval(
    p0: Vec3,
    hazard0: &Aabb3,
    v_hazard: Vec3,
    lookahead_secs: f64,
    config: &WorldConfig,
) -> IntervalSeparationBound {
    branch_and_prune_min_separation(
        p0,
        Vec3::new(0.0, 0.0, config.v_fwd_min),
        hazard0,
        v_hazard,
        lookahead_secs,
        config.capsule_radius,
        config.standing_height,
        64,
    )
}
