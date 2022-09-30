use tr_math::{
    benjamini_hochberg_fdr, capsule_vs_capsule_clearance, chebyshev_nodes,
    compute_chatter_index, compute_curved_swept_clearance, cosine_ease_interval,
    cubic_hermite_vec3, derive_seed, fit_huber_irls, fit_polynomial_ridge,
    kolmogorov_smirnov_two_sample, legendre_poly, mann_whitney_u_test, max_corridor_curvature_rad,
    median_and_mad, paired_bootstrap_diff_ci, richardson_derivative, rts_smooth_trajectory_3d,
    sample_minimum_jerk_3d, simpson_quadrature, summarize_quantiles, swept_capsule_vs_aabb,
    swept_capsule_vs_capsule, trimmed_mean, tukey_biweight_location, winsorize_samples,
    analyze_discrete_spectrum, Aabb3, AabbBvh, BinomialConfidence, Box3Interval, BvhItem, Capsule3,
    ConvexHull2D, CorridorSpline, Fixed32_32, FixedVec3, FrenetCorridorEnvelope, FrustumPlanes,
    FrustumSensor, Interval, LongitudinalBucket, Mat4, MatrixF64, PchipCurve, Quat, RampWedge3,
    Ray3, SplitMix64, TickClock, Vec2, Vec3,
};

#[test]
fn swept_capsule_detects_fast_tunneling_obstacle() {
    // Runner moves forward +1.0 m in a tick, obstacle moves -1.0 m toward runner.
    // Neither endpoint overlaps statically, yet they cross mid-step at tau = 0.5.
    let c0 = Capsule3::new(Vec3::new(0.0, 0.0, 0.0), 0.35, 1.75);
    let c1 = Capsule3::new(Vec3::new(0.0, 0.0, 1.5), 0.35, 1.75);
    let b0 = Aabb3::new(Vec3::new(-0.5, 0.0, 1.6), Vec3::new(0.5, 1.5, 2.2));
    let b1 = Aabb3::new(Vec3::new(-0.5, 0.0, 0.1), Vec3::new(0.5, 1.5, 0.7));

    assert!(!c0.intersects_aabb(b0));
    assert!(!c1.intersects_aabb(b1));

    let hit = swept_capsule_vs_aabb(c0, c1, b0, b1);
    assert!(hit.hit, "swept test must detect mid-step crossing");
    assert!(hit.toi > 0.1 && hit.toi < 0.9);
    assert!(hit.min_clearance <= 0.0);
}

#[test]
fn interval_arithmetic_preserves_enclosure() {
    let a = Interval::new(1.2, 1.8);
    let b = Interval::new(-0.4, 0.3);
    let sum = a.add(b);
    let diff = a.sub(b);
    let prod = a.mul(b);

    let mut rng = SplitMix64::new(42);
    for _ in 0..500 {
        let va = rng.range_f64(a.min, a.max);
        let vb = rng.range_f64(b.min, b.max);
        assert!(sum.contains(va + vb));
        assert!(diff.contains(va - vb));
        assert!(prod.contains(va * vb));
    }
}

#[test]
fn frustum_sensor_detects_occlusion_behind_tram() {
    let sensor = FrustumSensor {
        eye: Vec3::new(0.0, 1.6, 0.0),
        max_range: 80.0,
        min_visibility_threshold: 0.2,
    };
    let tall_tram = Aabb3::new(Vec3::new(-0.9, 0.0, 15.0), Vec3::new(0.9, 2.6, 25.0));
    let hidden_hurdle = Aabb3::new(Vec3::new(-0.7, 0.0, 30.0), Vec3::new(0.7, 1.1, 31.0));
    let open_hurdle = Aabb3::new(Vec3::new(2.0, 0.0, 30.0), Vec3::new(3.2, 1.1, 31.0));

    let res_hidden = sensor.evaluate_visibility(hidden_hurdle, &[tall_tram]);
    assert!(res_hidden.fully_occluded);
    assert!(!res_hidden.detected);

    let res_open = sensor.evaluate_visibility(open_hurdle, &[tall_tram]);
    assert!(!res_open.fully_occluded);
    assert!(res_open.detected);
}

#[test]
fn box3_interval_swept_hull_encloses_endpoints() {
    let box_a = Aabb3::new(Vec3::new(-1.0, 0.0, 5.0), Vec3::new(1.0, 2.0, 7.0));
    let swept = box_a.swept_hull_interval(Vec3::new(0.0, 0.0, -0.8));
    assert!(swept.z.contains(4.2));
    assert!(swept.z.contains(7.0));
    let unit = Box3Interval::from_swept_capsule(0.0, 0.0, 0.0, 0.0, 4.0, 4.5, 0.35, 1.75);
    assert!(swept.overlaps(unit));
}

#[test]
fn tick_clock_and_seed_derivation_are_deterministic() {
    let mut clock = TickClock::default();
    for _ in 0..60 {
        clock.advance();
    }
    assert_eq!(clock.elapsed_millis(), 1000);
    assert!((clock.elapsed_secs() - 1.0).abs() < 1e-12);
    assert_eq!(derive_seed(12345, 7, 99), derive_seed(12345, 7, 99));
    assert_ne!(derive_seed(12345, 7, 99), derive_seed(12345, 7, 100));
}

#[test]
fn frustum_planes_and_capsule_sweep_behave_consistently() {
    let view = Mat4::look_at(Vec3::new(0.0, 2.0, -2.0), Vec3::new(0.0, 1.0, 20.0), Vec3::UNIT_Y);
    let proj = Mat4::perspective(60.0_f64.to_radians(), 1.33, 0.5, 80.0);
    let planes = FrustumPlanes::from_view_proj(proj.mul_mat4(view));
    assert!(planes.intersects_aabb(Vec3::new(-1.0, 0.0, 10.0), Vec3::new(1.0, 2.0, 12.0)));
    assert!(!planes.intersects_aabb(Vec3::new(-1.0, 0.0, -20.0), Vec3::new(1.0, 2.0, -15.0)));

    let a0 = Capsule3::new(Vec3::new(0.0, 0.0, 0.0), 0.35, 1.75);
    let a1 = Capsule3::new(Vec3::new(0.0, 0.0, 2.0), 0.35, 1.75);
    let b0 = Capsule3::new(Vec3::new(0.0, 0.0, 2.1), 0.35, 1.75);
    let b1 = Capsule3::new(Vec3::new(0.0, 0.0, 0.1), 0.35, 1.75);
    assert!(capsule_vs_capsule_clearance(a0, b0) > 0.0);
    let (hit, _, _) = swept_capsule_vs_capsule(a0, a1, b0, b1);
    assert!(hit);

    let ease = cosine_ease_interval(Interval::new(0.2, 0.8));
    assert!(ease.min < 0.12 && ease.max > 0.88);
    assert_eq!(LongitudinalBucket::range_for_span(1.0, 9.0, 4.0), (0, 2));
}

#[test]
fn fixed_point_and_statistical_helpers_are_accurate() {
    let f = FixedVec3::from_vec3(Vec3::new(-2.5, 1.25, 18.75));
    let back = f.to_vec3();
    assert!((back.x - (-2.5)).abs() < 1e-8);
    assert!((Fixed32_32::from_f64(3.5).mul(Fixed32_32::from_f64(2.0)).to_f64() - 7.0).abs() < 1e-8);

    let ramp = RampWedge3 {
        x_min: -1.0,
        x_max: 1.0,
        z_start: 10.0,
        z_end: 18.0,
        y_start: 0.0,
        y_end: 2.4,
    };
    assert!(ramp.slope_normal().y > 0.9);
    let ei = ramp.elevation_interval(Interval::new(12.0, 14.0)).unwrap();
    assert!(ei.contains(0.6) && ei.contains(1.2));

    let mid = cubic_hermite_vec3(Vec3::ZERO, Vec3::UNIT_Z, Vec3::new(0.0, 0.0, 10.0), Vec3::UNIT_Z, 0.5);
    assert!((mid.z - 5.0).abs() < 1e-9);

    let ci = BinomialConfidence::wilson_95(95, 100);
    assert!(ci.ci95_low > 0.88 && ci.ci95_high < 0.985);
    let q = summarize_quantiles(&[1.0, 2.0, 3.0, 4.0, 5.0]);
    assert!((q.p50 - 3.0).abs() < 1e-9);
    let (diff, lo, hi) = paired_bootstrap_diff_ci(&[10.0, 12.0, 11.0], &[5.0, 6.0, 5.0], 400, 7);
    assert!(diff > 5.0 && lo <= diff && diff <= hi);

    let spline = CorridorSpline::from_control_points(
        vec![Vec3::ZERO, Vec3::new(0.5, 0.5, 10.0), Vec3::new(0.0, 0.0, 20.0)],
        16,
    );
    assert!(spline.total_length_m > 20.0);
    let fr = spline.frenet_at_distance(spline.total_length_m * 0.5);
    assert!(fr.tangent.z > 0.5);

    let mw = mann_whitney_u_test(&[10.0, 11.0, 12.0, 13.0, 14.0], &[1.0, 2.0, 3.0, 4.0, 5.0]);
    assert!(mw.p_value_approx < 0.02 && mw.effect_size_cohen_d > 3.0);
    let ks = kolmogorov_smirnov_two_sample(&[10.0, 11.0, 12.0, 13.0], &[1.0, 2.0, 3.0, 4.0]);
    assert!(ks.d_statistic > 0.9);
    let fdr = benjamini_hochberg_fdr(&[0.01, 0.04, 0.25], 0.05);
    assert_eq!(fdr.len(), 3);

    let bvh = AabbBvh::build(
        (0..20u64)
            .map(|i| BvhItem {
                id: i + 1,
                bounds: Aabb3::new(Vec3::new(-1.0, 0.0, (i as f64) * 5.0), Vec3::new(1.0, 2.0, (i as f64) * 5.0 + 1.0)),
            })
            .collect(),
    );
    assert_eq!(bvh.len(), 20);
    let hits = bvh.query_aabb(Aabb3::new(Vec3::new(-0.5, 0.5, 14.5), Vec3::new(0.5, 1.5, 21.0)));
    assert!(hits.contains(&4) && hits.contains(&5));
    let ray_hit = bvh.raycast(Ray3::from_to(Vec3::new(0.0, 1.0, -2.0), Vec3::new(0.0, 1.0, 10.0)), 50.0).unwrap();
    assert_eq!(ray_hit.0, 1);

    let spd = MatrixF64::from_vec(2, 2, vec![4.0, 1.0, 1.0, 3.0]).unwrap();
    assert!(spd.cholesky().is_ok());
    let eig = spd.symmetric_jacobi_eigenvalues(20).unwrap();
    assert!(eig[0] > eig[1]);
    let sol = spd.solve_linear(&[1.0, 2.0]).unwrap();
    assert!((4.0 * sol[0] + sol[1] - 1.0).abs() < 1e-9);
    let (q_qr, r_qr) = spd.qr_decompose().unwrap();
    let rec = q_qr.mul(&r_qr).unwrap();
    assert!((rec.get(0, 0) - 4.0).abs() < 1e-9);

    let qa = Quat::from_axis_angle(Vec3::UNIT_Y, 0.4);
    let qb = Quat::from_axis_angle(Vec3::UNIT_Y, 1.2);
    let qs = qa.slerp(qb, 0.5);
    let rv = qs.rotate_vec(Vec3::UNIT_Z);
    assert!((rv.len() - 1.0).abs() < 1e-9);

    let fit = fit_polynomial_ridge(&[0.0, 1.0, 2.0, 3.0], &[1.0, 3.0, 5.0, 7.0], 2, 1e-6).unwrap();
    assert!((fit.eval(1.5) - 4.0).abs() < 1e-4);
    assert!((legendre_poly(2, 1.0) - 1.0).abs() < 1e-9);
    assert_eq!(chebyshev_nodes(-1.0, 1.0, 4).len(), 4);
    assert!((richardson_derivative(|x| x * x, 3.0, 0.01) - 6.0).abs() < 1e-7);
    assert!((simpson_quadrature(|x| x * x, 0.0, 3.0, 8) - 9.0).abs() < 1e-7);

    let curve = CorridorSpline::from_control_points(
        vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.5, 0.0, 20.0), Vec3::new(0.0, 0.0, 40.0)],
        8,
    );
    let env = FrenetCorridorEnvelope {
        s_min: 0.0,
        s_max: curve.total_length_m,
        lateral_half_width_m: 4.5,
        min_ceiling_m: 4.5,
        max_bank_rad: 0.2,
    };
    let box_far = Aabb3::new(Vec3::new(2.0, 0.0, 25.0), Vec3::new(3.0, 2.0, 27.0));
    let (clr, viol, _) = compute_curved_swept_clearance(
        &curve,
        &env,
        Vec3::new(0.0, 0.0, 2.0),
        Vec3::new(0.1, 0.0, 6.0),
        0.35,
        1.75,
        &box_far,
        5,
    );
    assert!(clr > 5.0 && !viol);
    assert!(max_corridor_curvature_rad(&curve, 0.0, curve.total_length_m, 12) >= 0.0);

    let ticks_sm: Vec<u64> = (0..12).collect();
    let pos_sm: Vec<Vec3> = ticks_sm
        .iter()
        .map(|&t| Vec3::new(0.0, 0.0, (t as f64) * 0.4))
        .collect();
    let rts = rts_smooth_trajectory_3d(&ticks_sm, &pos_sm, 1.0 / 60.0, 1.0, 0.002);
    assert_eq!(rts.samples.len(), 12);
    assert!(rts.max_speed_mps > 10.0);

    let hub = fit_huber_irls(&[0.0, 1.0, 2.0, 3.0, 4.0], &[1.0, 3.0, 5.0, 50.0, 9.0], 1.5, 10).unwrap();
    assert!((hub.slope - 2.0).abs() < 0.25 && hub.outlier_count >= 1);
    let (med, mad) = median_and_mad(&[1.0, 2.0, 3.0, 4.0, 100.0]);
    assert_eq!(med, 3.0);
    assert!(mad > 0.0);
    assert!(tukey_biweight_location(&[1.0, 2.0, 2.5, 3.0, 50.0], 4.685, 8) < 5.0);
    assert!((trimmed_mean(&[1.0, 2.0, 3.0, 4.0, 100.0], 0.2) - 3.0).abs() < 1e-6);
    assert_eq!(winsorize_samples(&[0.0, 5.0, 100.0], 0.1, 0.9).len(), 3);
    let sig: Vec<f64> = (0..16).map(|i| ((i as f64) * 0.5).sin()).collect();
    assert!(analyze_discrete_spectrum(&sig, 60.0).total_ac_power > 0.0);
    assert!(compute_chatter_index(&[0, 1, 0, 1, 0]) > 0.5);

    let mj = sample_minimum_jerk_3d(
        Vec3::ZERO,
        Vec3::new(0.0, 0.0, 20.0),
        Vec3::ZERO,
        Vec3::new(2.5, 0.0, 12.0),
        Vec3::new(0.0, 0.0, 20.0),
        Vec3::ZERO,
        0.6,
        13,
    );
    assert_eq!(mj.positions.len(), 13);
    assert!(mj.arc_length_m >= 12.0 && mj.rms_jerk_mps3 > 0.0);

    let hull = ConvexHull2D::from_points(&[
        Vec2::new(0.0, 0.0),
        Vec2::new(2.0, 0.0),
        Vec2::new(2.0, 2.0),
        Vec2::new(0.0, 2.0),
        Vec2::new(1.0, 1.0),
    ]);
    assert!((hull.area() - 4.0).abs() < 1e-6 && hull.contains(Vec2::new(1.0, 1.0), 1e-6));
    assert!(hull.minkowski_inflate(0.5).area() > 4.0);
    assert!((hull.distance_to_point(Vec2::new(3.0, 1.0)) - 1.0).abs() < 1e-6);

    let pchip = PchipCurve::fit(vec![0.0, 1.0, 2.0, 3.0], vec![0.0, 1.0, 4.0, 9.0]).unwrap();
    let v_mid = pchip.eval(1.5);
    assert!(v_mid > 1.0 && v_mid < 4.0);
}
