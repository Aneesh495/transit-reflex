use tr_math::{Aabb3, Vec3};
use tr_obs::{
    analyze_horizon_depth_bands, audit_pixel_projection_across_themes, detect_hough_rail_lines,
    estimate_lane_optical_flow, extract_depth_contours, extract_normalized_luminance,
    extract_pixel_hog, render_pixel_frame, unproject_pixel_depth_cloud, AlphaBetaPixelTracker,
    LatencyBuffer, ObsError, PixelVisionDecoder, StructuredObs, VisionTrackAssociator,
    VisionTrackerEvaluator, HOG_DIM,
};
use tr_world::{
    step_world, Action, DifficultyStratum, Lane, Obstacle, ObstacleKind, ThemeVariant, WorldConfig,
    WorldState,
};

#[test]
fn structured_obs_withholds_occluded_hazard_behind_tram() {
    let cfg = WorldConfig::default();
    let mut w = WorldState::new(1, DifficultyStratum::Adversarial, ThemeVariant::MagRailSector9, cfg.clone());
    w.obstacles.push(Obstacle {
        id: 1,
        kind: ObstacleKind::ExpressTram,
        lane: Lane::CENTER,
        bounds: Aabb3::new(Vec3::new(-0.95, 0.0, 12.0), Vec3::new(0.95, 2.55, 22.0)),
        velocity: Vec3::new(0.0, 0.0, -10.0),
        active: true,
        pattern_tag: 0,
    });
    w.obstacles.push(Obstacle {
        id: 2,
        kind: ObstacleKind::LowHurdle,
        lane: Lane::CENTER,
        bounds: Aabb3::new(Vec3::new(-0.8, 0.0, 26.0), Vec3::new(0.8, 1.0, 26.7)),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: 0,
    });

    let buf = LatencyBuffer::new(cfg.control_latency_ticks);
    let obs = StructuredObs::extract(&w, buf.pending()).unwrap();
    assert_eq!(obs.obstacles.len(), 1);
    assert_eq!(obs.obstacles[0].id, 1);
    assert_eq!(obs.occluded_count, 1);
}

#[test]
fn corrupted_observation_is_rejected_by_contract_validator() {
    let cfg = WorldConfig::default();
    let w = WorldState::new(2, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg.clone());
    let buf = LatencyBuffer::new(cfg.control_latency_ticks);
    let mut obs = StructuredObs::extract(&w, buf.pending()).unwrap();
    obs.player_pos.x = f64::NAN;
    assert_eq!(obs.validate(&cfg), Err(ObsError::NonFinitePlayerState));
}

#[test]
fn pixel_vision_decoder_is_invariant_across_all_theme_skins() {
    let cfg = WorldConfig::default();
    let mut detected_kinds_per_theme = Vec::new();

    for &theme in &ThemeVariant::ALL {
        let mut w = WorldState::new(3, DifficultyStratum::Standard, theme, cfg.clone());
        w.obstacles.push(Obstacle {
            id: 10,
            kind: ObstacleKind::LowHurdle,
            lane: Lane::LEFT,
            bounds: Aabb3::new(
                Vec3::new(Lane::LEFT.x_center() - 0.9, 0.0, 14.0),
                Vec3::new(Lane::LEFT.x_center() + 0.9, 1.05, 14.7),
            ),
            velocity: Vec3::ZERO,
            active: true,
            pattern_tag: 0,
        });
        w.obstacles.push(Obstacle {
            id: 11,
            kind: ObstacleKind::HighGantry,
            lane: Lane::RIGHT,
            bounds: Aabb3::new(
                Vec3::new(Lane::RIGHT.x_center() - 1.0, 1.1, 16.0),
                Vec3::new(Lane::RIGHT.x_center() + 1.0, 3.2, 16.9),
            ),
            velocity: Vec3::ZERO,
            active: true,
            pattern_tag: 0,
        });

        let frame = render_pixel_frame(&w);
        let mut decoder = PixelVisionDecoder::default();
        let summary = decoder.decode(&frame, cfg.dt_secs);
        assert_eq!(summary.detections.len(), 2, "theme {:?} must detect both obstacles", theme);
        let pair: Vec<(u8, ObstacleKind)> = summary
            .detections
            .iter()
            .map(|d| (d.lane.0, d.estimated_kind))
            .collect();
        detected_kinds_per_theme.push(pair);
    }

    for pair in &detected_kinds_per_theme[1..] {
        assert_eq!(
            pair, &detected_kinds_per_theme[0],
            "pixel detections must remain identical across skins"
        );
    }

    let mut w = WorldState::new(4, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg.clone());
    w.obstacles.push(Obstacle {
        id: 20,
        kind: ObstacleKind::LowHurdle,
        lane: Lane::CENTER,
        bounds: Aabb3::new(Vec3::new(-0.9, 0.0, 18.0), Vec3::new(0.9, 1.05, 18.7)),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: 0,
    });
    let frame = render_pixel_frame(&w);
    let mut dec = PixelVisionDecoder::default();
    let sum = dec.decode(&frame, cfg.dt_secs);
    let mut tracker = AlphaBetaPixelTracker::default();
    let tracks = tracker.update(&sum, cfg.dt_secs);
    assert!(tracks[Lane::CENTER.index()].active);

    step_world(&mut w, Action::None);
    let frame2 = render_pixel_frame(&w);
    let flow = estimate_lane_optical_flow(&frame, &frame2);
    assert!(flow.lane_edge_energy[Lane::CENTER.index()] > 0.0);
    let contours = extract_depth_contours(&frame);
    assert!(!contours.contours.is_empty());

    let hough = detect_hough_rail_lines(&frame, 6);
    assert!(hough.corridor_symmetry_score >= 0.0 && hough.corridor_symmetry_score <= 1.0);

    let gt_obs = StructuredObs::extract(&w, LatencyBuffer::new(cfg.control_latency_ticks).pending()).unwrap();
    let mut teval = VisionTrackerEvaluator::default();
    teval.record_step(&gt_obs, &sum, tracks);
    let rep = teval.summarize();
    assert_eq!(rep.frames_evaluated, 1);
    assert!(rep.detection_recall > 0.5);

    let hog = extract_pixel_hog(&frame);
    assert_eq!(hog.pyramid_hog.len(), HOG_DIM);
    assert!(hog.upper_lower_contrast_ratio >= 0.0);
    let risk_field = analyze_horizon_depth_bands(&frame);
    assert_eq!(risk_field.bands.len(), 15);
    assert!(risk_field.horizon_clear_confidence >= 0.0 && risk_field.horizon_clear_confidence <= 1.0);
    let mut assoc = VisionTrackAssociator::default();
    assoc.step(&sum, w.player.vel.z, cfg.dt_secs);
    let rep_assoc = assoc.summarize();
    assert_eq!(rep_assoc.frames_processed, 1);
    let proj_checks = audit_pixel_projection_across_themes(&w, &cfg);
    assert_eq!(proj_checks.len(), 4);
    assert!(proj_checks.iter().all(|c| c.skin_invariant_hash == proj_checks[0].skin_invariant_hash));
    let pc = unproject_pixel_depth_cloud(&frame, 60.0, 512);
    assert!(pc.valid_points > 0 && pc.closest_obstacle_m < 50.0);
    let nl = extract_normalized_luminance(&frame);
    assert!(nl.dynamic_range > 0.0 && nl.normalized_luma.len() == frame.width * frame.height);
    let _ = Action::None;
}
