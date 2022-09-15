use tr_math::{Aabb3, Vec3};
use tr_world::{
    audit_480hz_substep_parity, audit_corridor_physics_continuity, audit_opposing_vehicle_spacing,
    build_motion_profile_table, compute_atmosphere_lut, generate_catenary_spans,
    generate_viaduct_bays, lane_transition_lateral_bound_m, minimum_reaction_distance_m,
    runner_specific_energy, step_world, summarize_episode_cohort, Action, CameraRigState,
    CheckpointAnchorLedger, ChunkActivityBin, CoinOpportunityAudit, CoinPlacementKind,
    CollisionReviewBuffer, CorridorSpatialGrid, DifficultyStratum, EpisodeActivityProfiler,
    EpisodeKpiCollector, EventLedger, FluxCoin, KinematicEnvelope, Lane, Obstacle, ObstacleKind,
    OneWayFork, Posture, RunnerPose, SurfaceKind, SurfaceSegment, ThemeLightingProfile,
    ThemeVariant, WorldCheckpoint, WorldConfig, WorldState, GRID_CELL_LEN_M,
};

#[test]
fn jump_clears_low_hurdle_while_standing_collides() {
    let cfg = WorldConfig::default();
    let mut w_idle = WorldState::new(1, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg.clone());
    let mut w_jump = WorldState::new(1, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg);

    let hurdle = Obstacle {
        id: 1,
        kind: ObstacleKind::LowHurdle,
        lane: Lane::CENTER,
        bounds: Aabb3::new(Vec3::new(-0.9, 0.0, 6.0), Vec3::new(0.9, 1.05, 6.6)),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: 0,
    };
    w_idle.obstacles.push(hurdle.clone());
    w_jump.obstacles.push(hurdle);

    for t in 0..30 {
        step_world(&mut w_idle, Action::None);
        let act = if t == 6 { Action::Jump } else { Action::None };
        step_world(&mut w_jump, act);
    }

    assert!(!w_idle.player.alive, "standing runner must impact hurdle");
    assert!(w_jump.player.alive, "jumping runner must clear low hurdle");
}

#[test]
fn roll_passes_under_high_gantry_while_standing_collides() {
    let cfg = WorldConfig::default();
    let mut w_idle = WorldState::new(2, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg.clone());
    let mut w_roll = WorldState::new(2, DifficultyStratum::Standard, ThemeVariant::MagRailSector9, cfg);

    let gantry = Obstacle {
        id: 2,
        kind: ObstacleKind::HighGantry,
        lane: Lane::CENTER,
        bounds: Aabb3::new(Vec3::new(-1.0, 0.95, 5.0), Vec3::new(1.0, 3.2, 5.8)),
        velocity: Vec3::ZERO,
        active: true,
        pattern_tag: 0,
    };
    w_idle.obstacles.push(gantry.clone());
    w_roll.obstacles.push(gantry);

    for t in 0..30 {
        step_world(&mut w_idle, Action::None);
        let act = if t == 4 { Action::Roll } else { Action::None };
        step_world(&mut w_roll, act);
    }

    assert!(!w_idle.player.alive);
    assert!(w_roll.player.alive);
}

#[test]
fn one_way_fork_blocks_forbidden_lane_transition() {
    let cfg = WorldConfig::default();
    let mut w = WorldState::new(3, DifficultyStratum::Adversarial, ThemeVariant::CopperViaduct, cfg);
    w.forks.push(OneWayFork {
        id: 10,
        z_start: 0.0,
        z_end: 20.0,
        seam: 0, // Left <-> Center seam
        allowed_dir: 1, // Only Left -> Center permitted; Center -> Left blocked
    });

    step_world(&mut w, Action::LaneLeft);
    assert_eq!(w.player.target_lane, Lane::CENTER);

    step_world(&mut w, Action::LaneRight);
    assert_eq!(w.player.target_lane, Lane::RIGHT);
}

#[test]
fn ramp_lifts_runner_onto_elevated_deck_and_coin_is_collected() {
    let cfg = WorldConfig::default();
    let mut w = WorldState::new(4, DifficultyStratum::Standard, ThemeVariant::FrostConduit, cfg);
    w.surfaces.push(SurfaceSegment {
        id: 20,
        kind: SurfaceKind::Ramp,
        lane: Lane::CENTER,
        z_start: 3.0,
        z_end: 11.0,
        y_start: 0.0,
        y_end: 2.4,
        gap_floor_y: 0.0,
    });
    w.surfaces.push(SurfaceSegment {
        id: 21,
        kind: SurfaceKind::ElevatedDeck,
        lane: Lane::CENTER,
        z_start: 11.0,
        z_end: 20.0,
        y_start: 2.4,
        y_end: 2.4,
        gap_floor_y: 0.0,
    });
    w.coins.push(FluxCoin {
        id: 99,
        lane: Lane::CENTER,
        pos: Vec3::new(0.0, 2.9, 14.0),
        radius: 0.35,
        value: 10,
        collected: false,
        placement: CoinPlacementKind::OptionalSafe,
    });

    for _ in 0..60 {
        step_world(&mut w, Action::None);
    }

    assert!(w.player.alive);
    assert!((w.player.pos.y - 2.4).abs() < 0.05);
    assert_eq!(w.player.coins_collected, 1);
    assert_eq!(w.player.posture, Posture::Standing);
}

#[test]
fn checkpoint_save_and_resume_match_uninterrupted_trajectory() {
    let cfg = WorldConfig::default();
    let mut full = WorldState::new(5, DifficultyStratum::Standard, ThemeVariant::AmberYard, cfg.clone());
    let mut split = WorldState::new(5, DifficultyStratum::Standard, ThemeVariant::AmberYard, cfg);

    let actions = [
        Action::None,
        Action::LaneLeft,
        Action::None,
        Action::Jump,
        Action::None,
        Action::LaneRight,
        Action::Roll,
        Action::None,
    ];

    for (i, &act) in actions.iter().enumerate() {
        step_world(&mut full, act);
        if i < 4 {
            step_world(&mut split, act);
        }
    }

    let tmp_dir = std::env::temp_dir().join("transit_reflex_cp_test");
    let cp_path = tmp_dir.join("cp.json");
    let cp = WorldCheckpoint::capture(&split, "unit-test").unwrap();
    cp.save_atomic(&cp_path).unwrap();

    let loaded = WorldCheckpoint::load_verified(&cp_path).unwrap();
    assert_eq!(loaded.next_tick, 5);
    let mut resumed = loaded.world;
    for &act in &actions[4..] {
        step_world(&mut resumed, act);
    }

    assert_eq!(full.state_hash_hex(), resumed.state_hash_hex());
    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn collision_review_buffer_and_opportunity_audit_work() {
    let cfg = WorldConfig::default();
    let mut w = WorldState::new(9, DifficultyStratum::Standard, ThemeVariant::CopperViaduct, cfg);
    let mut rev = CollisionReviewBuffer::new(32);
    for _ in 0..40 {
        let out = step_world(&mut w, Action::None);
        rev.push_step(&w, Action::None, &out);
    }
    assert_eq!(rev.frames().len(), 32);
    let pose = RunnerPose::from_player(&w.player);
    assert!((pose.crouch_scale_y - 1.0).abs() < 1e-6);

    let bays = generate_viaduct_bays(0.0, 48.0, 8.0);
    assert!(bays.len() >= 6);
    let profile = ThemeLightingProfile::for_theme(ThemeVariant::CopperViaduct);
    assert!(profile.fog_density > 0.0);

    let coins = vec![FluxCoin {
        id: 1,
        lane: Lane::CENTER,
        pos: Vec3::new(0.0, 0.7, 10.0),
        radius: 0.34,
        value: 10,
        collected: false,
        placement: CoinPlacementKind::OptionalSafe,
    }];
    let audit = CoinOpportunityAudit::audit_coins(&coins, &[]);
    assert_eq!(audit.safely_reachable_coins, 1);
    assert!((CoinOpportunityAudit::collection_fraction(1, 1) - 1.0).abs() < 1e-9);

    let cfg2 = WorldConfig::default();
    let env = KinematicEnvelope::from_config(&cfg2);
    assert!((env.jump_apex_height_m - cfg2.max_jump_apex()).abs() < 1e-9);
    let arc = KinematicEnvelope::sample_jump_arc(Vec3::ZERO, 20.0, &cfg2, 9);
    assert_eq!(arc.len(), 9);
    assert!(KinematicEnvelope::time_to_intercept_secs(0.0, 20.0, 40.0, -20.0).is_some());

    let mut ledger = EventLedger::default();
    for ev in &w.events {
        ledger.record(ev.clone());
    }
    assert!(ledger.to_csv().starts_with("index,kind,tick,detail"));

    let mut rig = CameraRigState::default();
    rig.step(Vec3::new(1.5, 0.0, 26.0), true, &cfg2, cfg2.dt_secs);
    assert!(rig.fov_deg > 62.0 && rig.shake_amplitude > 0.0);
    let lut = compute_atmosphere_lut(ThemeVariant::FrostConduit, 120.0, 10);
    assert_eq!(lut.len(), 10);
    let cat = generate_catenary_spans(0.0, 48.0, 12.0, ThemeVariant::AmberYard);
    assert!(cat.len() >= 4);

    let prof = build_motion_profile_table(&cfg2);
    assert!(prof.peak_jump_height_m > 1.5 && prof.jump_flight_ticks > 20);
    assert!(minimum_reaction_distance_m(22.0, -20.0, 10, &cfg2) > 5.0);
    assert!(runner_specific_energy(Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 20.0), &cfg2) > 200.0);

    let w_sub = WorldState::new(11, DifficultyStratum::Calm, ThemeVariant::MagRailSector9, cfg2.clone());
    let sub_rep = audit_480hz_substep_parity(&w_sub, &[Action::None; 15], &cfg2);
    assert!(sub_rep.collision_verdict_agreed && sub_rep.max_position_drift_m < 0.05);

    let mut profiler = EpisodeActivityProfiler::default();
    let mut w_prof = WorldState::new(12, DifficultyStratum::Calm, ThemeVariant::MagRailSector9, cfg2.clone());
    for tick_act in [Action::Jump, Action::None, Action::Roll, Action::LaneRight] {
        let evs = step_world(&mut w_prof, tick_act);
        profiler.record_world_tick(&w_prof, 24.0, &evs.events);
    }
    assert_eq!(profiler.total_ticks, 4);
    assert!(profiler.to_csv().starts_with("chunk,ticks,standing"));
    let _bin_check: Option<&ChunkActivityBin> = profiler.bins.get(&0);

    let sched = audit_opposing_vehicle_spacing(&w.obstacles, 0.0, 4.0, &cfg2);
    assert!(sched.schedule_valid);

    let cont = audit_corridor_physics_continuity(&w_sub, &[Action::None; 12], &cfg2);
    assert!(cont.physics_invariants_hold && cont.ticks_audited == 12);
    let _lat_pt = lane_transition_lateral_bound_m(Lane::CENTER, Lane::RIGHT, 0.5);

    let grid = CorridorSpatialGrid::build(GRID_CELL_LEN_M, &w.obstacles, &w.coins);
    let _occ = grid.occupancy_spectrum(&w.obstacles);
    let _q_obs = grid.query_obstacle_indices(0.0, 60.0);
    let _q_coin = grid.query_coin_indices(0.0, 60.0, &w.coins, Some(Lane::CENTER));

    let mut w_kpi = WorldState::new(99, DifficultyStratum::Calm, ThemeVariant::MagRailSector9, cfg2.clone());
    let mut kpi = EpisodeKpiCollector::new(&w_kpi);
    for _ in 0..5 {
        let out = step_world(&mut w_kpi, Action::None);
        kpi.record_step(Action::None, &out);
    }
    let cohort = summarize_episode_cohort(vec![kpi.finalize(&w_kpi)]);
    assert_eq!(cohort.total_episodes, 1);
    assert!((cohort.survival_rate - 1.0).abs() < 1e-9);

    let mut cp_ledger = CheckpointAnchorLedger::new(8);
    cp_ledger.record_world(&w_kpi, "test").unwrap();
    step_world(&mut w_kpi, Action::None);
    cp_ledger.record_world(&w_kpi, "test").unwrap();
    assert!(cp_ledger.is_chain_valid() && cp_ledger.total_recorded == 2);
}
