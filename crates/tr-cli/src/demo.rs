use std::fs;
use std::path::Path;
use std::process::Command;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use tr_gen::ChunkGenerator;
use tr_obs::{render_pixel_frame, LatencyBuffer, StructuredObs};
use tr_planner::{
    compare_collect_vs_avoid, ObservationAgent, PixelFrameAgent, PlannerConfig, PolicyMode,
    SafeTimedPlanner,
};
use tr_replay::{replay_bundle, ReplayBundle, ReplayCheckpointRef};
use tr_world::{
    step_world, CoinOpportunityAudit, DifficultyStratum, ThemeVariant, TickEvent, WorldConfig,
    WorldState,
};

pub fn git_source_sha() -> String {
    Command::new("git")
        .args(["rev-parse", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "unknown-source-sha".to_string())
}

pub fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

pub fn run_certified_replay(
    run_id: &str,
    seed: u64,
    stratum: DifficultyStratum,
    policy: PolicyMode,
    chunks: u64,
    source_sha: &str,
) -> ReplayBundle {
    let cfg = WorldConfig::default();
    let gen = ChunkGenerator::new(seed, stratum, cfg.clone());
    let mut world = WorldState::new(seed, stratum, ThemeVariant::MagRailSector9, cfg.clone());
    let mut lat = LatencyBuffer::new(cfg.control_latency_ticks);

    let mut collect_planner = SafeTimedPlanner::new(PlannerConfig::survive_collect());
    let mut avoid_planner = SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins());
    let mut pixel_planner = PixelFrameAgent::default();

    let mut opp = CoinOpportunityAudit::default();
    for idx in 0..chunks {
        let ch = gen.next_certified_chunk(idx, (idx as f64) * cfg.chunk_length_m);
        let a = CoinOpportunityAudit::audit_coins(&ch.coins, &ch.obstacles);
        opp.total_coins += a.total_coins;
        opp.safely_reachable_coins += a.safely_reachable_coins;
        opp.avoidable_coins += a.avoidable_coins;
        opp.conflict_coins += a.conflict_coins;
    }

    let target_z = (chunks as f64) * cfg.chunk_length_m;
    let wall_start_ms = now_unix_ms();
    let t0 = Instant::now();

    let mut actions = Vec::new();
    let mut checkpoints = Vec::new();
    let mut death_events = Vec::new();
    let mut coin_events = Vec::new();
    let mut near_miss_events = Vec::new();

    let max_ticks = chunks * 300;
    while world.player.alive && world.player.pos.z < target_z && world.clock.tick < max_ticks {
        gen.ensure_horizon(&mut world);
        let dec = match policy {
            PolicyMode::SurviveAvoidCoins => {
                let obs = StructuredObs::extract(&world, lat.pending()).expect("valid obs");
                avoid_planner.decide(&obs, &cfg)
            }
            PolicyMode::PixelPlanner => {
                let frame = render_pixel_frame(&world);
                pixel_planner.decide_from_pixels(
                    &frame,
                    world.player.pos,
                    world.player.vel,
                    world.player.current_lane,
                    world.player.target_lane,
                    world.player.switch_start_x,
                    world.player.lane_transition_ticks_rem,
                    world.player.posture,
                    world.player.roll_ticks_rem,
                    world.player.grounded,
                    world.player.coyote_ticks_rem,
                    lat.pending(),
                    &cfg,
                )
            }
            _ => {
                let obs = StructuredObs::extract(&world, lat.pending()).expect("valid obs");
                collect_planner.decide(&obs, &cfg)
            }
        };

        actions.push(dec.action.to_u8());
        let applied = lat.push_and_pop(dec.action);
        let out = step_world(&mut world, applied);
        for ev in out.events {
            match ev {
                TickEvent::CoinCollected {
                    tick,
                    coin_id,
                    value,
                    ..
                } => coin_events.push((tick, coin_id, value)),
                TickEvent::NearMiss {
                    tick,
                    obstacle_id,
                    clearance_m,
                } => near_miss_events.push((tick, obstacle_id, clearance_m)),
                TickEvent::Crash(c) => death_events.push(c),
                _ => {}
            }
        }
        if out.tick % 120 == 0 {
            checkpoints.push(ReplayCheckpointRef {
                tick: out.tick,
                state_hash: out.state_hash,
                distance_m: world.player.distance_m,
            });
        }
        world.prune_behind();
    }

    let wall_elapsed_secs = t0.elapsed().as_secs_f64().max(1e-6);
    let wall_end_ms = now_unix_ms().max(wall_start_ms);
    let total_ticks = actions.len() as u64;
    let sim_duration_secs = (total_ticks as f64) * cfg.dt_secs;

    let mut bundle = ReplayBundle {
        format_version: 1,
        run_id: run_id.to_string(),
        source_sha: source_sha.to_string(),
        seed,
        stratum,
        theme: ThemeVariant::MagRailSector9,
        policy_mode: policy,
        config: cfg,
        wall_start_unix_ms: wall_start_ms,
        wall_end_unix_ms: wall_end_ms,
        wall_elapsed_secs,
        sim_duration_secs,
        speed_ratio: sim_duration_secs / wall_elapsed_secs,
        total_ticks,
        resets_count: 0,
        pause_count: 0,
        resume_count: 0,
        disconnect_count: 0,
        restart_count: 0,
        restore_count: 0,
        segmented_run: false,
        segment_index: 0,
        deaths_count: death_events.len() as u64,
        coins_collected: coin_events.len() as u64,
        reachable_coin_opportunities: opp.safely_reachable_coins.max(coin_events.len() as u64),
        collection_opportunity_fraction: CoinOpportunityAudit::collection_fraction(
            coin_events.len() as u64,
            opp.safely_reachable_coins.max(coin_events.len() as u64),
        ),
        avoidable_coins_on_route: opp.avoidable_coins,
        near_misses: near_miss_events.len() as u64,
        actions,
        checkpoints,
        death_events,
        coin_events,
        near_miss_events,
        final_state_hash: world.state_hash_hex(),
        bundle_sha256: String::new(),
    };
    bundle.seal();
    bundle
}

pub fn run_demo(seed: u64, chunks: u64, out_dir: &Path) -> Result<(), String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let sha = git_source_sha();
    let cfg = WorldConfig::default();

    let cmp = compare_collect_vs_avoid(seed, DifficultyStratum::DualFeasible, chunks, &cfg);
    let collect_bundle = run_certified_replay(
        "demo-collect",
        seed,
        DifficultyStratum::DualFeasible,
        PolicyMode::SurviveCollect,
        chunks,
        &sha,
    );
    let avoid_bundle = run_certified_replay(
        "demo-avoid",
        seed,
        DifficultyStratum::DualFeasible,
        PolicyMode::SurviveAvoidCoins,
        chunks,
        &sha,
    );
    let pixel_bundle = run_certified_replay(
        "demo-pixel",
        seed,
        DifficultyStratum::Calm,
        PolicyMode::PixelPlanner,
        chunks.min(4),
        &sha,
    );

    // Independently verify replay immediately on demo output.
    let re_c = replay_bundle(&collect_bundle)?;
    let re_a = replay_bundle(&avoid_bundle)?;
    if re_c.final_state_hash != collect_bundle.final_state_hash
        || re_a.final_state_hash != avoid_bundle.final_state_hash
    {
        return Err("demo replay verification hash mismatch".into());
    }

    fs::write(
        out_dir.join("route_comparison.json"),
        serde_json::to_vec_pretty(&cmp).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("replay_bundle.json"),
        serde_json::to_vec_pretty(&collect_bundle).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("avoid_replay.json"),
        serde_json::to_vec_pretty(&avoid_bundle).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("pixel_replay.json"),
        serde_json::to_vec_pretty(&pixel_bundle).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;

    println!(
        "Demo seed={} chunks={}: collect_coins={}/{} ({:.1}%), avoid_coins={} (avoidable={}), pixel_ticks={}, min_slack=({:.3}s, {:.3}s)",
        seed,
        chunks,
        collect_bundle.coins_collected,
        collect_bundle.reachable_coin_opportunities,
        collect_bundle.collection_opportunity_fraction * 100.0,
        avoid_bundle.coins_collected,
        avoid_bundle.avoidable_coins_on_route,
        pixel_bundle.total_ticks,
        cmp.collect_min_slack_secs,
        cmp.avoid_min_slack_secs
    );
    Ok(())
}
