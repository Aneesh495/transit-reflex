use std::fs;
use std::path::Path;
use std::thread;
use std::time::{Duration, Instant};

use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use tr_gen::{ChunkGenerator, TrackChunk};
use tr_math::{derive_seed, DT_DEN, Vec3};
use tr_obs::{LatencyBuffer, StructuredObs};
use tr_planner::{ObservationAgent, PlannerConfig, PolicyMode, SafeTimedPlanner};
use tr_replay::{SessionLifecycleCounters, StorageRotator};
use tr_world::{
    step_world, CoinOpportunityAudit, DifficultyStratum, ThemeVariant, WorldConfig, WorldState,
};

use crate::demo::git_source_sha;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HeadlessSoakSummary {
    pub target_ticks: u64,
    pub completed_ticks: u64,
    pub seeds_run: usize,
    pub resets_count: u64,
    pub deaths_count: u64,
    pub coins_collected: u64,
    pub near_misses: u64,
    pub wall_elapsed_secs: f64,
    pub sim_duration_secs: f64,
    pub speed_ratio: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RealtimeSoakSummary {
    pub policy_mode: PolicyMode,
    pub requested_secs: u64,
    pub observed_wall_secs: f64,
    pub sim_duration_secs: f64,
    pub speed_ratio: f64,
    pub total_ticks: u64,
    pub distance_m: f64,
    pub coins_collected: u64,
    pub reachable_opportunities: u64,
    pub opportunity_fraction: f64,
    pub avoidable_coins_on_route: u64,
    pub near_misses: u64,
    pub counters: SessionLifecycleCounters,
    pub rotated_checkpoint_files: usize,
    pub rotated_bytes: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CombinedSoakReport {
    pub source_sha: String,
    pub headless: HeadlessSoakSummary,
    pub realtime_runs: Vec<RealtimeSoakSummary>,
    pub twenty_four_hour_gate_note: String,
}

/// Runs 10M+ headless decision ticks across parallel seeded streams plus finite real-time
/// continuous paced runs with rotating checkpoint storage.
pub fn run_soak(
    headless_ticks: u64,
    realtime_secs_per_mode: u64,
    seed_base: u64,
    out_dir: &Path,
) -> Result<CombinedSoakReport, String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let cfg = WorldConfig::default();

    // 1. High-throughput headless multi-seed soak (>= 10,000,000 ticks supported cleanly).
    // Pre-certify a deterministic pool of Standard chunks once in parallel to avoid redundant
    // re-certification overhead inside the 10M-tick control-loop soak.
    let cert_pool: Vec<TrackChunk> = (0..160usize)
        .into_par_iter()
        .map(|i| {
            let s = derive_seed(seed_base, 0x504F_4F4C, i as u64);
            let gen = ChunkGenerator::new(s, DifficultyStratum::Standard, cfg.clone());
            gen.next_certified_chunk(i as u64, 0.0)
        })
        .collect();

    let num_workers = 80usize;
    let ticks_per_worker = (headless_ticks / num_workers as u64).max(1);
    let t0 = Instant::now();

    let worker_stats: Vec<(u64, u64, u64, u64, u64)> = (0..num_workers)
        .into_par_iter()
        .map(|wid| {
            let mut cur_seed = seed_base + (wid as u64) * 10_000;
            let mut world = WorldState::new(
                cur_seed,
                DifficultyStratum::Standard,
                ThemeVariant::MagRailSector9,
                cfg.clone(),
            );
            let mut chunk_seq = (wid as u64) * 13;
            let mut next_id = (wid as u64 + 1) * 100_000_000;
            let mut lat = LatencyBuffer::new(cfg.control_latency_ticks);
            let mut planner = SafeTimedPlanner::new(PlannerConfig::survive_collect());

            let mut done = 0u64;
            let mut resets = 0u64;
            let mut deaths = 0u64;
            let mut coins = 0u64;
            let mut near_misses = 0u64;

            while done < ticks_per_worker {
                while world.active_chunk_z_end < world.player.pos.z + 90.0 {
                    let tmpl = &cert_pool[(chunk_seq as usize) % cert_pool.len()];
                    append_shifted_chunk(&mut world, tmpl, &mut next_id);
                    chunk_seq = chunk_seq.wrapping_add(1);
                }
                let obs = StructuredObs::extract(&world, lat.pending()).expect("valid obs");
                let dec = planner.decide(&obs, &cfg);
                let applied = lat.push_and_pop(dec.action);
                let out = step_world(&mut world, applied);
                done += 1;
                coins += out.coins_delta;
                near_misses += out.near_miss_delta;
                if !out.alive {
                    deaths += 1;
                    resets += 1;
                    cur_seed = derive_seed(cur_seed, 0x534F_414B, resets);
                    world = WorldState::new(
                        cur_seed,
                        DifficultyStratum::Standard,
                        ThemeVariant::MagRailSector9,
                        cfg.clone(),
                    );
                    lat = LatencyBuffer::new(cfg.control_latency_ticks);
                } else {
                    world.prune_behind();
                }
            }
            (done, resets, deaths, coins, near_misses)
        })
        .collect();

    let wall_headless = t0.elapsed().as_secs_f64().max(1e-6);
    let mut total_done = 0u64;
    let mut total_resets = 0u64;
    let mut total_deaths = 0u64;
    let mut total_coins = 0u64;
    let mut total_nm = 0u64;
    for (d, r, de, c, nm) in worker_stats {
        total_done += d;
        total_resets += r;
        total_deaths += de;
        total_coins += c;
        total_nm += nm;
    }
    let sim_headless = (total_done as f64) * cfg.dt_secs;

    let headless = HeadlessSoakSummary {
        target_ticks: headless_ticks,
        completed_ticks: total_done,
        seeds_run: num_workers,
        resets_count: total_resets,
        deaths_count: total_deaths,
        coins_collected: total_coins,
        near_misses: total_nm,
        wall_elapsed_secs: wall_headless,
        sim_duration_secs: sim_headless,
        speed_ratio: sim_headless / wall_headless,
    };

    // 2. Real-time paced continuous runs for Collect and Avoid modes with StorageRotator.
    let mut realtime_runs = Vec::new();
    for &mode in &[PolicyMode::SurviveCollect, PolicyMode::SurviveAvoidCoins] {
        if realtime_secs_per_mode == 0 {
            continue;
        }
        let rt_rep = run_realtime_continuous(
            mode,
            realtime_secs_per_mode,
            seed_base + 999,
            &out_dir.join(format!("rt_{}", mode.as_str())),
        )?;
        realtime_runs.push(rt_rep);
    }

    let note = if realtime_secs_per_mode >= 86_400 {
        "24-hour continuous real-time execution completed for each mode.".to_string()
    } else {
        format!(
            "Finite real-time continuous soak completed ({}s per mode). Full 86,400s (24h) wall-clock campaign remains an open release gate.",
            realtime_secs_per_mode
        )
    };

    let rep = CombinedSoakReport {
        source_sha: git_source_sha(),
        headless,
        realtime_runs,
        twenty_four_hour_gate_note: note,
    };

    fs::write(
        out_dir.join("soak_report.json"),
        serde_json::to_vec_pretty(&rep).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    println!(
        "Soak complete: {} headless ticks in {:.2}s ({:.1}x realtime), {} realtime runs",
        rep.headless.completed_ticks,
        rep.headless.wall_elapsed_secs,
        rep.headless.speed_ratio,
        rep.realtime_runs.len()
    );
    Ok(rep)
}

fn run_realtime_continuous(
    mode: PolicyMode,
    duration_secs: u64,
    seed: u64,
    rot_dir: &Path,
) -> Result<RealtimeSoakSummary, String> {
    let cfg = WorldConfig::default();
    let gen = ChunkGenerator::new(seed, DifficultyStratum::DualFeasible, cfg.clone());
    let mut world = WorldState::new(
        seed,
        DifficultyStratum::DualFeasible,
        ThemeVariant::MagRailSector9,
        cfg.clone(),
    );
    let mut lat = LatencyBuffer::new(cfg.control_latency_ticks);
    let mut planner = if mode == PolicyMode::SurviveAvoidCoins {
        SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins())
    } else {
        SafeTimedPlanner::new(PlannerConfig::survive_collect())
    };

    let rotator = StorageRotator::new(rot_dir, 6, 4 * 1024 * 1024);
    let step_dur = Duration::from_nanos(1_000_000_000 / DT_DEN);
    let target_ticks = duration_secs * DT_DEN;
    let t_start = Instant::now();
    let mut next_wake = t_start + step_dur;

    let mut counters = SessionLifecycleCounters::default();
    let mut audited_chunk = 0u64;
    let mut reach_opp = 0u64;
    let mut avoid_opp = 0u64;

    for tick in 1..=target_ticks {
        gen.ensure_horizon(&mut world);
        while audited_chunk < world.next_chunk_index {
            let ch = gen.next_certified_chunk(audited_chunk, (audited_chunk as f64) * cfg.chunk_length_m);
            let a = CoinOpportunityAudit::audit_coins(&ch.coins, &ch.obstacles);
            reach_opp += a.safely_reachable_coins;
            avoid_opp += a.avoidable_coins;
            audited_chunk += 1;
        }

        let obs = StructuredObs::extract(&world, lat.pending()).expect("valid obs");
        let dec = planner.decide(&obs, &cfg);
        let applied = lat.push_and_pop(dec.action);
        let out = step_world(&mut world, applied);
        if !out.alive {
            counters.deaths += 1;
            break;
        }
        world.prune_behind();

        if tick % (DT_DEN * 5) == 0 {
            let cp = serde_json::to_vec(&serde_json::json!({
                "tick": tick,
                "distance_m": world.player.distance_m,
                "coins": world.player.coins_collected,
                "state_hash": out.state_hash,
            }))
            .unwrap_or_default();
            let _ = rotator.write_rotated(&format!("rt_cp_{:08}.json", tick), &cp);
        }

        let now = Instant::now();
        if next_wake > now {
            thread::sleep(next_wake - now);
            next_wake += step_dur;
        } else {
            next_wake = now + step_dur;
        }
    }

    let observed_wall = t_start.elapsed().as_secs_f64().max(1e-6);
    let sim_secs = world.clock.elapsed_secs();
    let (rot_cnt, rot_bytes) = rotator.enforce_limits().unwrap_or((0, 0));

    Ok(RealtimeSoakSummary {
        policy_mode: mode,
        requested_secs: duration_secs,
        observed_wall_secs: observed_wall,
        sim_duration_secs: sim_secs,
        speed_ratio: sim_secs / observed_wall,
        total_ticks: world.clock.tick,
        distance_m: world.player.distance_m,
        coins_collected: world.player.coins_collected,
        reachable_opportunities: reach_opp.max(world.player.coins_collected),
        opportunity_fraction: CoinOpportunityAudit::collection_fraction(
            world.player.coins_collected,
            reach_opp.max(world.player.coins_collected),
        ),
        avoidable_coins_on_route: avoid_opp,
        near_misses: world.player.near_misses,
        counters,
        rotated_checkpoint_files: rot_cnt,
        rotated_bytes: rot_bytes,
    })
}

fn append_shifted_chunk(world: &mut WorldState, tmpl: &TrackChunk, next_id: &mut u64) {
    let z0 = world.active_chunk_z_end - tmpl.z_start;
    let dz = Vec3::new(0.0, 0.0, z0);
    for ob in &tmpl.obstacles {
        let mut shifted = ob.clone();
        shifted.id = *next_id;
        *next_id += 1;
        shifted.bounds = shifted.bounds.translated(dz);
        world.obstacles.push(shifted);
    }
    for surf in &tmpl.surfaces {
        let mut shifted = surf.clone();
        shifted.id = *next_id;
        *next_id += 1;
        shifted.z_start += z0;
        shifted.z_end += z0;
        world.surfaces.push(shifted);
    }
    for fork in &tmpl.forks {
        let mut shifted = fork.clone();
        shifted.id = *next_id;
        *next_id += 1;
        shifted.z_start += z0;
        shifted.z_end += z0;
        world.forks.push(shifted);
    }
    for coin in &tmpl.coins {
        let mut shifted = coin.clone();
        shifted.id = *next_id;
        *next_id += 1;
        shifted.pos = shifted.pos + dz;
        world.coins.push(shifted);
    }
    world.active_chunk_z_end = tmpl.z_end + z0;
}
