mod acceptance;
mod audit_cmd;
mod bench;
mod bench_matrix;
mod demo;
mod doc_fixtures;
mod report_export;
mod soak;
mod suite_runner;
mod telemetry_report;
mod video_capture;

use std::env;
use std::fs;
use std::path::PathBuf;
use std::process;

use tr_adapter::{TargetAuthorization, ADAPTER_PROTOCOL_VERSION, SYBO_TERMS_URL};
use tr_learned::train_and_evaluate;
use tr_planner::PolicyMode;
use tr_replay::{replay_bundle, ReplayBundle};
use tr_safety::audit_regulator_edges;
use tr_server::{run_server, ServerConfig};
use tr_world::{DifficultyStratum, ThemeVariant, WorldConfig};

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        print_usage();
        process::exit(2);
    }

    let sub = args[1].as_str();
    let res = match sub {
        "doctor" => cmd_doctor(),
        "demo" => cmd_demo(&args[2..]),
        "arena" => cmd_server(&args[2..], false),
        "live" => cmd_server(&args[2..], true),
        "bench" => cmd_bench(&args[2..]),
        "soak" => cmd_soak(&args[2..]),
        "check-safe" => cmd_check_safe(&args[2..]),
        "replay" => cmd_replay(&args[2..]),
        "train" => cmd_train(&args[2..]),
        "acceptance" => cmd_acceptance(&args[2..]),
        "verify" => cmd_verify(&args[2..]),
        "suite" => cmd_suite(&args[2..]),
        "bench-matrix" => cmd_bench_matrix(&args[2..]),
        "audit-forensics" => cmd_audit_forensics(&args[2..]),
        "diagnostics-bundle" => cmd_diagnostics_bundle(&args[2..]),
        "export-tables" => cmd_export_tables(&args[2..]),
        "capture" => cmd_capture(&args[2..]),
        "--help" | "-h" | "help" => {
            print_usage();
            Ok(())
        }
        other => Err(format!("unknown subcommand: {}", other)),
    };

    if let Err(e) = res {
        eprintln!("error: {}", e);
        process::exit(1);
    }
}

fn print_usage() {
    println!(
        "Transit Reflex CLI\n\nCommands:\n  doctor\n  demo [--seed N] [--chunks K] [--out DIR]\n  arena [--host IP] [--port PORT]\n  live [--host IP] [--port PORT] [--seed N] [--policy MODE]\n  bench [--chunks N] [--seed-base N] [--out DIR]\n  soak [--ticks N] [--realtime-secs S] [--seed-base N] [--out DIR]\n  check-safe [--samples N] [--out DIR]\n  replay --bundle FILE\n  train [--out DIR]\n  acceptance [--out DIR] [--chunks N] [--ticks N] [--realtime-secs S]\n  verify --bundle DIR [--run-negative-controls]\n  suite [--seed-base N] [--seeds K] [--chunks C] [--out DIR]\n  bench-matrix [--seed-base N] [--seeds K] [--chunks C] [--out DIR]\n  audit-forensics --bundle DIR [--out DIR]\n  diagnostics-bundle [--seed N] [--out DIR]\n  export-tables [--out DIR]\n  capture [--seed N] [--policy MODE] [--ticks K] [--out DIR] [--mp4 FILE]"
    );
}

fn get_arg(args: &[String], flag: &str) -> Option<String> {
    args.windows(2)
        .find(|w| w[0] == flag)
        .map(|w| w[1].clone())
}

// A zero workload silently became a nonzero one: bench and acceptance ran one
// chunk per stratum, soak ran one tick per worker, check-safe ran 100 samples
// per edge, and suite and bench-matrix ran one seed. Reject zero instead.
fn require_positive<T: PartialOrd + From<u8> + std::fmt::Display>(flag: &str, value: T) -> Result<T, String> {
    if value < T::from(1) {
        return Err(format!("{flag} must be at least 1, got {value}"));
    }
    Ok(value)
}

fn parse_num<T: std::str::FromStr>(args: &[String], flag: &str, default: T) -> Result<T, String> {
    let Some(index) = args.iter().position(|a| a == flag) else {
        return Ok(default);
    };
    match args.get(index + 1) {
        Some(value) if !value.starts_with("--") => value
            .parse::<T>()
            .map_err(|_| format!("invalid value for {flag}: {value}")),
        _ => Err(format!("{flag} requires a value")),
    }
}

fn has_flag(args: &[String], flag: &str) -> bool {
    args.iter().any(|a| a == flag)
}

fn cmd_doctor() -> Result<(), String> {
    let cfg = WorldConfig::default();
    cfg.validate()?;
    let sha = demo::git_source_sha();
    let sample_public_target = TargetAuthorization {
        target_build_id: "subway-surfers-public".into(),
        endpoint: "https://subwaysurfers.com".into(),
        publisher_permission_ref: "".into(),
        local_private_interface: false,
    };
    let target_status = sample_public_target.validate("pinned-local-test");

    println!("Transit Reflex Doctor");
    println!("  source_sha: {}", sha);
    println!("  platform: {} / {}", std::env::consts::OS, std::env::consts::ARCH);
    println!("  world_dt_secs: {:.6} (60 Hz fixed-step)", cfg.dt_secs);
    println!("  speed_bounds_mps: [{:.1}, {:.1}]", cfg.v_fwd_min, cfg.v_fwd_max);
    println!("  latency_ticks: {}", cfg.control_latency_ticks);
    println!("  adapter_protocol: {}", ADAPTER_PROTOCOL_VERSION);
    println!(
        "  official_subway_surfers_target: permission-blocked ({:?}, terms: {})",
        target_status.err(),
        SYBO_TERMS_URL
    );
    Ok(())
}

fn cmd_demo(args: &[String]) -> Result<(), String> {
    let seed = parse_num(args, "--seed", 20261206)?;
    let chunks = parse_num(args, "--chunks", 12)?;
    let out = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/demo".into()));
    demo::run_demo(seed, chunks, &out)
}

fn cmd_server(args: &[String], live_agent: bool) -> Result<(), String> {
    let host = get_arg(args, "--host").unwrap_or_else(|| "127.0.0.1".into());
    let port = parse_num(args, "--port", 8787)?;
    let seed = parse_num(args, "--seed", 20261206)?;
    let policy_str = get_arg(args, "--policy").unwrap_or_else(|| "survive-collect".into());
    let policy_mode = PolicyMode::from_str_name(&policy_str)
        .filter(|m| m.is_scoring_eligible())
        .unwrap_or(PolicyMode::SurviveCollect);

    run_server(ServerConfig {
        host,
        port,
        static_dir: PathBuf::from("web/dist"),
        seed,
        stratum: DifficultyStratum::DualFeasible,
        theme: ThemeVariant::MagRailSector9,
        agent_enabled: live_agent,
        policy_mode,
        source_sha: demo::git_source_sha(),
    })
}

fn cmd_bench(args: &[String]) -> Result<(), String> {
    let chunks = require_positive("--chunks", parse_num(args, "--chunks", 10_000)?)?;
    let seed_base = parse_num(args, "--seed-base", 100_000)?;
    let out = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/bench".into()));
    bench::run_bench(chunks, seed_base, &out).map(|_| ())
}

fn cmd_soak(args: &[String]) -> Result<(), String> {
    let ticks = require_positive("--ticks", parse_num(args, "--ticks", 10_000_000)?)?;
    let rt_secs = parse_num(args, "--realtime-secs", 30)?;
    let seed_base = parse_num(args, "--seed-base", 500_000)?;
    let out = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/soak".into()));
    soak::run_soak(ticks, rt_secs, seed_base, &out).map(|_| ())
}

fn cmd_check_safe(args: &[String]) -> Result<(), String> {
    let samples = require_positive("--samples", parse_num(args, "--samples", 50_000)?)?;
    let out = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/safety".into()));
    fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let per_edge = (samples / 5).max(100);
    let report = audit_regulator_edges(per_edge, 20261206, &WorldConfig::default());
    fs::write(
        out.join("safety_report.json"),
        serde_json::to_vec_pretty(&report).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    println!(
        "Safety audit: samples={}, false_safe={}, invariant_verified={}",
        report.total_samples, report.total_false_safe_violations, report.closed_invariant_verified
    );
    if !report.closed_invariant_verified {
        return Err("safety invariant audit failed".into());
    }
    Ok(())
}

fn cmd_replay(args: &[String]) -> Result<(), String> {
    let bundle_path = PathBuf::from(
        get_arg(args, "--bundle").ok_or_else(|| "--bundle <PATH> is required".to_string())?,
    );
    let bytes = fs::read(&bundle_path).map_err(|e| format!("read replay failed: {}", e))?;
    let bundle: ReplayBundle =
        serde_json::from_slice(&bytes).map_err(|e| format!("parse replay failed: {}", e))?;
    let re = replay_bundle(&bundle)?;
    println!(
        "Replay verified: ticks={}, deaths={}/{}, coins={}/{}, hash_match={}",
        re.total_ticks,
        re.deaths_count,
        bundle.deaths_count,
        re.coins_collected,
        bundle.coins_collected,
        re.final_state_hash == bundle.final_state_hash
    );
    if re.final_state_hash != bundle.final_state_hash || !re.checkpoint_mismatches.is_empty() {
        return Err("replay state hash mismatch".into());
    }
    Ok(())
}

fn cmd_train(args: &[String]) -> Result<(), String> {
    let out = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/train".into()));
    fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let rep = train_and_evaluate(
        42,
        &[101, 102, 103],
        201,
        &[901, 902, 903],
        12,
        6,
        &WorldConfig::default(),
    );
    fs::write(
        out.join("learned_report.json"),
        serde_json::to_vec_pretty(&rep).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    println!(
        "Trained model {} ({} samples), held-out seeds evaluated: {}",
        rep.artifact.model_id,
        rep.train_samples,
        rep.held_out_results.len()
    );
    Ok(())
}

fn cmd_acceptance(args: &[String]) -> Result<(), String> {
    let out = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/acceptance".into()));
    let chunks = require_positive("--chunks", parse_num(args, "--chunks", 10_000)?)?;
    let ticks = require_positive("--ticks", parse_num(args, "--ticks", 10_000_000)?)?;
    let rt_secs = parse_num(args, "--realtime-secs", 30)?;
    acceptance::run_acceptance(&out, chunks, ticks, rt_secs)
}

fn cmd_verify(args: &[String]) -> Result<(), String> {
    let bundle_dir = PathBuf::from(
        get_arg(args, "--bundle").ok_or_else(|| "--bundle <DIR> is required".to_string())?,
    );
    let neg = has_flag(args, "--run-negative-controls");
    acceptance::run_verify(&bundle_dir, neg)
}

fn cmd_suite(args: &[String]) -> Result<(), String> {
    let seed_base = parse_num(args, "--seed-base", 1000)?;
    let seeds = require_positive("--seeds", parse_num(args, "--seeds", 5)?)?;
    let chunks = require_positive("--chunks", parse_num(args, "--chunks", 6)?)?;
    let out_dir = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/suite".into()));
    let rep = suite_runner::run_comparative_suite(seed_base, seeds, chunks, &out_dir)?;
    println!(
        "Comparative suite finished ({} rows, Mann-Whitney p={:.4})",
        rep.rows.len(),
        rep.collect_vs_greedy_mw.p_value_approx
    );
    Ok(())
}

fn cmd_bench_matrix(args: &[String]) -> Result<(), String> {
    let seed_base = parse_num(args, "--seed-base", 2000)?;
    let seeds = require_positive("--seeds", parse_num(args, "--seeds", 3)?)?;
    let chunks = require_positive("--chunks", parse_num(args, "--chunks", 4)?)?;
    let out_dir = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/bench_matrix".into()));
    let rep = bench_matrix::run_comparative_bench_matrix(seed_base, seeds, chunks, &out_dir)?;
    println!(
        "Benchmark matrix finished ({} policy-stratum rows, U={:.1}, p={:.4})",
        rep.rows.len(),
        rep.collect_vs_greedy_distance_mw.u_statistic,
        rep.collect_vs_greedy_distance_mw.p_value_approx
    );
    Ok(())
}

fn cmd_audit_forensics(args: &[String]) -> Result<(), String> {
    let bundle_dir = PathBuf::from(
        get_arg(args, "--bundle").ok_or_else(|| "--bundle <DIR> is required".to_string())?,
    );
    let out_dir = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/forensics".into()));
    let rep = audit_cmd::run_deep_forensics_audit(&bundle_dir, &out_dir)?;
    println!(
        "Deep forensics audit completed (attested={}, cross_mode_ok={}, merkle_ok={})",
        rep.attestation.overall_attested, rep.cross_mode_matrix.all_passed, rep.merkle_verified
    );
    Ok(())
}

fn cmd_diagnostics_bundle(args: &[String]) -> Result<(), String> {
    let seed = parse_num(args, "--seed", 20261206)?;
    let out_dir = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/diagnostics".into()));
    let rep = telemetry_report::generate_workspace_diagnostics(seed, &out_dir)?;
    println!(
        "Diagnostics bundle generated (max_safe_speed={:.2}m/s, checks={}, false_safe={})",
        rep.speed_envelope.theoretical_max_safe_speed_mps,
        rep.invariant_ledger.total_checks_executed,
        rep.invariant_ledger.total_false_safe_violations
    );
    Ok(())
}

fn cmd_export_tables(args: &[String]) -> Result<(), String> {
    let out_dir = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/tables".into()));
    doc_fixtures::export_verified_doc_tables(&out_dir)?;
    println!("Exported verified Markdown/JSON tables into {}", out_dir.display());
    Ok(())
}

fn cmd_capture(args: &[String]) -> Result<(), String> {
    let seed = parse_num(args, "--seed", 20261206)?;
    let ticks = parse_num(args, "--ticks", 180)?;
    let out_dir = PathBuf::from(get_arg(args, "--out").unwrap_or_else(|| "runs/capture".into()));
    let mp4 = get_arg(args, "--mp4").map(PathBuf::from);
    let policy = match get_arg(args, "--policy").as_deref() {
        Some("survive-avoid") => PolicyMode::SurviveAvoidCoins,
        _ => PolicyMode::SurviveCollect,
    };
    let n = video_capture::capture_corridor_clip(seed, policy, ticks, &out_dir, mp4.as_deref())?;
    println!("Captured {} rendered corridor frames into {}", n, out_dir.display());
    Ok(())
}
