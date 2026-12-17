use std::fs;
use std::path::Path;
use std::process::Command;

use tr_gen::ChunkGenerator;
use tr_obs::{render_pixel_frame, LatencyBuffer, StructuredObs, PIXEL_H, PIXEL_W};
use tr_planner::{ObservationAgent, PlannerConfig, PolicyMode, SafeTimedPlanner};
use tr_world::{step_world, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

/// Renders a composite diagnostic frame (`672x256` RGB PPM) containing both the upscaled
/// first-person pixel camera view (left half) and a top-down 3-lane track schematic (right half),
/// optionally encoding into an H.264 MP4 movie via `ffmpeg`.
pub fn capture_corridor_clip(
    seed: u64,
    policy: PolicyMode,
    ticks: u64,
    out_dir: &Path,
    mp4_out: Option<&Path>,
) -> Result<usize, String> {
    let cfg = WorldConfig::default();
    let gen = ChunkGenerator::new(seed, DifficultyStratum::DualFeasible, cfg.clone());
    let mut world = WorldState::new(
        seed,
        DifficultyStratum::DualFeasible,
        ThemeVariant::MagRailSector9,
        cfg.clone(),
    );
    let mut lat = LatencyBuffer::new(cfg.control_latency_ticks);
    let mut agent = match policy {
        PolicyMode::SurviveAvoidCoins => {
            SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins())
        }
        _ => SafeTimedPlanner::new(PlannerConfig::survive_collect()),
    };

    let frames_dir = out_dir.join("frames_ppm");
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    fs::create_dir(&frames_dir).map_err(|e| {
        if e.kind() == std::io::ErrorKind::AlreadyExists {
            format!("frame directory already exists at {}; choose a new --out directory",
                frames_dir.display())
        } else {
            format!("cannot create frame directory {}: {e}", frames_dir.display())
        }
    })?;

    let w = 672usize;
    let h = 256usize;
    let mut rendered = 0usize;

    for idx in 0..ticks {
        if !world.player.alive {
            break;
        }
        gen.ensure_horizon(&mut world);
        let obs = StructuredObs::extract(&world, lat.pending()).map_err(|e| format!("{:?}", e))?;
        let dec = agent.decide(&obs, &cfg);
        let pix = render_pixel_frame(&world);

        let mut buf = vec![14u8; w * h * 3];
        // Left panel: 4x upscaled camera sensor frame (336x256)
        for py in 0..PIXEL_H {
            for px in 0..PIXEL_W {
                let src = (py * PIXEL_W + px) * 3;
                let r = pix.rgb[src];
                let g = pix.rgb[src + 1];
                let b = pix.rgb[src + 2];
                for sy in 0..4 {
                    for sx in 0..4 {
                        let dst = ((py * 4 + sy) * w + (px * 4 + sx)) * 3;
                        buf[dst] = r;
                        buf[dst + 1] = g;
                        buf[dst + 2] = b;
                    }
                }
            }
        }

        // Right panel (x in 336..672): Top-down corridor schematic (+0m to +60m ahead)
        let rx0 = 336usize;
        for y in 0..h {
            for x in rx0..w {
                let dst = (y * w + x) * 3;
                buf[dst] = 18;
                buf[dst + 1] = 24;
                buf[dst + 2] = 34;
            }
            // Lane separator rails
            for div in [rx0 + 112, rx0 + 224] {
                let dst = (y * w + div) * 3;
                buf[dst] = 52;
                buf[dst + 1] = 68;
                buf[dst + 2] = 92;
            }
        }

        let z0 = world.player.pos.z;
        for ob in &obs.obstacles {
            let z_rel_min = ob.bounds.min.z - z0;
            let z_rel_max = ob.bounds.max.z - z0;
            if z_rel_max < 0.0 || z_rel_min > 60.0 {
                continue;
            }
            let lane_x = rx0 + ob.lane.index() * 112 + 24;
            let y_bot = h.saturating_sub(((z_rel_min.max(0.0) / 60.0) * (h as f64)) as usize);
            let y_top = h.saturating_sub(((z_rel_max.min(60.0) / 60.0) * (h as f64)) as usize);
            let col = match ob.kind {
                tr_world::ObstacleKind::ExpressTram => [44, 156, 219],
                tr_world::ObstacleKind::HighGantry => [242, 198, 55],
                tr_world::ObstacleKind::SweepDrone => [235, 92, 160],
                _ => [230, 88, 42],
            };
            for py in y_top.min(y_bot)..=y_bot.min(h - 1) {
                for px in lane_x..(lane_x + 64).min(w) {
                    let dst = (py * w + px) * 3;
                    buf[dst] = col[0];
                    buf[dst + 1] = col[1];
                    buf[dst + 2] = col[2];
                }
            }
        }

        // Player dot at bottom of right panel
        let px_center = rx0 + (((world.player.pos.x + 3.75) / 7.5).clamp(0.05, 0.95) * 336.0) as usize;
        for dy in -6..=6isize {
            for dx in -6..=6isize {
                let yy = (h as isize - 14 + dy).clamp(0, h as isize - 1) as usize;
                let xx = (px_center as isize + dx).clamp(rx0 as isize, w as isize - 1) as usize;
                let dst = (yy * w + xx) * 3;
                buf[dst] = 64;
                buf[dst + 1] = 240;
                buf[dst + 2] = 160;
            }
        }

        let header = format!("P6\n{} {}\n255\n", w, h);
        let mut ppm = Vec::with_capacity(header.len() + buf.len());
        ppm.extend_from_slice(header.as_bytes());
        ppm.extend_from_slice(&buf);
        fs::write(frames_dir.join(format!("frame_{:05}.ppm", idx)), ppm)
            .map_err(|e| e.to_string())?;
        rendered += 1;

        let applied = lat.push_and_pop(dec.action);
        step_world(&mut world, applied);
        world.prune_behind();
    }

    if let Some(mp4) = mp4_out {
        let status = Command::new("ffmpeg")
            .args([
                "-y",
                "-framerate",
                "60",
                "-i",
                &frames_dir.join("frame_%05d.ppm").to_string_lossy(),
                "-c:v",
                "libx264",
                "-pix_fmt",
                "yuv420p",
                &mp4.to_string_lossy(),
            ])
            .status()
            .map_err(|e| format!("failed to launch ffmpeg: {}", e))?;
        if !status.success() {
            return Err("ffmpeg encoding exited with non-zero status".into());
        }
        let _ = fs::remove_dir_all(&frames_dir);
    }

    Ok(rendered)
}
