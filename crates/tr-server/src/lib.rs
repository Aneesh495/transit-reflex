//! HTTP/1.1 + RFC6455 WebSocket broadcast server and real-time session controller
//! for Transit Reflex Arena and Live modes.

pub mod health_diagnostics;
pub mod http;
pub mod metrics_prom;
pub mod rate_limiter;
pub mod session;
pub mod session_inspector;
pub mod session_recorder;
pub mod telemetry_stream;
pub mod ws;
pub mod ws_protocol_ext;

use std::fs;
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use serde::Serialize;
use tr_math::DT_DEN;
use tr_obs::render_pixel_frame;
use tr_world::{DifficultyStratum, ThemeVariant, WorldCheckpoint};

use crate::http::{write_http_response, write_json_response, HttpRequest};
use crate::session::{LiveSession, SessionCommand};
use crate::ws::{compute_accept_key, read_ws_frame, write_ws_frame, WsOpcode};

/// Server startup parameters.
#[derive(Debug, Clone)]
pub struct ServerConfig {
    pub host: String,
    pub port: u16,
    pub static_dir: PathBuf,
    pub seed: u64,
    pub stratum: DifficultyStratum,
    pub theme: ThemeVariant,
    pub agent_enabled: bool,
    pub policy_mode: tr_planner::PolicyMode,
    pub source_sha: String,
}

#[derive(Debug, Serialize)]
struct ErrorEnvelope {
    error: String,
}

#[derive(Debug, Serialize)]
struct PixelPreviewResponse {
    tick: u64,
    width: usize,
    height: usize,
    theme: ThemeVariant,
    rgb_base64: String,
    summary: Option<tr_obs::PixelObsSummary>,
}

/// Runs the blocking HTTP + WebSocket server until interrupted.
pub fn run_server(cfg: ServerConfig) -> Result<(), String> {
    let addr = format!("{}:{}", cfg.host, cfg.port);
    let listener = TcpListener::bind(&addr).map_err(|e| format!("bind {} failed: {}", addr, e))?;
    let session = Arc::new(Mutex::new(LiveSession::new(
        cfg.seed,
        cfg.stratum,
        cfg.theme,
        cfg.agent_enabled,
        cfg.policy_mode,
        cfg.source_sha.clone(),
    )));

    // Background 60 Hz deterministic fixed-step ticker thread.
    let ticker_sess = Arc::clone(&session);
    let step_dur = Duration::from_nanos(1_000_000_000 / DT_DEN);
    thread::spawn(move || {
        let mut next_wake = Instant::now() + step_dur;
        loop {
            {
                if let Ok(mut guard) = ticker_sess.lock() {
                    guard.step_tick();
                }
            }
            let now = Instant::now();
            if next_wake > now {
                thread::sleep(next_wake - now);
                next_wake += step_dur;
            } else {
                next_wake = now + step_dur;
            }
        }
    });

    println!(
        "Transit Reflex server listening on http://{} (agent={}, policy={})",
        addr,
        cfg.agent_enabled,
        cfg.policy_mode.as_str()
    );

    let static_dir = Arc::new(cfg.static_dir);
    for incoming in listener.incoming() {
        match incoming {
            Ok(stream) => {
                let s = Arc::clone(&session);
                let sd = Arc::clone(&static_dir);
                thread::spawn(move || {
                    let _ = handle_connection(stream, s, sd);
                });
            }
            Err(e) => {
                eprintln!("accept error: {}", e);
            }
        }
    }
    Ok(())
}

fn handle_connection(
    mut stream: TcpStream,
    session: Arc<Mutex<LiveSession>>,
    static_dir: Arc<PathBuf>,
) -> std::io::Result<()> {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(10)));
    let req = HttpRequest::read_from(&mut stream)?;

    if req.is_websocket_upgrade() && req.path == "/ws" {
        return handle_websocket(stream, &req, session);
    }

    match (req.method.as_str(), req.path.as_str()) {
        ("GET", "/api/health") => {
            write_json_response(&mut stream, 200, &serde_json::json!({ "status": "ok" }))
        }
        ("GET", "/api/health/detail") => {
            let snap = {
                let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
                health_diagnostics::build_detailed_health(&guard, &guard.config)
            };
            write_json_response(&mut stream, 200, &snap)
        }
        ("GET", "/api/state") => {
            let snap = session.lock().map_err(|_| std::io::ErrorKind::Other)?.snapshot();
            write_json_response(&mut stream, 200, &snap)
        }
        ("POST", "/api/command") => {
            let cmd: SessionCommand = match serde_json::from_slice(&req.body) {
                Ok(c) => c,
                Err(e) => {
                    return write_json_response(
                        &mut stream,
                        400,
                        &ErrorEnvelope {
                            error: format!("invalid command JSON: {}", e),
                        },
                    );
                }
            };
            let mut guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
            if !guard.rate_limiter.try_acquire() {
                return write_json_response(
                    &mut stream,
                    429,
                    &ErrorEnvelope {
                        error: "command rate limit exceeded".into(),
                    },
                );
            }
            match guard.apply_command(cmd) {
                Ok(()) => write_json_response(&mut stream, 200, &guard.snapshot()),
                Err(e) => write_json_response(&mut stream, 400, &ErrorEnvelope { error: e }),
            }
        }
        ("GET", "/api/review") => {
            let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
            let frames = guard.review_frames();
            let crash = guard.review_buffer.captured_crash.clone();
            write_json_response(
                &mut stream,
                200,
                &serde_json::json!({ "crash": crash, "frames": frames }),
            )
        }
        ("GET", "/api/compare") => {
            let seed = req
                .query
                .get("seed")
                .and_then(|s| s.parse::<u64>().ok())
                .unwrap_or(20261206);
            let chunks = req
                .query
                .get("chunks")
                .and_then(|s| s.parse::<u64>().ok())
                .unwrap_or(4);
            let stratum = match req.query.get("stratum").map(|s| s.as_str()) {
                Some("calm") => DifficultyStratum::Calm,
                Some("standard") => DifficultyStratum::Standard,
                Some("adversarial") => DifficultyStratum::Adversarial,
                _ => DifficultyStratum::DualFeasible,
            };
            let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
            let rep = guard.run_route_comparison(seed, stratum, chunks);
            write_json_response(&mut stream, 200, &rep)
        }
        ("GET", "/api/pixel-frame") => {
            let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
            let frame = render_pixel_frame(&guard.world);
            let resp = PixelPreviewResponse {
                tick: frame.tick,
                width: frame.width,
                height: frame.height,
                theme: frame.theme,
                rgb_base64: crate::ws::base64_encode(&frame.rgb),
                summary: guard.last_pixel_summary.clone(),
            };
            write_json_response(&mut stream, 200, &resp)
        }
        ("GET", "/api/checkpoint/export") => {
            let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
            match guard.export_checkpoint() {
                Ok(cp) => {
                    let bytes = serde_json::to_vec_pretty(&cp).unwrap_or_default();
                    write_http_response(
                        &mut stream,
                        200,
                        "OK",
                        "application/json; charset=utf-8",
                        &[(
                            "Content-Disposition",
                            "attachment; filename=\"transit_reflex_checkpoint.json\"",
                        )],
                        &bytes,
                    )
                }
                Err(e) => write_json_response(&mut stream, 500, &ErrorEnvelope { error: e }),
            }
        }
        ("POST", "/api/checkpoint/restore") => {
            let cp: WorldCheckpoint = match serde_json::from_slice(&req.body) {
                Ok(c) => c,
                Err(e) => {
                    return write_json_response(
                        &mut stream,
                        400,
                        &ErrorEnvelope {
                            error: format!("invalid checkpoint JSON: {}", e),
                        },
                    );
                }
            };
            let mut guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
            match guard.restore_checkpoint(cp) {
                Ok(()) => write_json_response(&mut stream, 200, &guard.snapshot()),
                Err(e) => write_json_response(&mut stream, 400, &ErrorEnvelope { error: e }),
            }
        }
        ("GET", "/api/replay/export") => {
            let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
            let bundle = guard.export_replay_bundle();
            let bytes = serde_json::to_vec_pretty(&bundle).unwrap_or_default();
            write_http_response(
                &mut stream,
                200,
                "OK",
                "application/json; charset=utf-8",
                &[(
                    "Content-Disposition",
                    "attachment; filename=\"transit_reflex_replay.json\"",
                )],
                &bytes,
            )
        }
        ("GET", "/api/safety-audit") => {
            let (seed, cfg) = {
                let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
                (guard.world.seed, guard.world.config.clone())
            };
            let rep = telemetry_stream::build_safety_audit_payload(seed, &cfg);
            write_json_response(&mut stream, 200, &rep)
        }
        ("GET", "/api/adapter-status") => {
            let sha = {
                let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
                guard.source_sha.clone()
            };
            let rep = telemetry_stream::build_adapter_status_payload(&sha);
            write_json_response(&mut stream, 200, &rep)
        }
        ("GET", "/api/composite-suite") => {
            let (seed, cfg) = {
                let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
                (guard.world.seed, guard.world.config.clone())
            };
            let rep = telemetry_stream::build_composite_suite_payload(seed, &cfg);
            write_json_response(&mut stream, 200, &rep)
        }
        ("GET", "/api/ablation") => {
            let (seed, cfg) = {
                let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
                (guard.world.seed, guard.world.config.clone())
            };
            let rep = telemetry_stream::build_ablation_payload(seed, &cfg);
            write_json_response(&mut stream, 200, &rep)
        }
        ("GET", "/api/session/trace") => {
            let jsonl = {
                let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
                guard.trace_recorder.to_jsonl()
            };
            write_http_response(
                &mut stream,
                200,
                "OK",
                "application/x-ndjson; charset=utf-8",
                &[(
                    "Content-Disposition",
                    "attachment; filename=\"transit_reflex_trace.jsonl\"",
                )],
                jsonl.as_bytes(),
            )
        }
        ("GET", "/api/session/trace.csv") => {
            let csv = {
                let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
                guard.trace_recorder.to_csv()
            };
            write_http_response(
                &mut stream,
                200,
                "OK",
                "text/csv; charset=utf-8",
                &[(
                    "Content-Disposition",
                    "attachment; filename=\"transit_reflex_trace.csv\"",
                )],
                csv.as_bytes(),
            )
        }
        ("GET", "/api/session/stats") => {
            let stats = {
                let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
                session_inspector::summarize_live_session_stats(&guard)
            };
            write_json_response(&mut stream, 200, &stats)
        }
        ("GET", "/metrics") => {
            let text = {
                let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
                metrics_prom::render_prometheus_metrics(&guard)
            };
            write_http_response(
                &mut stream,
                200,
                "OK",
                "text/plain; version=0.0.4; charset=utf-8",
                &[],
                text.as_bytes(),
            )
        }
        ("GET", path) => serve_static(&mut stream, &static_dir, path),
        _ => write_json_response(
            &mut stream,
            405,
            &ErrorEnvelope {
                error: "method not allowed".into(),
            },
        ),
    }
}

fn handle_websocket(
    mut stream: TcpStream,
    req: &HttpRequest,
    session: Arc<Mutex<LiveSession>>,
) -> std::io::Result<()> {
    let key = match req.headers.get("sec-websocket-key") {
        Some(k) => k,
        None => {
            return write_http_response(
                &mut stream,
                400,
                "Bad Request",
                "text/plain",
                &[],
                b"missing Sec-WebSocket-Key",
            );
        }
    };
    let accept = compute_accept_key(key);
    let handshake = format!(
        "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n\r\n",
        accept
    );
    use std::io::Write;
    stream.write_all(handshake.as_bytes())?;
    stream.flush()?;

    // Spawn reader thread for incoming client commands over WebSocket.
    let mut reader_stream = stream.try_clone()?;
    let _ = reader_stream.set_read_timeout(None);
    let cmd_sess = Arc::clone(&session);
    thread::spawn(move || loop {
        match read_ws_frame(&mut reader_stream) {
            Ok(frame) => match frame.opcode {
                WsOpcode::Text => {
                    if let Ok(cmd) = serde_json::from_slice::<SessionCommand>(&frame.payload) {
                        if let Ok(mut guard) = cmd_sess.lock() {
                            let _ = guard.apply_command(cmd);
                        }
                    }
                }
                WsOpcode::Close => {
                    if let Ok(mut guard) = cmd_sess.lock() {
                        let _ = guard.apply_command(SessionCommand::DisconnectNotice);
                    }
                    break;
                }
                _ => {}
            },
            Err(_) => {
                if let Ok(mut guard) = cmd_sess.lock() {
                    let _ = guard.apply_command(SessionCommand::DisconnectNotice);
                }
                break;
            }
        }
    });

    // Stream telemetry frames at ~30-60 Hz to the connected client.
    loop {
        let payload = {
            let guard = session.lock().map_err(|_| std::io::ErrorKind::Other)?;
            serde_json::to_vec(&guard.snapshot()).unwrap_or_default()
        };
        if write_ws_frame(&mut stream, WsOpcode::Text, &payload).is_err() {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    Ok(())
}

fn serve_static(stream: &mut TcpStream, static_dir: &Path, req_path: &str) -> std::io::Result<()> {
    let rel = if req_path == "/" {
        "index.html"
    } else {
        req_path.trim_start_matches('/')
    };
    if rel.contains("..") {
        return write_json_response(
            stream,
            400,
            &ErrorEnvelope {
                error: "invalid path".into(),
            },
        );
    }
    let full = static_dir.join(rel);
    if full.is_file() {
        let bytes = fs::read(&full)?;
        let ctype = if rel.ends_with(".html") {
            "text/html; charset=utf-8"
        } else if rel.ends_with(".js") {
            "application/javascript; charset=utf-8"
        } else if rel.ends_with(".css") {
            "text/css; charset=utf-8"
        } else if rel.ends_with(".svg") {
            "image/svg+xml"
        } else {
            "application/octet-stream"
        };
        return write_http_response(stream, 200, "OK", ctype, &[], &bytes);
    }

    // Minimal diagnostic fallback HTML if web/dist has not been built yet.
    let fallback_html = br#"<!doctype html><html><head><title>Transit Reflex</title></head><body><h1>Transit Reflex API Server</h1><p>Build web assets with <code>cd web && npm run build</code> and reload.</p></body></html>"#;
    write_http_response(
        stream,
        200,
        "OK",
        "text/html; charset=utf-8",
        &[],
        fallback_html,
    )
}
