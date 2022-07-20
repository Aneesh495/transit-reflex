use std::fmt::Write;

use crate::session::LiveSession;

/// Formats live session telemetry in OpenMetrics / Prometheus text exposition format (`0.0.4`).
pub fn render_prometheus_metrics(session: &LiveSession) -> String {
    let mut s = String::with_capacity(1024);
    let _ = writeln!(s, "# HELP transit_reflex_tick_total Current deterministic fixed-step simulation tick");
    let _ = writeln!(s, "# TYPE transit_reflex_tick_total counter");
    let _ = writeln!(s, "transit_reflex_tick_total {}", session.world.clock.tick);

    let _ = writeln!(s, "# HELP transit_reflex_distance_meters Distance traversed down the mag-rail corridor");
    let _ = writeln!(s, "# TYPE transit_reflex_distance_meters gauge");
    let _ = writeln!(s, "transit_reflex_distance_meters {:.3}", session.world.player.distance_m);

    let _ = writeln!(s, "# HELP transit_reflex_speed_mps Current runner forward speed in meters per second");
    let _ = writeln!(s, "# TYPE transit_reflex_speed_mps gauge");
    let _ = writeln!(s, "transit_reflex_speed_mps {:.3}", session.world.player.vel.z);

    let _ = writeln!(s, "# HELP transit_reflex_coins_collected_total Flux coins collected in current run");
    let _ = writeln!(s, "# TYPE transit_reflex_coins_collected_total counter");
    let _ = writeln!(s, "transit_reflex_coins_collected_total {}", session.world.player.coins_collected);

    let _ = writeln!(s, "# HELP transit_reflex_near_misses_total High-speed near misses recorded");
    let _ = writeln!(s, "# TYPE transit_reflex_near_misses_total counter");
    let _ = writeln!(s, "transit_reflex_near_misses_total {}", session.world.player.near_misses);

    let _ = writeln!(s, "# HELP transit_reflex_lifecycle_events_total Session pause, resume, disconnect, restart, restore counters");
    let _ = writeln!(s, "# TYPE transit_reflex_lifecycle_events_total counter");
    let _ = writeln!(s, "transit_reflex_lifecycle_events_total{{kind=\"pauses\"}} {}", session.counters.pauses);
    let _ = writeln!(s, "transit_reflex_lifecycle_events_total{{kind=\"resumes\"}} {}", session.counters.resumes);
    let _ = writeln!(s, "transit_reflex_lifecycle_events_total{{kind=\"disconnects\"}} {}", session.counters.disconnects);
    let _ = writeln!(s, "transit_reflex_lifecycle_events_total{{kind=\"restarts\"}} {}", session.counters.restarts);
    let _ = writeln!(s, "transit_reflex_lifecycle_events_total{{kind=\"restores\"}} {}", session.counters.restores);
    let _ = writeln!(s, "transit_reflex_lifecycle_events_total{{kind=\"deaths\"}} {}", session.counters.deaths);

    let _ = writeln!(s, "# HELP transit_reflex_agent_enabled Whether autonomous controller is driving inputs");
    let _ = writeln!(s, "# TYPE transit_reflex_agent_enabled gauge");
    let _ = writeln!(s, "transit_reflex_agent_enabled {}", if session.agent_enabled { 1 } else { 0 });

    s
}
