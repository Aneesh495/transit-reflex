# ADR-010: Custom RFC6455 WebSocket + HTTP/1.1 Server Without Unaudited Async Bloat

- Status: Accepted
- Date: 2026-12-06

## Context

Integrating a large web framework and async runtime adds significant supply-chain surface area and slows offline `--locked` compilation. Meanwhile, the real-time 60 Hz Arena/Live server requires low-latency WebSocket frame broadcasts alongside REST inspection endpoints (`/api/state`, `/api/review`, `/api/compare`, `/api/checkpoint/*`, `/metrics`).

## Decision

`crates/tr-server` implements a compact, zero-framework HTTP/1.1 + RFC6455 WebSocket server over `std::net` + `sha2` (`http.rs`, `ws.rs`), paired with a bounded ring `CollisionReviewBuffer`, atomic JSONL `SessionTraceRecorder`, Prometheus exporter (`metrics_prom.rs`), and detailed cadence diagnostics (`health_diagnostics.rs`).

## Consequences

1. Clean compilation in offline `--locked` CI environments without network dependency downloads.
2. Verified exact RFC6455 accept-key handshake and non-blocking 60 Hz state telemetry streaming.
3. Bounded memory footprint under long continuous soak sessions.
