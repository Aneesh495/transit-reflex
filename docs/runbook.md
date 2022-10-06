# Operator Runbook

## Launching Arena and Live Modes

1. Start interactive `Arena` (human-in-the-loop by default, agent toggled with hotkey `G`):

```bash
./target/release/transit-reflex arena --host 127.0.0.1 --port 8787
```

2. Start autonomous `Live` mode (collector active at boot):

```bash
./target/release/transit-reflex live --host 127.0.0.1 --port 8787 --policy survive-collect
```

## Keyboard and Inspector Controls

- **`A` / `ArrowLeft`**: Lane Left
- **`D` / `ArrowRight`**: Lane Right
- **`W` / `ArrowUp` / `Space`**: Jump
- **`S` / `ArrowDown`**: Roll / Fast-fall
- **`P`**: Pause / Resume live stream
- **`R`**: Reset active seed run cleanly
- **`G`**: Toggle AI controller (`Tab` and `Shift+Tab` remain bound to native accessibility focus order)
- **`C`**: Capture camera mode switch (`Pursuit` / `Elevated Chase` / `Orbital`)

## Troubleshooting

- **Missing Web Bundle (`web/dist` error)**: Run `cd web && npm ci && npm run build`.
- **Offline Cargo Build**: Use `cargo test --offline --locked --release --workspace` when building without crates.io TLS access.
- **Checkpoint Rejected (`hash mismatch`)**: Only upload unmodified files exported from `/api/checkpoint/export` or `WorldCheckpoint::write_atomic`. Every tamper or truncation fails SHA-256 verification cleanly without corrupting session state.
- **External Target Requests**: Public gameplay portals and livestreams return HTTP `400` / `PublicPlayAutomationForbidden` by design (`docs/TARGETS.md`).
