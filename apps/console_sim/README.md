# console_sim

PC simulator (SDL2/Wayland interactive window + SocketCAN `vcan0`/`can0` client) and automated headless PNG snapshot + double-buffered PSRAM equivalence test harness for `console_ui` + `console_core`.

## Headless Tests & Snapshots
```sh
cd /home/cschuhen/rust/canot/apps/console_sim
cargo test --release
cargo run --release -- --headless --out ./snapshots
```

## Interactive Mode
```sh
cargo run --release -- --iface vcan0 --state-dir ./sim_state
```
