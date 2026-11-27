# `console_core`

`#![no_std]` core state, protocol engine, signal cache, derived calculators, persistence schema, and built-in CAN simulator shared by `esp32_console`, `console_sim`, and `can_sim_cli`.

## Features

- `alloc` — Enables `no_std` JSON serialization/deserialization (`serde_json` with `alloc`)
- `std` — Enables `StdFsStore` host filesystem persistence in addition to `alloc`

## Modules

- `signal_cache` — Latest decoded SI values keyed by `(SignalId, instance, optional source)` with staleness tracking
- `derived` — Typed calculators (`FuelEconomy`, `DcPower`, `NetBankCurrent`, `NetBankPower`) and persistent, user-resettable `TripAccumulators`
- `config` — Spanning grid `PageConfig`, `TileConfig`, `SystemConfig`, `ConsoleConfig`, and default Boat / Battery Monitor layouts
- `persistence` — `StorageBackend` trait and JSON config/trip load/save helpers (`StdFsStore` on `std`)
- `n2k_node` — Hardware-agnostic J1939/NMEA2000 node (`Active` / `ListenOnly`), Fast-Packet/TP reassembly, Address Claim / Product Info / ISO Request responder, and Battery Monitor reset TX
- `sim` — Dual-mode `CanSimEngine` generating Boat NMEA2000 and Battery Monitor CAN traffic

## Checks

```sh
cargo test --features std
cargo check --target thumbv7m-none-eabi --features alloc
source ~/export-esp.sh && cargo +esp check -Z build-std=core,alloc --target xtensa-esp32s3-none-elf --features alloc
```
