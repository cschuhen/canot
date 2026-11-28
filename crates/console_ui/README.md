# console_ui

`#![no_std]` touchscreen UI crate for the CANOT marine & battery instrument console (`800×480` RGB565 double-buffered PSRAM).

Built on the **A1** stack (`embedded-graphics 0.8` + `u8g2-fonts 0.8` + `embedded-iconoir 0.2.3`) with 2-frame sub-rectangle dirty tracking (`DoubleBufferDirty`).

## Verification
```sh
cd /home/cschuhen/rust/canot/crates/console_ui
cargo check --offline
cargo check --offline --target thumbv7m-none-eabi
source /home/cschuhen/export-esp.sh && cargo +esp check --offline --target xtensa-esp32s3-none-elf
```
