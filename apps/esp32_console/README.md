# esp32_console

CANOT marine & battery touchscreen console firmware for the **Waveshare ESP32-S3-Touch-LCD-5** (800×480 RGB565 IPS + GT911 capacitive touch + CH422G I/O expander + 250 kbit/s `TWAI0` + 16 MiB SPI Flash persistence).

## Architecture & Features

- **Core & UI (`console_core` + `console_ui`):**
  - 2-frame dirty-rect `embedded-graphics` + `u8g2-fonts` + `embedded-iconoir` UI running over double-buffered 8 MiB Octal PSRAM (`ws-esp32-s3-touch-lcd-5`).
  - Dual-mode **Boot Disclaimer** (`SIM: BOAT N2K`, `SIM: BATTERY`, or `START CAN BUS`).
  - Runtime spanning grid (`4×3` `NumericCard`, `BarGauge`, `ArcDial`), Page/Tile Editor, 5-group Signal Picker, Unit Presets (`Metric AU` / `Nautical` / `Imperial`) + per-category overrides, Bus/Profile/Trip management, Battery Monitor charge-reset confirmation (`PGN 0x00CB00`), and USB Flash reboot modal.
- **Persistent Storage (`src/storage.rs`):**
  - Pure-Rust wear-leveled `sequential-storage` over 256 KiB at `0x00FB_0000..0x00FF_0000` (strictly after the default 16 MiB `factory` partition) via `esp-storage::FlashStorage`.
  - Saves `config/system.json`, `config/units.json`, `config/pages.json`, and wear-leveled `state/trip.json` atomically (`#0..#n` chunks + `#meta` commit key).
  - Masks Core 1's `DMA_OUT_CH0` `out_eof` interrupt (`2 ms` settle) before Flash reads/writes/erases so Core 1 never contends with MSPI cache lockouts.
- **USB vs CAN (`--features auto-can`):**
  - **Default build:** boots on `BootDisclaimer` with `USB_SEL = false` so `espflash` and USB serial logs work on `/dev/ttyACM0`. Tapping **START CAN BUS** flips `USB_SEL = true` and starts `TWAI0` @ 250 kbps.
  - **`--features auto-can`:** enables CAN immediately on cold boot and opens the Dashboard directly (`ConsoleScreen::UsbFlashConfirm` flips `USB_SEL = false` and performs `software_reset()` so `espflash` can reconnect without hardware buttons).

## Build & Flash

Requires the Espressif Rust toolchain (`source ~/export-esp.sh`) and `espflash`:

```sh
source /home/cschuhen/export-esp.sh
cd /home/cschuhen/rust/canot/apps/esp32_console

# Default (USB-ready boot with SIM + START CAN buttons):
cargo +esp build --release
cargo +esp run --release

# Standalone CAN deployment (auto-starts TWAI0 on cold boot):
cargo +esp build --release --features auto-can
cargo +esp run --release --features auto-can
```
