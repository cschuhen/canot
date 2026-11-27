# esp32_console

CANOT touchscreen console firmware for the **Waveshare ESP32-S3-Touch-LCD-5** (800×480 RGB565 IPS + GT911 capacitive touch + CH422G I/O expander + 250 kbit/s CAN/TWAI).

## Features

- **Display & Touch:** Uses `ws-esp32-s3-touch-lcd-5` (double-buffered Octal PSRAM framebuffer, DRAM GDMA bounce-buffer ring, `embedded-graphics` `DrawTarget`, and async GT911 touch polling).
- **Placeholder Dashboard UI (`src/ui.rs`):**
  - Header bar with CAN bus bitrate status (`250 kbps`).
  - Live CAN RX/TX frame counters and last received CAN ID / payload hex readout.
  - Last touch `(x, y)` readout.
  - Touch buttons: **SEND PING** (transmits a test CAN frame `0x123`), **RESET STATS**, and **BLINK BL** (tests CH422G backlight control).
- **CAN Interface (`TWAI0` @ 250 kbit/s):**
  - Switches CH422G `USB_SEL` (`EXIO5`) to CAN mode (`board.expander.set_usb_sel(true).await`).
  - Runs `esp_hal::twai` in async mode (`GPIO19` = `CAN_RX`, `GPIO20` = `CAN_TX`, `BaudRate::B250K`, `TwaiMode::Normal`).

> **Note on USB vs CAN:** On the Waveshare ESP32-S3-Touch-LCD-5, `GPIO19`/`GPIO20` are muxed between USB-Serial-JTAG and the CAN transceiver via CH422G `USB_SEL` (`EXIO5`). Once the firmware switches `USB_SEL` to CAN, the USB-Serial-JTAG console disconnects. Hold the **BOOT** button while pressing **RESET** if you need to re-enter ROM download mode for flashing.

## Build & Flash

Requires the Espressif Rust toolchain (`espup install`) and `espflash`.

```sh
cd ~/rust/canot/apps/esp32_console
cargo +esp build --release
cargo +esp run --release
```

### Local BSP Development

By default, `Cargo.toml` pulls `ws-esp32-s3-touch-lcd-5` from GitHub. To build against a local checkout without pushing, uncomment the `path = "../../../esp32-touch-5/crates/ws-esp32-s3-touch-lcd-5"` line in `Cargo.toml` (and comment out the `git` line), or pass a Cargo patch override on the command line:

```sh
cargo +esp build --release \
  --config 'patch."https://github.com/cschuhen/ESP32-S3-Touch-LCD-5.git".ws-esp32-s3-touch-lcd-5.path="../../../esp32-touch-5/crates/ws-esp32-s3-touch-lcd-5"'
```
