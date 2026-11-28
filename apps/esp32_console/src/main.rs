//! CANOT ESP32-S3 Console firmware.
//!
//! Integrates `console_core`, `console_ui` (800×480 RGB565 double-buffered PSRAM),
//! `ws-esp32-s3-touch-lcd-5`, `TWAI0` @ 250 kbps, and internal 16 MiB SPI Flash
//! persistence (`sequential-storage` + `esp-storage`) with Core 1 DMA EOF safety.
//!
//! - Default build: boots to Boot Disclaimer in USB mode so `espflash` works over `/dev/ttyACM0`;
//!   tap **SIM: BOAT N2K**, **SIM: BATTERY**, or **START CAN BUS**.
//! - `--features auto-can`: switches CH422G `USB_SEL` to CAN automatically on cold boot
//!   and opens directly onto the Dashboard (`CAN READY`).

#![no_std]
#![no_main]

extern crate alloc;

mod storage;

use alloc::boxed::Box;
use core::sync::atomic::{AtomicU32, Ordering};

use console_core::{CanSimEngine, ConfigStore, ConsoleBusNode};
use console_ui::{ConsoleAction, ConsoleScreen, ConsoleUi, TouchEvent};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::{with_timeout, Duration, Instant, Timer};
use embedded_can::{Frame, Id};
use esp_backtrace as _;
use esp_hal::{
    rtc_cntl::SocResetReason,
    twai::{BaudRate, EspTwaiFrame, ExtendedId as HalExtendedId, TwaiConfiguration, TwaiMode, TwaiRx, TwaiTx},
};
use ws_esp32_s3_touch_lcd_5 as bsp;

esp_bootloader_esp_idf::esp_app_desc!();

/// Accumulated Core 0 busy microseconds inside the 1-second CPU telemetry window.
static CORE0_BUSY_US: AtomicU32 = AtomicU32::new(0);
static CAN_ERR_COUNT: AtomicU32 = AtomicU32::new(0);

const TOUCH_POLL_MS: u64 = 20;
const TELEMETRY_RENDER_MS: u64 = 1000;

#[derive(Copy, Clone)]
struct RxCanPacket {
    id: u32,
    is_ext: bool,
    len: usize,
    data: [u8; 8],
}

static RX_QUEUE: Channel<CriticalSectionRawMutex, RxCanPacket, 32> = Channel::new();

#[embassy_executor::task]
async fn can_rx_task(mut rx: TwaiRx<'static, esp_hal::Async>) {
    loop {
        match rx.receive_async().await {
            Ok(frame) => {
                let t0 = Instant::now();
                let (id, is_ext) = match frame.id() {
                    Id::Standard(s) => (s.as_raw() as u32, false),
                    Id::Extended(e) => (e.as_raw(), true),
                };
                let data = frame.data();
                let len = data.len().min(8);
                let mut pkt = RxCanPacket {
                    id,
                    is_ext,
                    len,
                    data: [0; 8],
                };
                pkt.data[..len].copy_from_slice(&data[..len]);
                let _ = RX_QUEUE.try_send(pkt);
                CORE0_BUSY_US.fetch_add(t0.elapsed().as_micros() as u32, Ordering::Relaxed);
            }
            Err(_) => {
                CAN_ERR_COUNT.fetch_add(1, Ordering::Relaxed);
                Timer::after(Duration::from_millis(50)).await;
            }
        }
    }
}

async fn enable_twai<'d>(
    board: &mut bsp::Board,
    spawner: &embassy_executor::Spawner,
    twai_res: &mut Option<(
        esp_hal::peripherals::TWAI0<'static>,
        esp_hal::peripherals::GPIO19<'static>,
        esp_hal::peripherals::GPIO20<'static>,
    )>,
) -> Option<TwaiTx<'static, esp_hal::Async>> {
    let (twai0, rx_pin, tx_pin) = twai_res.take()?;
    let _ = board.expander.set_usb_sel(true).await;
    let twai = TwaiConfiguration::new(twai0, rx_pin, tx_pin, BaudRate::B250K, TwaiMode::Normal)
        .into_async()
        .start();
    let (rx, tx) = twai.split();
    spawner.must_spawn(can_rx_task(rx));
    Some(tx)
}

async fn flush_can_tx(
    node: &mut ConsoleBusNode,
    can_tx: &mut Option<TwaiTx<'static, esp_hal::Async>>,
    sim: &mut CanSimEngine,
    sim_enabled: bool,
) {
    let tx_frames = node.drain_tx_frames();
    for f in tx_frames {
        let id = f.id();
        if sim_enabled {
            sim.handle_rx(id, f.data());
        }
        if let Some(tx) = can_tx.as_mut() {
            if let Some(eid) = HalExtendedId::new(id.as_raw()) {
                if let Some(twai_frame) = EspTwaiFrame::new(eid, f.data()) {
                    match with_timeout(Duration::from_millis(200), tx.transmit_async(&twai_frame))
                        .await
                    {
                        Ok(Ok(())) => {}
                        _ => {
                            node.err_count = node.err_count.wrapping_add(1);
                        }
                    }
                }
            }
        }
    }
}

#[esp_hal_embassy::main]
async fn main(spawner: embassy_executor::Spawner) {
    let auto_start_can = cfg!(feature = "auto-can")
        && esp_hal::system::reset_reason() != Some(SocResetReason::CoreSw);

    let peripherals = esp_hal::init(
        esp_hal::Config::default()
            .with_cpu_clock(esp_hal::clock::CpuClock::max())
            .with_psram(esp_hal::psram::PsramConfig {
                size: esp_hal::psram::PsramSize::Size(8 * 1024 * 1024),
                ..Default::default()
            }),
    );

    // 128 KiB internal SRAM heap for boxed app state + serde_json config serialization + sequential-storage scratch.
    esp_alloc::heap_allocator!(size: 128 * 1024);

    let timg0 = esp_hal::timer::timg::TimerGroup::new(peripherals.TIMG0);
    esp_hal_embassy::init(timg0.timer0);
    esp_println::logger::init_logger_from_env();

    log::info!("esp32_console: boot (auto_start_can={})", auto_start_can);

    // Load saved ConsoleConfig + TripAccumulators from internal SPI Flash BEFORE Core 1 DPI starts.
    let mut flash_store = ConfigStore::new(storage::EspFlashStorage::new());
    let mut config = Box::new(flash_store.load_console_config_or_default());
    let loaded_trips = flash_store.load_trip_or_default(0);

    let mut board = bsp::init(bsp::take_resources!(peripherals)).expect("board init");
    // Now Core 1's DMA bounce-buffer ISR is active; Flash operations mask out_eof cleanly.
    flash_store.backend_mut().set_core1_active(true);

    let mut twai_res = Some((peripherals.TWAI0, peripherals.GPIO19, peripherals.GPIO20));
    let mut can_tx: Option<TwaiTx<'static, esp_hal::Async>> = None;

    let mut node = Box::new(ConsoleBusNode::new(
        0x0042_0001,
        config.system.bus_mode,
        config.system.stale_timeout_ms,
    ));
    node.trips = loaded_trips;
    let mut sim = Box::new(CanSimEngine::new(config.system.active_profile));
    let mut sim_enabled = false;
    let mut ui = Box::new(ConsoleUi::new());

    if auto_start_can {
        can_tx = enable_twai(&mut board, &spawner, &mut twai_res).await;
        ui.can_active = can_tx.is_some();
        ui.screen = ConsoleScreen::Dashboard;
        ui.set_status("CAN READY (250K)");
    } else {
        ui.can_active = false;
        ui.set_status("USB READY (FLASH)");
    }

    // Prime BOTH PSRAM buffers with Screen 0 so incremental dirty tracking stays locked.
    let boot_ms = Instant::now().as_millis();
    ui.render_full(&mut board.framebuffer, &config, &node, boot_ms);
    board.framebuffer.flip();
    ui.render_full(&mut board.framebuffer, &config, &node, boot_ms);
    board.framebuffer.flip();

    let _ = bsp::BounceRing::take_isr_stats(1000);
    CORE0_BUSY_US.store(0, Ordering::Relaxed);
    let mut last_cpu_tick = Instant::now();
    let mut last_loop_ms = boot_ms;
    let mut last_render_ms = boot_ms;
    let mut last_render_duration_ms: u32 = 0;

    let mut was_pressed = false;
    let mut last_pt: (u16, u16) = (0, 0);
    let mut press_t0: Option<Instant> = None;

    loop {
        let loop_t0 = Instant::now();
        let now_ms = loop_t0.as_millis();
        let dt_ms = now_ms.saturating_sub(last_loop_ms);
        last_loop_ms = now_ms;

        // 1) Drain hardware TWAI RX frames
        let rx_errs = CAN_ERR_COUNT.swap(0, Ordering::Relaxed);
        if rx_errs > 0 {
            node.err_count = node.err_count.wrapping_add(rx_errs);
        }
        while let Ok(pkt) = RX_QUEUE.try_receive() {
            if pkt.is_ext {
                if let Some(eid) = embedded_can::ExtendedId::new(pkt.id) {
                    node.on_frame(eid, &pkt.data[..pkt.len], now_ms);
                }
            }
        }

        // 2) Step internal CAN simulator when active
        if sim_enabled {
            for f in sim.step(dt_ms) {
                node.on_frame(f.id(), f.data(), now_ms);
            }
        }

        // 3) Advance protocol node timers & trip integration
        node.tick(dt_ms, now_ms);

        // 4) Poll GT911 touchscreen with Pressed / Held / Released transitions
        let prev_screen = ui.screen;
        let prev_dirty_gen = ui.dirty.generation;
        let mut touch_action = ConsoleAction::None;
        match board.touch.poll().await {
            Ok(Some(pt)) => {
                let xy = (pt.x, pt.y);
                if !was_pressed {
                    press_t0 = Some(loop_t0);
                    touch_action =
                        ui.handle_touch(&mut config, &mut node, now_ms, TouchEvent::Pressed(xy.0, xy.1));
                    was_pressed = true;
                    last_pt = xy;
                } else if last_pt != xy {
                    touch_action =
                        ui.handle_touch(&mut config, &mut node, now_ms, TouchEvent::Held(xy.0, xy.1));
                    last_pt = xy;
                }
            }
            Ok(None) => {
                if was_pressed {
                    was_pressed = false;
                    touch_action = ui.handle_touch(
                        &mut config,
                        &mut node,
                        now_ms,
                        TouchEvent::Released(last_pt.0, last_pt.1),
                    );
                }
            }
            Err(bsp::gt911::Error::NotReady) | Err(_) => {}
        }

        match touch_action {
            ConsoleAction::None => {}
            ConsoleAction::StartSim(profile) => {
                sim.set_mode(profile);
                sim_enabled = true;
            }
            ConsoleAction::StartCan => {
                sim_enabled = false;
                if can_tx.is_none() {
                    can_tx = enable_twai(&mut board, &spawner, &mut twai_res).await;
                }
                ui.can_active = can_tx.is_some();
            }
            ConsoleAction::SaveConfig => {
                let _ = flash_store.save_console_config(&config);
                let _ = flash_store.save_trip(&mut node.trips, now_ms);
                log::info!("flash: saved config");
            }
            ConsoleAction::FlushTx => {
                flush_can_tx(&mut node, &mut can_tx, &mut sim, sim_enabled).await;
            }
            ConsoleAction::RebootToUsbFlash => {
                let _ = flash_store.save_console_config(&config);
                let _ = flash_store.save_trip(&mut node.trips, now_ms);
                let _ = board.expander.set_usb_sel(false).await;
                Timer::after(Duration::from_millis(50)).await;
                esp_hal::system::software_reset();
            }
        }

        // Flush any periodic protocol replies (Address Claim / Product Info / Reset)
        flush_can_tx(&mut node, &mut can_tx, &mut sim, sim_enabled).await;

        // Wear-leveled trip accumulator persistence check (>= 60 s & threshold delta)
        if node.trips.should_persist(now_ms) {
            let _ = flash_store.save_trip(&mut node.trips, now_ms);
        }

        // Render immediately on touch actions/screen transitions or at 1 Hz for telemetry.
        let telemetry_due = now_ms.saturating_sub(last_render_ms) >= TELEMETRY_RENDER_MS;
        let interactive_change = touch_action != ConsoleAction::None
            || ui.screen != prev_screen
            || ui.dirty.generation != prev_dirty_gen;
        let render_now = interactive_change || telemetry_due;

        if render_now {
            let rt0 = Instant::now();
            if ui.render_frame(&mut board.framebuffer, &config, &node, now_ms) {
                board.framebuffer.flip();
                last_render_duration_ms = rt0.elapsed().as_millis() as u32;
            }
            if interactive_change {
                let total_ms = press_t0
                    .take()
                    .map_or(last_render_duration_ms, |t0| t0.elapsed().as_millis() as u32);
                log::info!(
                    "touch: screen={:?} action={:?} render={} ms total={} ms",
                    ui.screen,
                    touch_action,
                    last_render_duration_ms,
                    total_ms
                );
            }
            last_render_ms = Instant::now().as_millis();
        }

        // 1-second CPU0 / Core 1 ISR headroom telemetry log
        let elapsed_ms = last_cpu_tick.elapsed().as_millis() as u32;
        if elapsed_ms >= 1000 {
            last_cpu_tick = Instant::now();
            let busy_us = CORE0_BUSY_US.swap(0, Ordering::Relaxed);
            let st_isr = bsp::BounceRing::take_isr_stats(elapsed_ms);

            let core0_tenths = ((busy_us / elapsed_ms)
                + if st_isr.core == 0 {
                    st_isr.cpu_pct * 10
                } else {
                    0
                })
            .min(1000) as u16;
            let core1_pct = if st_isr.core == 1 {
                st_isr.cpu_pct.min(100) as u8
            } else {
                0
            };

            log::info!(
                "cpu: core0={}.{}% ({} us/{} ms) | core1={}% (isr core {}: {} fires, avg={} us, max={} us) | render={} ms | rx={} tx={}",
                core0_tenths / 10,
                core0_tenths % 10,
                busy_us,
                elapsed_ms,
                core1_pct,
                st_isr.core,
                st_isr.fires,
                st_isr.avg_us,
                st_isr.max_us,
                last_render_duration_ms,
                node.rx_count,
                node.tx_count
            );
        }

        CORE0_BUSY_US.fetch_add(loop_t0.elapsed().as_micros() as u32, Ordering::Relaxed);
        Timer::after(Duration::from_millis(TOUCH_POLL_MS)).await;
    }
}
