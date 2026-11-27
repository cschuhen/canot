//! CANOT ESP32-S3 Console application.
//!
//! Brings up the Waveshare ESP32-S3-Touch-LCD-5 display + GT911 touch,
//! and supports 250 kbit/s `TWAI0` (`GPIO19` = RX, `GPIO20` = TX).
//!
//! - Default build: boots in USB mode so `espflash` works over `/dev/ttyACM0`;
//!   tap **START CAN** on screen to switch CH422G `USB_SEL` to CAN.
//! - `--features auto-can`: switches `USB_SEL` to CAN automatically on boot.

#![no_std]
#![no_main]

extern crate alloc;

mod ui;

use core::sync::atomic::{AtomicU32, Ordering};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    channel::Channel,
    mutex::Mutex,
};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embedded_can::{Frame, Id};
use esp_backtrace as _;
use esp_hal::{
    rtc_cntl::SocResetReason,
    twai::{BaudRate, EspTwaiFrame, StandardId, TwaiConfiguration, TwaiMode, TwaiRx, TwaiTx},
};
use ws_esp32_s3_touch_lcd_5 as bsp;

esp_bootloader_esp_idf::esp_app_desc!();

/// Accumulated active Core 0 microseconds within the current 1-second window.
static CORE0_BUSY_US: AtomicU32 = AtomicU32::new(0);

/// Shared CAN telemetry state updated by the RX task and read by the UI loop.
static CAN_STATE: Mutex<CriticalSectionRawMutex, ui::ConsoleState> =
    Mutex::new(ui::ConsoleState {
        can_active: false,
        can_rx_count: 0,
        can_tx_count: 0,
        can_err_count: 0,
        last_can_id: None,
        last_can_ext: false,
        last_can_dlc: 0,
        last_can_data: [0; 8],
        last_touch: None,
        core0_tenths: 0,
        core1_pct: 0,
        status_msg: "BOOTING",
    });

/// Wake signal to trigger a UI redraw when a CAN frame arrives.
static UI_DIRTY: Channel<CriticalSectionRawMutex, (), 4> = Channel::new();

#[inline]
fn mark_dirty(cur: &mut ui::Dirty, next: &mut ui::Dirty, flags: ui::Dirty) {
    cur.merge(flags);
    next.merge(flags);
}

#[embassy_executor::task]
async fn can_rx_task(mut rx: TwaiRx<'static, esp_hal::Async>) {
    loop {
        match rx.receive_async().await {
            Ok(frame) => {
                let t0 = Instant::now();
                let mut st = CAN_STATE.lock().await;
                st.can_rx_count = st.can_rx_count.wrapping_add(1);
                match frame.id() {
                    Id::Standard(std_id) => {
                        st.last_can_id = Some(std_id.as_raw() as u32);
                        st.last_can_ext = false;
                    }
                    Id::Extended(ext_id) => {
                        st.last_can_id = Some(ext_id.as_raw());
                        st.last_can_ext = true;
                    }
                }
                let data = frame.data();
                st.last_can_dlc = data.len() as u8;
                st.last_can_data = [0; 8];
                let n = data.len().min(8);
                st.last_can_data[..n].copy_from_slice(&data[..n]);
                st.status_msg = "CAN RX";
                drop(st);
                let _ = UI_DIRTY.try_send(());
                CORE0_BUSY_US.fetch_add(t0.elapsed().as_micros() as u32, Ordering::Relaxed);
            }
            Err(_) => {
                let t0 = Instant::now();
                let mut st = CAN_STATE.lock().await;
                st.can_err_count = st.can_err_count.wrapping_add(1);
                st.status_msg = "CAN RX ERR";
                drop(st);
                let _ = UI_DIRTY.try_send(());
                CORE0_BUSY_US.fetch_add(t0.elapsed().as_micros() as u32, Ordering::Relaxed);
                Timer::after(Duration::from_millis(50)).await;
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

    esp_alloc::heap_allocator!(size: 64 * 1024);

    let timg0 = esp_hal::timer::timg::TimerGroup::new(peripherals.TIMG0);
    esp_hal_embassy::init(timg0.timer0);
    esp_println::logger::init_logger_from_env();

    log::info!("esp32_console: boot (auto_start_can={})", auto_start_can);
    let mut board = bsp::init(bsp::take_resources!(peripherals)).expect("board init");

    let mut twai_res = Some((peripherals.TWAI0, peripherals.GPIO19, peripherals.GPIO20));
    let mut can_tx: Option<TwaiTx<'static, esp_hal::Async>> = None;

    if !auto_start_can {
        log::info!("esp32_console: USB mode active — tap START CAN to enable 250 kbps CAN");
        let mut st = CAN_STATE.lock().await;
        st.can_active = false;
        st.status_msg = "USB READY (FLASH)";
    } else if let Some((twai0, rx_pin, tx_pin)) = twai_res.take() {
        let _ = board.expander.set_usb_sel(true).await;
        let twai = TwaiConfiguration::new(
            twai0,
            rx_pin,
            tx_pin,
            BaudRate::B250K,
            TwaiMode::Normal,
        )
        .into_async()
        .start();
        let (rx, tx) = twai.split();
        spawner.must_spawn(can_rx_task(rx));
        can_tx = Some(tx);

        let mut st = CAN_STATE.lock().await;
        st.can_active = true;
        st.status_msg = "CAN READY";
    }

    // Render full chrome into both PSRAM buffers at boot so runtime updates only
    // need small dirty-rectangle writes.
    let snap = *CAN_STATE.lock().await;
    ui::render_full(&mut board.framebuffer, &snap, None);
    ui::render_full(&mut board.framebuffer, &snap, None);

    let _ = bsp::BounceRing::take_isr_stats(1000);
    CORE0_BUSY_US.store(0, Ordering::Relaxed);
    let mut last_cpu_tick = Instant::now();

    let mut dirty_cur = ui::Dirty::default();
    let mut dirty_next = ui::Dirty::default();

    let mut was_pressed = false;
    let mut last_pt: Option<(u16, u16)> = None;
    let mut ping_seq: u8 = 0;

    loop {
        let loop_t0 = Instant::now();
        if UI_DIRTY.try_receive().is_ok() {
            mark_dirty(
                &mut dirty_cur,
                &mut dirty_next,
                ui::Dirty {
                    can: true,
                    touch: true,
                    ..Default::default()
                },
            );
        }
        let mut active_btn = None;

        match board.touch.poll().await {
            Ok(Some(pt)) => {
                let xy = (pt.x, pt.y);
                let action = ui::hit_test(pt.x, pt.y);
                active_btn = action;

                if last_pt != Some(xy) {
                    let mut st = CAN_STATE.lock().await;
                    st.last_touch = Some(xy);
                    last_pt = Some(xy);
                    mark_dirty(
                        &mut dirty_cur,
                        &mut dirty_next,
                        ui::Dirty {
                            touch: true,
                            ..Default::default()
                        },
                    );
                }

                // Trigger button action on rising edge (new press)
                if !was_pressed {
                    mark_dirty(
                        &mut dirty_cur,
                        &mut dirty_next,
                        ui::Dirty {
                            buttons: true,
                            ..Default::default()
                        },
                    );
                    if let Some(act) = action {
                        match act {
                            ui::Action::SendPing => {
                                if let Some(tx) = can_tx.as_mut() {
                                    ping_seq = ping_seq.wrapping_add(1);
                                    let payload = [0xCA, 0xFE, 0x00, ping_seq];
                                    if let Some(frame) = EspTwaiFrame::new(
                                        StandardId::new(0x123).unwrap(),
                                        &payload,
                                    ) {
                                        let res = with_timeout(
                                            Duration::from_millis(200),
                                            tx.transmit_async(&frame),
                                        )
                                        .await;
                                        let mut st = CAN_STATE.lock().await;
                                        match res {
                                            Ok(Ok(())) => {
                                                st.can_tx_count = st.can_tx_count.wrapping_add(1);
                                                st.status_msg = "PING SENT";
                                            }
                                            Ok(Err(_)) => {
                                                st.can_err_count = st.can_err_count.wrapping_add(1);
                                                st.status_msg = "TX ERR";
                                            }
                                            Err(_) => {
                                                st.can_err_count = st.can_err_count.wrapping_add(1);
                                                st.status_msg = "TX TIMEOUT (NO ACK)";
                                            }
                                        }
                                    }
                                } else {
                                    let mut st = CAN_STATE.lock().await;
                                    st.status_msg = "CAN OFF (USB MODE)";
                                }
                                mark_dirty(
                                    &mut dirty_cur,
                                    &mut dirty_next,
                                    ui::Dirty {
                                        can: true,
                                        touch: true,
                                        ..Default::default()
                                    },
                                );
                            }
                            ui::Action::ResetStats => {
                                let mut st = CAN_STATE.lock().await;
                                st.can_rx_count = 0;
                                st.can_tx_count = 0;
                                st.can_err_count = 0;
                                st.last_can_id = None;
                                st.status_msg = "CLEARED";
                                mark_dirty(
                                    &mut dirty_cur,
                                    &mut dirty_next,
                                    ui::Dirty {
                                        can: true,
                                        touch: true,
                                        ..Default::default()
                                    },
                                );
                            }
                            ui::Action::UsbReboot => {
                                if can_tx.is_some() {
                                    let _ = board.expander.set_usb_sel(false).await;
                                    Timer::after(Duration::from_millis(50)).await;
                                    esp_hal::system::software_reset();
                                } else if let Some((twai0, rx_pin, tx_pin)) = twai_res.take() {
                                    let _ = board.expander.set_usb_sel(true).await;
                                    let twai = TwaiConfiguration::new(
                                        twai0,
                                        rx_pin,
                                        tx_pin,
                                        BaudRate::B250K,
                                        TwaiMode::Normal,
                                    )
                                    .into_async()
                                    .start();
                                    let (rx, tx) = twai.split();
                                    spawner.must_spawn(can_rx_task(rx));
                                    can_tx = Some(tx);

                                    let mut st = CAN_STATE.lock().await;
                                    st.can_active = true;
                                    st.status_msg = "CAN READY";
                                    mark_dirty(
                                        &mut dirty_cur,
                                        &mut dirty_next,
                                        ui::Dirty {
                                            header: true,
                                            touch: true,
                                            buttons: true,
                                            ..Default::default()
                                        },
                                    );
                                }
                            }
                        }
                    }
                }
                was_pressed = true;
            }
            Ok(None) => {
                if was_pressed {
                    was_pressed = false;
                    mark_dirty(
                        &mut dirty_cur,
                        &mut dirty_next,
                        ui::Dirty {
                            buttons: true,
                            ..Default::default()
                        },
                    );
                }
            }
            Err(bsp::gt911::Error::NotReady) => {}
            Err(_) => {}
        }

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
                "cpu: core0={}.{}% ({} us/{} ms) | core1={}% (isr core {}: {} fires, avg={} us, max={} us)",
                core0_tenths / 10,
                core0_tenths % 10,
                busy_us,
                elapsed_ms,
                core1_pct,
                st_isr.core,
                st_isr.fires,
                st_isr.avg_us,
                st_isr.max_us
            );

            let mut st = CAN_STATE.lock().await;
            if st.core0_tenths != core0_tenths || st.core1_pct != core1_pct {
                st.core0_tenths = core0_tenths;
                st.core1_pct = core1_pct;
                mark_dirty(
                    &mut dirty_cur,
                    &mut dirty_next,
                    ui::Dirty {
                        cpu: true,
                        ..Default::default()
                    },
                );
            }
        }

        if dirty_cur.any() {
            let snap = *CAN_STATE.lock().await;
            ui::render_dirty(&mut board.framebuffer, &snap, active_btn, dirty_cur);
            dirty_cur = dirty_next;
            dirty_next = ui::Dirty::default();
        }

        CORE0_BUSY_US.fetch_add(loop_t0.elapsed().as_micros() as u32, Ordering::Relaxed);
        Timer::after(Duration::from_millis(25)).await;
    }
}
