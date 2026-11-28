use std::path::PathBuf;
use std::time::{Duration, Instant};

use clap::{Parser, ValueEnum};
use console_core::AppProfile;
use console_sim::{run_headless_suite, SimSession};
use console_ui::TouchEvent;
use embedded_graphics_simulator::{OutputSettingsBuilder, SimulatorEvent, Window};

#[derive(Copy, Clone, Debug, ValueEnum)]
enum ProfileArg {
    Boat,
    Battery,
}

#[derive(Parser, Debug)]
#[command(about = "CANOT PC console simulator (interactive SDL2/Wayland + SocketCAN + headless PNG suite)")]
struct Args {
    /// SocketCAN interface name used when tapping START CAN BUS
    #[arg(long, default_value = "vcan0")]
    iface: String,

    /// Run scripted headless PNG export and dirty-rect equivalence benchmark
    #[arg(long)]
    headless: bool,

    /// Output directory for headless PNG snapshots
    #[arg(long, default_value = "snapshots")]
    out: PathBuf,

    /// Directory for persisted JSON config/trip state
    #[arg(long, default_value = "/tmp/canot_console_sim_state")]
    state_dir: PathBuf,

    /// Default boot profile when no saved state exists
    #[arg(long, value_enum, default_value_t = ProfileArg::Boat)]
    profile: ProfileArg,
}

fn main() {
    let args = Args::parse();

    if args.headless {
        let report = run_headless_suite(&args.out, &args.state_dir);
        println!("| Suite | Boot Full (KB) | Avg Frame (KB) | Peak Frame (KB) | Buf A Equiv | Buf B Equiv |");
        println!("| :--- | ---: | ---: | ---: | ---: | ---: |");
        println!(
            "| Numeric Tiles (Boat P1) | {:.1} | {:.1} | {:.1} | {:.2}% | {:.2}% |",
            report.boot_full_kb,
            report.numeric_avg_kb,
            report.numeric_peak_kb,
            report.numeric_buf_a_equiv_pct,
            report.numeric_buf_b_equiv_pct
        );
        println!(
            "| ArcDial + BarGauge Tiles | {:.1} | {:.1} | {:.1} | {:.2}% | {:.2}% |",
            report.boot_full_kb,
            report.dial_avg_kb,
            report.dial_peak_kb,
            report.dial_buf_a_equiv_pct,
            report.dial_buf_b_equiv_pct
        );
        println!(
            "Checks: persisted_widgets={} tx_reset={} usb_flash={}",
            report.persisted_widgets_ok, report.tx_charge_reset_sent, report.usb_flash_requested
        );
        return;
    }

    let profile = match args.profile {
        ProfileArg::Boat => AppProfile::Boat,
        ProfileArg::Battery => AppProfile::BatteryMonitor,
    };
    let mut session = SimSession::new(profile, Some(&args.state_dir), Some(args.iface));
    let out_settings = OutputSettingsBuilder::new().scale(1).build();
    let mut window = Window::new("CANOT Marine & Battery Console Simulator (800x480)", &out_settings);
    let mut mouse_down = false;
    let mut last_tick = Instant::now();

    'running: loop {
        window.update(session.display.front_buf());
        for ev in window.events() {
            match ev {
                SimulatorEvent::Quit => break 'running,
                SimulatorEvent::MouseButtonDown { point, .. } => {
                    mouse_down = true;
                    let x = point.x.clamp(0, 799) as u16;
                    let y = point.y.clamp(0, 479) as u16;
                    session.process_touch(TouchEvent::Pressed(x, y));
                }
                SimulatorEvent::MouseMove { point } if mouse_down => {
                    let x = point.x.clamp(0, 799) as u16;
                    let y = point.y.clamp(0, 479) as u16;
                    session.process_touch(TouchEvent::Held(x, y));
                }
                SimulatorEvent::MouseButtonUp { point, .. } => {
                    mouse_down = false;
                    let x = point.x.clamp(0, 799) as u16;
                    let y = point.y.clamp(0, 479) as u16;
                    session.process_touch(TouchEvent::Released(x, y));
                }
                _ => {}
            }
        }

        let elapsed = last_tick.elapsed().as_millis() as u64;
        if elapsed >= 50 {
            last_tick = Instant::now();
            session.tick(elapsed.min(250));
        } else {
            session.render_frame();
        }
        std::thread::sleep(Duration::from_millis(16));
    }
}
