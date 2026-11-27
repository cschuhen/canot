use std::time::Duration;

use clap::{Parser, ValueEnum};
use console_core::{CanSimEngine, SimMode};
use socketcan::{CanDataFrame, CanFrame, CanSocket, EmbeddedFrame, Id, Socket};

#[derive(Copy, Clone, Debug, ValueEnum)]
enum CliMode {
    Boat,
    Battery,
}

#[derive(Parser, Debug)]
#[command(about = "CANOT SocketCAN simulator (Boat NMEA2000 & Battery Monitor)")]
struct Args {
    /// SocketCAN interface name (e.g. vcan0 or can0)
    #[arg(long, default_value = "vcan0")]
    iface: String,

    /// Simulation profile
    #[arg(long, value_enum, default_value_t = CliMode::Boat)]
    mode: CliMode,

    /// Simulation step rate in Hz
    #[arg(long, default_value_t = 10)]
    rate_hz: u64,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = Args::parse();
    let sock = CanSocket::open(&args.iface)?;
    sock.set_nonblocking(true)?;

    let sim_mode = match args.mode {
        CliMode::Boat => SimMode::Boat,
        CliMode::Battery => SimMode::BatteryMonitor,
    };
    let mut sim = CanSimEngine::new(sim_mode);
    let step_ms = (1000 / args.rate_hz.max(1)).max(10);

    println!(
        "can_sim_cli: streaming {:?} traffic onto '{}' every {} ms (Ctrl+C to stop)",
        args.mode, args.iface, step_ms
    );

    loop {
        // Drain incoming commands (e.g. Battery Monitor charge-reset frames)
        while let Ok(frame) = sock.read_frame() {
            if let CanFrame::Data(df) = frame {
                if let Id::Extended(eid) = df.id() {
                    if let Some(ec_id) = embedded_can::ExtendedId::new(eid.as_raw()) {
                        sim.handle_rx(ec_id, df.data());
                    }
                }
            }
        }

        for f in sim.step(step_ms) {
            if let Some(eid) = socketcan::ExtendedId::new(f.id().as_raw()) {
                if let Some(df) = CanDataFrame::new(Id::Extended(eid), f.data()) {
                    let _ = sock.write_frame(&df);
                }
            }
        }

        std::thread::sleep(Duration::from_millis(step_ms));
    }
}
