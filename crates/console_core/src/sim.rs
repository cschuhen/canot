use embedded_can::ExtendedId;
use j1939_async::can::{new_id, Frame, Id};
use j1939_async::name::Name;
use j1939_async::pgn;
use j1939_async::process_data::{
    Command, ProcessData, DDI_PROP_CURRENT, DDI_PROP_TOTAL_CHARGE, DDI_PROP_VOLTAGE,
};
use j1939_async::transport::encode_fast_packet;

use crate::config::AppProfile;

pub type SimMode = AppProfile;

/// Built-in dual-mode CAN frame generator (no_std) for Boat NMEA2000 and Battery Monitor.
pub struct CanSimEngine {
    pub mode: SimMode,
    time_ms: u64,
    fast_tick_acc_ms: u64,
    slow_tick_acc_ms: u64,
    fp_seq: u8,
    announced: bool,
    // Battery monitor simulated state per element (10=Solar, 11=House, 12=Aux, 13=Load)
    charge_uah: [i64; 4],
    engine_hours_s: f64,
    fuel_level_pct: f64,
}

impl CanSimEngine {
    pub const fn new(mode: SimMode) -> Self {
        Self {
            mode,
            time_ms: 0,
            fast_tick_acc_ms: 0,
            slow_tick_acc_ms: 0,
            fp_seq: 0,
            announced: false,
            charge_uah: [42_500_000, 125_000_000, 88_000_000, -18_500_000],
            engine_hours_s: 124.5 * 3600.0,
            fuel_level_pct: 74.0,
        }
    }

    pub fn set_mode(&mut self, mode: SimMode) {
        if self.mode != mode {
            self.mode = mode;
            self.announced = false;
            self.fast_tick_acc_ms = 0;
            self.slow_tick_acc_ms = 0;
        }
    }

    /// Handle incoming frames from the console (e.g., Battery Monitor charge reset).
    pub fn handle_rx(&mut self, id: ExtendedId, data: &[u8]) {
        if id.pgn() == pgn::PROCESS_DATA {
            if let Some(pd) = ProcessData::from_data(data) {
                if (pd.command == Command::Value || pd.command == Command::SetValueWithAcknowledgment)
                    && pd.ddi == DDI_PROP_TOTAL_CHARGE
                    && (10..=13).contains(&pd.element_number)
                {
                    let idx = (pd.element_number - 10) as usize;
                    self.charge_uah[idx] = pd.value as i64;
                }
            }
        }
    }

    /// Advance simulation by `dt_ms` and return CAN frames to emit.
    pub fn step(&mut self, dt_ms: u64) -> heapless::Vec<Frame, 32> {
        let mut out = heapless::Vec::new();
        self.time_ms = self.time_ms.wrapping_add(dt_ms);
        self.fast_tick_acc_ms += dt_ms;
        self.slow_tick_acc_ms += dt_ms;

        if !self.announced {
            self.announced = true;
            if self.mode == SimMode::Boat {
                self.emit_boat_claims(&mut out);
            } else {
                self.emit_claim(&mut out, 0x90, 4, 2100);
            }
        }

        // 100 ms cadence: rapid engine / nav / battery updates
        if self.fast_tick_acc_ms >= 100 {
            let step_ms = self.fast_tick_acc_ms;
            self.fast_tick_acc_ms = 0;
            match self.mode {
                SimMode::Boat => self.step_boat_fast(&mut out, step_ms),
                SimMode::BatteryMonitor => self.step_battery(&mut out, step_ms),
            }
        }

        // 1000 ms cadence: slow dynamic PGNs (127489, 127505, 129029, 130312)
        if self.slow_tick_acc_ms >= 1000 {
            self.slow_tick_acc_ms = 0;
            if self.mode == SimMode::Boat {
                self.step_boat_slow(&mut out);
            }
        }

        out
    }

    fn emit_claim(&self, out: &mut heapless::Vec<Frame, 32>, sa: u8, ig: u32, serial: u32) {
        let name = Name::create(true, ig, 0, 0, 140, 0, 0, 2046, serial);
        if let Ok(id) = new_id(pgn::ADDRESS_CLAIMED, sa, 0xFF, 6) {
            let _ = out.push(Frame::from_slice(id.as_raw(), &name.raw().to_le_bytes()));
        }
    }

    fn emit_boat_claims(&self, out: &mut heapless::Vec<Frame, 32>) {
        // SA 0x05 = Evinrude E-TEC EMM, SA 0x11 = Fuel Sensor, SA 0x20 = Simrad NSX GPS
        self.emit_claim(out, 0x05, 4, 1001);
        self.emit_claim(out, 0x11, 4, 1002);
        self.emit_claim(out, 0x20, 4, 1003);
    }

    /// Smooth triangle-wave throttle factor `0.0..=1.0` over a 30-second cycle.
    fn throttle_cycle(&self) -> f64 {
        let phase_ms = self.time_ms % 30_000;
        if phase_ms < 15_000 {
            phase_ms as f64 / 15_000.0
        } else {
            (30_000 - phase_ms) as f64 / 15_000.0
        }
    }

    fn step_boat_fast(&mut self, out: &mut heapless::Vec<Frame, 32>, step_ms: u64) {
        let t = self.throttle_cycle();
        let rpm = 700.0 + t * 4700.0; // 700..5400 rpm
        let sog_mps = 1.2 + t * 15.5; // ~2.3..32.4 kn (~4.3..60 km/h)
        let fuel_lph = 1.8 + t * 38.0; // 1.8..39.8 L/h

        self.engine_hours_s += step_ms as f64 / 1000.0;
        let next_fuel = self.fuel_level_pct - (fuel_lph * (step_ms as f64 / 3_600_000.0) / 1.2);
        self.fuel_level_pct = if next_fuel < 5.0 { 5.0 } else { next_fuel };

        // PGN 127488: Engine Rapid Update (SA 0x05)
        let rpm_raw = (rpm / 0.25) as u16;
        let boost_raw = ((1010.0 + t * 450.0) as u16).to_le_bytes();
        let trim_i8 = (10.0 + t * 45.0) as i8;
        let mut p488 = [0xFFu8; 8];
        p488[0] = 0; // engine instance 0
        p488[1..3].copy_from_slice(&rpm_raw.to_le_bytes());
        p488[3..5].copy_from_slice(&boost_raw);
        p488[5] = trim_i8 as u8;
        if let Ok(id) = new_id(pgn::ENGINE_RAPID, 0x05, 0xFF, 2) {
            let _ = out.push(Frame::from_slice(id.as_raw(), &p488));
        }

        // PGN 129026: COG & SOG Rapid Update (SA 0x20)
        let cog_deg = ((self.time_ms / 200) % 3600) as f64 * 0.1;
        let cog_rad = cog_deg * (core::f64::consts::PI / 180.0);
        let cog_raw = (cog_rad / 0.0001) as u16;
        let sog_raw = (sog_mps / 0.01) as u16;
        let mut p026 = [0xFFu8; 8];
        p026[0] = ((self.time_ms / 100) & 0xFF) as u8;
        p026[1] = 0xFC; // True ref
        p026[2..4].copy_from_slice(&cog_raw.to_le_bytes());
        p026[4..6].copy_from_slice(&sog_raw.to_le_bytes());
        if let Ok(id) = new_id(pgn::COG_SOG_RAPID, 0x20, 0xFF, 2) {
            let _ = out.push(Frame::from_slice(id.as_raw(), &p026));
        }

        // PGN 128267: Water Depth (SA 0x20)
        let depth_m = 4.2 + 2.5 * t;
        let mut p267 = [0xFFu8; 8];
        p267[0] = 0;
        p267[1..5].copy_from_slice(&((depth_m * 100.0) as u32).to_le_bytes());
        p267[5..7].copy_from_slice(&(-300i16).to_le_bytes());
        if let Ok(id) = new_id(pgn::WATER_DEPTH, 0x20, 0xFF, 3) {
            let _ = out.push(Frame::from_slice(id.as_raw(), &p267));
        }
    }

    fn step_boat_slow(&mut self, out: &mut heapless::Vec<Frame, 32>) {
        let t = self.throttle_cycle();
        let fuel_lph = 1.8 + t * 38.0;
        let coolant_k = 273.15 + 62.0 + t * 18.0;
        let oil_temp_k = 273.15 + 70.0 + t * 22.0;
        let oil_pa = 220_000.0 + t * 180_000.0;
        let alt_v = 13.8 + t * 0.6;

        // PGN 127489: Engine Dynamic (Fast-Packet, 26 bytes, SA 0x05)
        let mut p489 = [0xFFu8; 26];
        p489[0] = 0;
        p489[1..3].copy_from_slice(&((oil_pa / 100.0) as u16).to_le_bytes());
        p489[3..5].copy_from_slice(&((oil_temp_k / 0.1) as u16).to_le_bytes());
        p489[5..7].copy_from_slice(&((coolant_k / 0.01) as u16).to_le_bytes());
        p489[7..9].copy_from_slice(&((alt_v / 0.01) as i16).to_le_bytes());
        p489[9..11].copy_from_slice(&((fuel_lph / 0.1) as i16).to_le_bytes());
        p489[11..15].copy_from_slice(&(self.engine_hours_s as u32).to_le_bytes());
        p489[15..17].copy_from_slice(&1400u16.to_le_bytes()); // 140 kPa coolant
        p489[17..19].copy_from_slice(&280u16.to_le_bytes()); // 280 kPa fuel
        p489[20..24].copy_from_slice(&0u32.to_le_bytes()); // no fault flags
        p489[24] = (20.0 + t * 72.0) as i8 as u8;
        p489[25] = (25.0 + t * 65.0) as i8 as u8;

        self.fp_seq = (self.fp_seq + 1) & 0x07;
        let _ = encode_fast_packet(pgn::ENGINE_DYNAMIC, 0x05, 2, self.fp_seq, &p489, |f| {
            let _ = out.push(f);
        });

        // PGN 127505: Fuel Tank Level (SA 0x11)
        let mut p505 = [0xFFu8; 8];
        p505[0] = 0x00; // instance 0, fluid_type 0 (Fuel)
        p505[1..3].copy_from_slice(&((self.fuel_level_pct / 0.004) as i16).to_le_bytes());
        p505[3..7].copy_from_slice(&1200u32.to_le_bytes()); // 120.0 L tank
        if let Ok(id) = new_id(pgn::FLUID_LEVEL, 0x11, 0xFF, 6) {
            let _ = out.push(Frame::from_slice(id.as_raw(), &p505));
        }

        // PGN 127508: Battery Status (SA 0x05)
        let mut p508 = [0xFFu8; 8];
        p508[0] = 0;
        p508[1..3].copy_from_slice(&1295i16.to_le_bytes()); // 12.95 V
        p508[3..5].copy_from_slice(&85i16.to_le_bytes()); // +8.5 A
        p508[5..7].copy_from_slice(&29815u16.to_le_bytes()); // 25.0 C
        if let Ok(id) = new_id(pgn::BATTERY_STATUS, 0x05, 0xFF, 6) {
            let _ = out.push(Frame::from_slice(id.as_raw(), &p508));
        }

        // PGN 130312: Sea Temperature (SA 0x20)
        let mut p312 = [0xFFu8; 8];
        p312[0] = 0;
        p312[1] = 0;
        p312[2] = 0; // Sea Temp
        p312[3..5].copy_from_slice(&29665u16.to_le_bytes()); // 23.5 C
        if let Ok(id) = new_id(pgn::TEMPERATURE_130312, 0x20, 0xFF, 5) {
            let _ = out.push(Frame::from_slice(id.as_raw(), &p312));
        }

        // PGN 129029: GNSS Position (Fast-Packet, 43 bytes, SA 0x20)
        let mut p029 = [0xFFu8; 43];
        p029[0] = 0;
        p029[1..3].copy_from_slice(&20780u16.to_le_bytes());
        p029[3..7].copy_from_slice(&(((self.time_ms % 86_400_000) * 10) as u32).to_le_bytes());
        let lat_raw = (-27_469_800_000_000_000i64).to_le_bytes();
        let lon_raw = (153_025_100_000_000_000i64).to_le_bytes();
        p029[7..15].copy_from_slice(&lat_raw);
        p029[15..23].copy_from_slice(&lon_raw);
        p029[23..31].copy_from_slice(&(2_000_000i64).to_le_bytes()); // 2.0 m
        p029[31] = 0x10;
        p029[33] = 14;
        self.fp_seq = (self.fp_seq + 1) & 0x07;
        let _ = encode_fast_packet(pgn::GNSS_POSITION, 0x20, 3, self.fp_seq, &p029, |f| {
            let _ = out.push(f);
        });
    }

    fn step_battery(&mut self, out: &mut heapless::Vec<Frame, 32>, step_ms: u64) {
        let t = self.throttle_cycle();
        let solar_ua: i32 = (4_000_000.0 + t * 14_000_000.0) as i32; // +4..+18 A
        let load_ua: i32 = (-3_500_000.0 - (1.0 - t) * 4_500_000.0) as i32; // -3.5..-8.0 A
        let house_ua: i32 = (solar_ua + load_ua) * 3 / 4;
        let aux_ua: i32 = (solar_ua + load_ua) - house_ua;

        let currents = [solar_ua, house_ua, aux_ua, load_ua];
        let voltages_uv = [18_600_000, 13_420_000, 13_180_000, 13_400_000];
        let dt_h = step_ms as f64 / 3_600_000.0;

        let Ok(id) = new_id(pgn::PROCESS_DATA, 0x90, 0xFF, 7) else {
            return;
        };

        for idx in 0..4 {
            self.charge_uah[idx] += (currents[idx] as f64 * dt_h) as i64;
            let elem = 10 + idx as u16;
            let q_i32 = self.charge_uah[idx].clamp(i32::MIN as i64, i32::MAX as i64) as i32;

            for (ddi, val) in [
                (DDI_PROP_TOTAL_CHARGE, q_i32),
                (DDI_PROP_CURRENT, currents[idx]),
                (DDI_PROP_VOLTAGE, voltages_uv[idx]),
            ] {
                let bytes = ProcessData::new(Command::Value, elem, ddi, val).data();
                let _ = out.push(Frame::from_slice(id.as_raw(), &bytes));
            }
        }
    }
}
