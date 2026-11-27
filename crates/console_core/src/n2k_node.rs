use embedded_can::ExtendedId;
use j1939_async::can::{new_id, CanInterface, Frame, FrameData, Id};
use j1939_async::name::Name;
use j1939_async::pgn;
use j1939_async::process_data::{Command, ProcessData, DDI_PROP_TOTAL_CHARGE};
use j1939_async::stack::Stack;
use j1939_async::transport::{
    encode_fast_packet, is_fast_packet_pgn, FastPacketReassembler, J1939TpReassembler,
};

use crate::config::BusMode;
use crate::derived::TripAccumulators;
use crate::signal_cache::SignalCache;

struct VecTxQueue {
    frames: heapless::Vec<Frame, 32>,
}

impl VecTxQueue {
    const fn new() -> Self {
        Self {
            frames: heapless::Vec::new(),
        }
    }
}

impl CanInterface for VecTxQueue {
    fn transmit(&mut self, frame: Frame) -> Result<(), Frame> {
        self.frames.push(frame)
    }
}

/// Snapshot of bus counters and local address state for UI status bars / diagnostics.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct NodeSnapshot {
    pub bus_mode: Option<BusMode>,
    pub local_address: Option<u8>,
    pub rx_count: u32,
    pub tx_count: u32,
    pub err_count: u32,
    pub last_pgn: Option<u32>,
    pub last_source: Option<u8>,
}

/// Hardware-agnostic J1939 / ISO 11783 / NMEA2000 protocol node and signal aggregator.
pub struct ConsoleBusNode {
    pub stack: Stack,
    pub local_name: Name,
    pub preferred_address: u8,
    pub bus_mode: BusMode,
    pub cache: SignalCache,
    pub trips: TripAccumulators,
    pub stale_timeout_ms: u64,
    fast_packet: FastPacketReassembler<16>,
    tp: J1939TpReassembler<8, 256>,
    tx_queue: VecTxQueue,
    fp_seq: u8,
    name_registered: bool,
    pub rx_count: u32,
    pub tx_count: u32,
    pub err_count: u32,
    pub last_pgn: Option<u32>,
    pub last_source: Option<u8>,
}

impl ConsoleBusNode {
    pub fn new(device_id: u32, bus_mode: BusMode, stale_timeout_ms: u64) -> Self {
        // Marine industry group (4), Display/Instrument function (130), self-configurable
        let local_name = Name::create(true, 4, 0, 0, 130, 0, 0, 2046, device_id & 0x1F_FFFF);
        let mut stack = Stack::new();
        if bus_mode == BusMode::ListenOnly {
            stack.suspend();
        }
        Self {
            stack,
            local_name,
            preferred_address: 0x80,
            bus_mode,
            cache: SignalCache::new(),
            trips: TripAccumulators::new(),
            stale_timeout_ms,
            fast_packet: FastPacketReassembler::new(750),
            tp: J1939TpReassembler::new(1500),
            tx_queue: VecTxQueue::new(),
            fp_seq: 0,
            name_registered: false,
            rx_count: 0,
            tx_count: 0,
            err_count: 0,
            last_pgn: None,
            last_source: None,
        }
    }

    pub fn set_bus_mode(&mut self, mode: BusMode) {
        self.bus_mode = mode;
        match mode {
            BusMode::Active => {
                self.stack.resume();
                self.ensure_registered();
            }
            BusMode::ListenOnly => {
                self.stack.suspend();
                self.tx_queue.frames.clear();
            }
        }
    }

    /// Initiate Address Claim if `BusMode::Active` and not yet registered.
    pub fn ensure_registered(&mut self) {
        if self.bus_mode == BusMode::Active && !self.name_registered {
            if self
                .stack
                .register_local_name(&mut self.tx_queue, self.preferred_address, &self.local_name)
                .is_ok()
            {
                self.name_registered = true;
            }
        }
    }

    /// Return the claimed J1939 source address once the 250 ms claim window completes.
    pub fn claimed_address(&self) -> Option<u8> {
        self.stack.name_manager.resolve_local(&self.local_name).ok()
    }

    pub fn snapshot(&self) -> NodeSnapshot {
        NodeSnapshot {
            bus_mode: Some(self.bus_mode),
            local_address: self.claimed_address(),
            rx_count: self.rx_count,
            tx_count: self.tx_count,
            err_count: self.err_count,
            last_pgn: self.last_pgn,
            last_source: self.last_source,
        }
    }

    /// Drain pending outgoing CAN frames (empty in `ListenOnly` unless explicit TX queued).
    pub fn drain_tx_frames(&mut self) -> heapless::Vec<Frame, 32> {
        let out = core::mem::take(&mut self.tx_queue.frames);
        self.tx_count = self.tx_count.wrapping_add(out.len() as u32);
        out
    }

    /// Advance stack timers and integrate trip accumulators.
    pub fn tick(&mut self, dt_ms: u64, now_ms: u64) {
        if self.bus_mode == BusMode::Active {
            self.ensure_registered();
            let mut rem = dt_ms as usize;
            if rem == 0 {
                let _ = self.stack.advance_time(&mut self.tx_queue, 0);
            } else {
                while rem > 0 {
                    let step = rem.min(100);
                    let _ = self.stack.advance_time(&mut self.tx_queue, step);
                    rem -= step;
                }
            }
        }
        self.fast_packet.cleanup_expired(now_ms);
        self.tp.cleanup_expired(now_ms);
        self.trips
            .integrate(&self.cache, dt_ms, now_ms, self.stale_timeout_ms);
    }

    /// Queue a Battery Monitor total-charge reset (`Command::Value = 0`) for `element`.
    pub fn queue_battery_charge_reset(&mut self, element: u16) -> bool {
        let pd = ProcessData::new(Command::Value, element, DDI_PROP_TOTAL_CHARGE, 0).data();
        if let Ok(addr) = self.stack.name_manager.resolve_local(&self.local_name) {
            if let Ok(id) = new_id(pgn::PROCESS_DATA, addr, 0xFF, 7) {
                return self
                    .tx_queue
                    .frames
                    .push(Frame::from_slice(id.as_raw(), &pd))
                    .is_ok();
            }
        }
        if let Ok(id) = new_id(pgn::PROCESS_DATA, self.preferred_address, 0xFF, 7) {
            return self
                .tx_queue
                .frames
                .push(Frame::from_slice(id.as_raw(), &pd))
                .is_ok();
        }
        false
    }

    /// Process an incoming extended CAN frame; returns `true` if `SignalCache` was updated.
    pub fn on_frame(&mut self, id: ExtendedId, data: &[u8], now_ms: u64) -> bool {
        self.rx_count = self.rx_count.wrapping_add(1);
        let pgn = id.pgn();
        let source = id.source();
        self.last_pgn = Some(pgn);
        self.last_source = Some(source);

        if let Ok(fd) = FrameData::from_slice(data) {
            if self.bus_mode == BusMode::Active {
                let _ = self.stack.on_can_frame(&mut self.tx_queue, id, &fd);
                if pgn == pgn::REQUEST && data.len() >= 3 {
                    let req_pgn = pgn::decode(&data[0..3]);
                    self.handle_iso_request(req_pgn, id.destination());
                }
            }
        }

        // Fast-Packet reassembly
        if is_fast_packet_pgn(pgn) {
            if let Some(fp) = self.fast_packet.process_frame(id, data, now_ms) {
                return self.decode_and_cache(fp.pgn, fp.source, &fp.data, now_ms);
            }
            return false;
        }

        // J1939 TP reassembly
        if pgn == pgn::TP_CM || pgn == pgn::TP_DT {
            if let Some(tp_msg) = self.tp.process_frame(id, data, now_ms) {
                return self.decode_and_cache(tp_msg.pgn, tp_msg.source, &tp_msg.data, now_ms);
            }
            return false;
        }

        self.decode_and_cache(pgn, source, data, now_ms)
    }

    fn decode_and_cache(&mut self, pgn: u32, source: u8, payload: &[u8], now_ms: u64) -> bool {
        if pgn == pgn::PROCESS_DATA {
            if let Some(reading) = iso11783_data::decode::decode_process_data(payload) {
                self.cache.update(reading, source, now_ms);
                return true;
            }
            return false;
        }

        if let Some(readings) = iso11783_data::decode::decode_pgn(pgn, payload) {
            let mut updated = false;
            for r in readings {
                self.cache.update(r, source, now_ms);
                updated = true;
            }
            return updated;
        }

        false
    }

    fn handle_iso_request(&mut self, req_pgn: u32, dest: u8) {
        let Some(local_addr) = self.claimed_address() else {
            return;
        };
        if dest != 0xFF && dest != local_addr {
            return;
        }
        if req_pgn == pgn::PRODUCT_INFO {
            let mut buf = [0xFFu8; 134];
            // NMEA2000 Version = 2100, Product Code = 1001
            buf[0..2].copy_from_slice(&2100u16.to_le_bytes());
            buf[2..4].copy_from_slice(&1001u16.to_le_bytes());
            let model = b"CANOT ESP32 CONSOLE";
            buf[4..4 + model.len()].copy_from_slice(model);
            let sw = b"0.1.0";
            buf[36..36 + sw.len()].copy_from_slice(sw);
            let mver = b"Rev 1.2";
            buf[68..68 + mver.len()].copy_from_slice(mver);
            let serial = b"000001";
            buf[100..100 + serial.len()].copy_from_slice(serial);
            buf[132] = 1; // Certification level
            buf[133] = 3; // Load equivalency (3 * 50 mA)

            self.fp_seq = (self.fp_seq + 1) & 0x07;
            let tx_q = &mut self.tx_queue;
            let _ = encode_fast_packet(pgn::PRODUCT_INFO, local_addr, 6, self.fp_seq, &buf, |f| {
                let _ = tx_q.frames.push(f);
            });
        }
    }
}
