use std::fs;
use std::path::Path;

use console_core::{
    AppProfile, CanSimEngine, ConfigStore, ConsoleBusNode, ConsoleConfig, DataSource, StdFsStore,
    WidgetKind,
};
use console_ui::catalog::PickerGroup;
use console_ui::dirty::CountingDrawTarget;
use console_ui::{ConsoleAction, ConsoleUi, TouchEvent, UiTarget, SCREEN_H, SCREEN_W};
use embedded_can::ExtendedId;
use embedded_graphics::{pixelcolor::Rgb565, prelude::*};
use embedded_graphics_simulator::SimulatorDisplay;
use image::RgbImage;
use socketcan::{CanDataFrame, CanFrame, CanSocket, EmbeddedFrame, Id, Socket};

pub struct DoubleBufferedDisplay {
    pub bufs: [SimulatorDisplay<Rgb565>; 2],
    pub front_idx: usize,
}

impl Default for DoubleBufferedDisplay {
    fn default() -> Self {
        Self::new()
    }
}

impl DoubleBufferedDisplay {
    pub fn new() -> Self {
        Self {
            bufs: [
                SimulatorDisplay::new(Size::new(SCREEN_W, SCREEN_H)),
                SimulatorDisplay::new(Size::new(SCREEN_W, SCREEN_H)),
            ],
            front_idx: 1,
        }
    }

    pub fn back_buf_mut(&mut self) -> &mut SimulatorDisplay<Rgb565> {
        &mut self.bufs[self.front_idx ^ 1]
    }

    pub fn front_buf(&self) -> &SimulatorDisplay<Rgb565> {
        &self.bufs[self.front_idx]
    }

    pub fn flip(&mut self) {
        self.front_idx ^= 1;
    }

    pub fn render_full_all(&mut self, ui: &mut ConsoleUi, cfg: &ConsoleConfig, node: &ConsoleBusNode, now_ms: u64) -> u64 {
        let mut total_bytes = 0u64;
        ui.on_layout_change();
        for _ in 0..2 {
            let b = self.draw_and_flip(ui, cfg, node, now_ms);
            total_bytes += b;
        }
        total_bytes
    }

    pub fn draw_and_flip(&mut self, ui: &mut ConsoleUi, cfg: &ConsoleConfig, node: &ConsoleBusNode, now_ms: u64) -> u64 {
        let idx = ui.dirty.buf_idx;
        let target = &mut self.bufs[idx];
        let mut counter = CountingDrawTarget::new(target);
        let wrote = ui.render_frame(&mut counter, cfg, node, now_ms);
        let bytes = counter.bytes_written();
        if wrote {
            self.front_idx = idx;
        }
        bytes
    }

    pub fn save_front_png(&self, path: &Path) {
        save_display_png(self.front_buf(), path);
    }
}

pub fn save_display_png(disp: &SimulatorDisplay<Rgb565>, path: &Path) {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).expect("create snapshot parent dir");
    }
    let mut img = RgbImage::new(SCREEN_W, SCREEN_H);
    for y in 0..SCREEN_H {
        for x in 0..SCREEN_W {
            let c = disp.get_pixel(Point::new(x as i32, y as i32));
            let r = ((c.r() as u16 * 255) / 31) as u8;
            let g = ((c.g() as u16 * 255) / 63) as u8;
            let b = ((c.b() as u16 * 255) / 31) as u8;
            img.put_pixel(x, y, image::Rgb([r, g, b]));
        }
    }
    img.save(path).expect("write PNG snapshot");
}

pub fn compare_displays_pct(a: &SimulatorDisplay<Rgb565>, b: &SimulatorDisplay<Rgb565>) -> f64 {
    let total = (SCREEN_W as u64) * (SCREEN_H as u64);
    let mut matched = 0u64;
    let mut first_mismatches = 0usize;
    for y in 0..SCREEN_H {
        for x in 0..SCREEN_W {
            let pt = Point::new(x as i32, y as i32);
            let pa = a.get_pixel(pt);
            let pb = b.get_pixel(pt);
            if pa == pb {
                matched += 1;
            } else if first_mismatches < 10 {
                first_mismatches += 1;
                eprintln!("pixel mismatch at ({}, {}): got {:?} expected {:?}", x, y, pa, pb);
            }
        }
    }
    (matched as f64 / total as f64) * 100.0
}

pub fn verify_dual_buffer_equivalence(
    disp: &DoubleBufferedDisplay,
    ui: &ConsoleUi,
    config: &ConsoleConfig,
    node: &ConsoleBusNode,
    now_ms: u64,
) -> (f64, f64) {
    let mut ref_ui = ConsoleUi::new();
    ref_ui.screen = ui.screen;
    ref_ui.editor_page_idx = ui.editor_page_idx;
    ref_ui.editing_tile_idx = ui.editing_tile_idx;
    ref_ui.draft_tile = ui.draft_tile.clone();
    ref_ui.picker_group = ui.picker_group;
    ref_ui.picker_scroll = ui.picker_scroll;
    ref_ui.reset_element = ui.reset_element;
    ref_ui.sim_active = ui.sim_active;
    ref_ui.can_active = ui.can_active;
    ref_ui.status_msg = ui.status_msg.clone();
    ref_ui.pressed_target = ui.pressed_target;

    let mut ref_disp = SimulatorDisplay::<Rgb565>::new(Size::new(SCREEN_W, SCREEN_H));
    ref_ui.render_full(&mut ref_disp, config, node, now_ms);

    (
        compare_displays_pct(&disp.bufs[0], &ref_disp),
        compare_displays_pct(&disp.bufs[1], &ref_disp),
    )
}

pub struct SimSession {
    pub config: ConsoleConfig,
    pub node: ConsoleBusNode,
    pub sim: CanSimEngine,
    pub ui: ConsoleUi,
    pub display: DoubleBufferedDisplay,
    pub store: Option<ConfigStore<StdFsStore>>,
    pub can_iface: Option<String>,
    pub can_sock: Option<CanSocket>,
    pub sim_enabled: bool,
    pub now_ms: u64,
    pub last_tx_frames: usize,
    pub usb_flash_requested: bool,
}

impl SimSession {
    pub fn new(
        profile: AppProfile,
        state_dir: Option<&Path>,
        can_iface: Option<String>,
    ) -> Self {
        let (store, config, trip) = if let Some(dir) = state_dir {
            let mut st = ConfigStore::new(StdFsStore::new(dir));
            let cfg = st.load_console_config_or_default();
            let tr = st.load_trip_or_default(0);
            (Some(st), cfg, tr)
        } else {
            let cfg = match profile {
                AppProfile::Boat => ConsoleConfig::default_boat(),
                AppProfile::BatteryMonitor => ConsoleConfig::default_battery(),
            };
            (None, cfg, console_core::TripAccumulators::new())
        };

        let mut node = ConsoleBusNode::new(0x0042_0001, config.system.bus_mode, config.system.stale_timeout_ms);
        node.trips = trip;
        let sim = CanSimEngine::new(config.system.active_profile);

        let mut session = Self {
            config,
            node,
            sim,
            ui: ConsoleUi::new(),
            display: DoubleBufferedDisplay::new(),
            store,
            can_iface,
            can_sock: None,
            sim_enabled: false,
            now_ms: 0,
            last_tx_frames: 0,
            usb_flash_requested: false,
        };
        session.display.draw_and_flip(&mut session.ui, &session.config, &session.node, 0);
        session
            .display
            .draw_and_flip(&mut session.ui, &session.config, &session.node, 0);
        session
    }

    fn handle_action(&mut self, action: ConsoleAction) {
        match action {
            ConsoleAction::None => {}
            ConsoleAction::StartSim(p) => {
                self.sim.set_mode(p);
                self.sim_enabled = true;
                self.can_sock = None;
                self.persist_all();
            }
            ConsoleAction::StartCan => {
                self.sim_enabled = false;
                if let Some(iface) = &self.can_iface {
                    if let Ok(sock) = CanSocket::open(iface) {
                        let _ = sock.set_nonblocking(true);
                        self.can_sock = Some(sock);
                    }
                }
            }
            ConsoleAction::SaveConfig => {
                self.persist_all();
            }
            ConsoleAction::FlushTx => {
                self.flush_tx();
            }
            ConsoleAction::RebootToUsbFlash => {
                self.usb_flash_requested = true;
            }
        }
    }

    pub fn persist_all(&mut self) {
        if let Some(st) = &mut self.store {
            let _ = st.save_console_config(&self.config);
            let _ = st.save_trip(&mut self.node.trips, self.now_ms);
        }
    }

    fn flush_tx(&mut self) {
        let tx = self.node.drain_tx_frames();
        if tx.is_empty() {
            return;
        }
        self.last_tx_frames += tx.len();
        for f in tx {
            let eid = f.id();
            if self.sim_enabled {
                self.sim.handle_rx(eid, f.data());
            }
            if let Some(sock) = &self.can_sock {
                if let Some(seid) = socketcan::ExtendedId::new(eid.as_raw()) {
                    if let Some(df) = CanDataFrame::new(Id::Extended(seid), f.data()) {
                        let _ = sock.write_frame(&df);
                    }
                }
            }
        }
    }

    pub fn process_touch(&mut self, ev: TouchEvent) {
        let act = self
            .ui
            .handle_touch(&mut self.config, &mut self.node, self.now_ms, ev);
        self.handle_action(act);
    }

    pub fn tap(&mut self, target: UiTarget) {
        let pt = self
            .ui
            .action_point(&self.config, target)
            .expect("UiTarget must have valid rect on current screen");
        self.process_touch(TouchEvent::Pressed(pt.x as u16, pt.y as u16));
        self.render_frame();
        self.process_touch(TouchEvent::Released(pt.x as u16, pt.y as u16));
        self.render_frame();
        self.render_frame();
    }

    pub fn tick(&mut self, dt_ms: u64) -> u64 {
        self.now_ms = self.now_ms.wrapping_add(dt_ms);

        if self.sim_enabled {
            for f in self.sim.step(dt_ms) {
                self.node.on_frame(f.id(), f.data(), self.now_ms);
            }
        } else if let Some(sock) = &self.can_sock {
            while let Ok(frame) = sock.read_frame() {
                if let CanFrame::Data(df) = frame {
                    if let Id::Extended(eid) = df.id() {
                        if let Some(ec_id) = ExtendedId::new(eid.as_raw()) {
                            self.node.on_frame(ec_id, df.data(), self.now_ms);
                        }
                    }
                }
            }
        }

        self.node.tick(dt_ms, self.now_ms);
        self.flush_tx();
        if self.node.trips.should_persist(self.now_ms) {
            if let Some(st) = &mut self.store {
                let _ = st.save_trip(&mut self.node.trips, self.now_ms);
            }
        }

        self.render_frame()
    }

    pub fn render_frame(&mut self) -> u64 {
        self.display
            .draw_and_flip(&mut self.ui, &self.config, &self.node, self.now_ms)
    }
}

#[derive(Clone, Debug)]
pub struct HeadlessReport {
    pub boot_full_kb: f64,
    pub numeric_avg_kb: f64,
    pub numeric_peak_kb: f64,
    pub numeric_buf_a_equiv_pct: f64,
    pub numeric_buf_b_equiv_pct: f64,
    pub dial_avg_kb: f64,
    pub dial_peak_kb: f64,
    pub dial_buf_a_equiv_pct: f64,
    pub dial_buf_b_equiv_pct: f64,
    pub persisted_widgets_ok: bool,
    pub tx_charge_reset_sent: bool,
    pub usb_flash_requested: bool,
}

pub fn run_headless_suite(out_dir: &Path, state_dir: &Path) -> HeadlessReport {
    let _ = fs::remove_dir_all(state_dir);
    let _ = fs::create_dir_all(out_dir);

    let mut s = SimSession::new(AppProfile::Boat, Some(state_dir), None);
    let boot_bytes = s
        .display
        .render_full_all(&mut s.ui, &s.config, &s.node, s.now_ms);
    let boot_full_kb = (boot_bytes as f64 / 2.0) / 1024.0;
    s.display.save_front_png(&out_dir.join("01_boot.png"));

    // 1) Boat Dashboard (numeric tiles) + 60 ticks (6 seconds) -> measure 20 steady-state telemetry frames
    s.tap(UiTarget::StartSimBoat);
    for _ in 0..40 {
        s.tick(100);
    }
    let mut num_samples: Vec<u64> = Vec::new();
    for _ in 0..20 {
        num_samples.push(s.tick(100));
    }
    s.render_frame();
    let numeric_avg_kb =
        (num_samples.iter().sum::<u64>() as f64 / num_samples.len() as f64) / 1024.0;
    let numeric_peak_kb = (*num_samples.iter().max().unwrap_or(&0) as f64) / 1024.0;
    let (numeric_buf_a_equiv_pct, numeric_buf_b_equiv_pct) =
        verify_dual_buffer_equivalence(&s.display, &s.ui, &s.config, &s.node, s.now_ms);
    s.display.save_front_png(&out_dir.join("02_boat_dash.png"));

    // 2) Main Menu
    s.tap(UiTarget::OpenMenu);
    s.display.save_front_png(&out_dir.join("03_menu.png"));

    // 3) Unit Settings -> Nautical + cycle Depth override
    s.tap(UiTarget::MenuUnits);
    s.tap(UiTarget::PresetNautical);
    s.tap(UiTarget::UnitDepthCycle);
    s.display.save_front_png(&out_dir.join("04_unit_settings.png"));

    // 4) Page Editor + New Custom Page with 2x2 ArcDial + 2x1 BarGauge
    s.tap(UiTarget::UnitsBack);
    s.tap(UiTarget::MenuPages);
    s.display.save_front_png(&out_dir.join("05_page_editor.png"));

    s.tap(UiTarget::EditorAddPage);
    s.tap(UiTarget::EditorCell(0, 0));
    s.tap(UiTarget::TileWidget(WidgetKind::ArcDial));
    s.tap(UiTarget::TileSpan(2, 2));
    s.display.save_front_png(&out_dir.join("06_tile_editor_dial.png"));
    s.tap(UiTarget::TileSave);

    // Add 2x1 BarGauge (Fuel Level) at (2, 0) via SignalPicker
    s.tap(UiTarget::EditorCell(2, 0));
    s.tap(UiTarget::TilePickSignal);
    s.tap(UiTarget::PickerGroup(PickerGroup::FuelTrip));
    s.tap(UiTarget::PickerItem(1)); // Fuel Level
    s.tap(UiTarget::TileWidget(WidgetKind::BarGauge));
    s.tap(UiTarget::TileSpan(2, 1));
    s.tap(UiTarget::TileSave);

    // Add 2x1 NumericCard (Speed Water / SOG) at (2, 1) via SignalPicker
    s.tap(UiTarget::EditorCell(2, 1));
    s.tap(UiTarget::TilePickSignal);
    s.tap(UiTarget::PickerGroup(PickerGroup::Navigation));
    s.tap(UiTarget::PickerItem(0)); // SOG
    s.tap(UiTarget::TileSpan(2, 1));
    s.tap(UiTarget::TileSave);

    // Add 1x1 BarGauge (Coolant Temp) at (0, 2)
    s.tap(UiTarget::EditorCell(0, 2));
    s.tap(UiTarget::TilePickSignal);
    s.tap(UiTarget::PickerGroup(PickerGroup::Engine));
    s.tap(UiTarget::PickerItem(1)); // Coolant Temp
    s.tap(UiTarget::TileWidget(WidgetKind::BarGauge));
    s.tap(UiTarget::TileSave);

    // Return to Dashboard showing Custom Page 3 with ArcDial + BarGauge
    s.tap(UiTarget::EditorBack);
    s.tap(UiTarget::MenuBack);
    for _ in 0..10 {
        s.tick(100);
    }
    let mut dial_samples: Vec<u64> = Vec::new();
    for _ in 0..20 {
        dial_samples.push(s.tick(100));
    }
    s.render_frame();
    let dial_avg_kb =
        (dial_samples.iter().sum::<u64>() as f64 / dial_samples.len() as f64) / 1024.0;
    let dial_peak_kb = (*dial_samples.iter().max().unwrap_or(&0) as f64) / 1024.0;
    let (dial_buf_a_equiv_pct, dial_buf_b_equiv_pct) =
        verify_dual_buffer_equivalence(&s.display, &s.ui, &s.config, &s.node, s.now_ms);
    s.display.save_front_png(&out_dir.join("07_boat_dials_dash.png"));

    // Verify persisted custom page (3 pages, page[2] starts with ArcDial + BarGauge)
    let mut check_store = ConfigStore::new(StdFsStore::new(state_dir));
    let reloaded = check_store.load_console_config_or_default();
    let persisted_widgets_ok = reloaded.pages.len() == 3
        && reloaded.pages[2].tiles.len() >= 2
        && reloaded.pages[2].tiles[0].widget == WidgetKind::ArcDial
        && reloaded.pages[2].tiles[0].col_span == 2
        && reloaded.pages[2].tiles[0].row_span == 2
        && reloaded.pages[2].tiles[1].widget == WidgetKind::BarGauge
        && matches!(reloaded.pages[2].tiles[1].source, DataSource::Signal(_));

    // 5) Bus Settings -> Active N2K -> Switch to Battery Monitor
    s.tap(UiTarget::OpenMenu);
    s.tap(UiTarget::MenuBus);
    s.tap(UiTarget::ToggleBusMode);
    for _ in 0..5 {
        s.tick(100);
    }
    s.display.save_front_png(&out_dir.join("08_bus_settings.png"));

    s.tap(UiTarget::SwitchProfile);
    s.tap(UiTarget::BusBack);
    s.tap(UiTarget::MenuBack);
    for _ in 0..25 {
        s.tick(100);
    }
    s.render_frame();
    s.display.save_front_png(&out_dir.join("09_battery_dash.png"));

    // 6) Battery Reset Confirm modal
    let tx_before = s.last_tx_frames;
    s.tap(UiTarget::OpenMenu);
    s.tap(UiTarget::MenuResetCharge);
    s.display.save_front_png(&out_dir.join("10_charge_reset_confirm.png"));
    s.tap(UiTarget::ConfirmChargeReset);
    let tx_charge_reset_sent = s.last_tx_frames > tx_before;

    // 7) USB Flash Confirm modal
    s.tap(UiTarget::MenuUsbFlash);
    s.display.save_front_png(&out_dir.join("11_usb_flash_confirm.png"));
    s.tap(UiTarget::ConfirmUsbFlash);

    HeadlessReport {
        boot_full_kb,
        numeric_avg_kb,
        numeric_peak_kb,
        numeric_buf_a_equiv_pct,
        numeric_buf_b_equiv_pct,
        dial_avg_kb,
        dial_peak_kb,
        dial_buf_a_equiv_pct,
        dial_buf_b_equiv_pct,
        persisted_widgets_ok,
        tx_charge_reset_sent,
        usb_flash_requested: s.usb_flash_requested,
    }
}
