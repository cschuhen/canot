use core::fmt::Write as _;

use console_core::config::{MAX_PAGES, MAX_TILES_PER_PAGE};
use console_core::{
    eval_derived, AppProfile, BusMode, ConsoleBusNode, ConsoleConfig, DataSource, LayoutError,
    PageConfig, TileConfig, WidgetKind,
};
use embedded_graphics::{
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyleBuilder, Rectangle, RoundedRectangle},
};
use iso11783_data::decode::{signal_descriptor, SignalValue};
use u8g2_fonts::types::{HorizontalAlignment, VerticalPosition};
use units::catalog as ucat;
use units::{CategoryId, PresetId, Unit};

use crate::catalog::{group_entries, signal_range_si, source_default_label, PickerGroup};
use crate::dirty::{fnv1a_bytes, DoubleBufferDirty};
use crate::theme::{
    draw_text_aligned, draw_wrapped_lines, ACCENT, AMBER, BG, BORDER, BORDER_STALE, CARD_BG,
    CARD_HERO_BG, FONT_LABEL, FONT_TITLE, FONT_UI, GREEN_OK, HEADER_BG, TEXT_DIM, TEXT_PRI,
};
use crate::widgets::{
    draw_button, draw_tile, fill_bg_excluding_rects, push_rounded_exclusion, tile_rect,
    ButtonIcon, TileViewData, SCREEN_H, SCREEN_W, TOP_BAR_H,
};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TouchEvent {
    Pressed(u16, u16),
    Held(u16, u16),
    Released(u16, u16),
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ConsoleAction {
    None,
    StartSim(AppProfile),
    StartCan,
    SaveConfig,
    FlushTx,
    RebootToUsbFlash,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ConsoleScreen {
    BootDisclaimer,
    Dashboard,
    MainMenu,
    PageEditor,
    TileEditor,
    SignalPicker,
    UnitSettings,
    BusSettings,
    BatteryResetConfirm,
    UsbFlashConfirm,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum UiTarget {
    // Boot
    StartSimBoat,
    StartSimBatt,
    StartCan,
    // Dashboard
    PrevPage,
    NextPage,
    OpenMenu,
    // MainMenu
    MenuBack,
    MenuPages,
    MenuUnits,
    MenuBus,
    MenuResetCharge,
    MenuUsbFlash,
    // PageEditor
    EditorBack,
    EditorPagePrev,
    EditorPageNext,
    EditorAddPage,
    EditorCell(u8, u8),
    // TileEditor
    TileCancel,
    TilePickSignal,
    TileWidget(WidgetKind),
    TileSpan(u8, u8),
    TileDelete,
    TileSave,
    // SignalPicker
    PickerBack,
    PickerGroup(PickerGroup),
    PickerItem(usize),
    PickerPrev,
    PickerNext,
    // UnitSettings
    UnitsBack,
    PresetMetricAu,
    PresetNautical,
    PresetImperial,
    UnitSpeedCycle,
    UnitTempCycle,
    UnitPressureCycle,
    UnitDepthCycle,
    // BusSettings
    BusBack,
    SwitchProfile,
    ToggleBusMode,
    ResetTrips,
    // Modals
    ResetElem(u16),
    ResetElemAll,
    ConfirmChargeReset,
    ConfirmUsbFlash,
    CancelModal,
}

const HEADER_RX_RECT: Rectangle = Rectangle::new(Point::new(528, 8), Size::new(128, 32));
const PICKER_ROWS_PER_PAGE: usize = 5;

pub struct ConsoleUi {
    pub screen: ConsoleScreen,
    pub editor_page_idx: u8,
    pub editing_tile_idx: Option<usize>,
    pub draft_tile: TileConfig,
    pub picker_group: PickerGroup,
    pub picker_scroll: usize,
    pub reset_element: Option<u16>,
    pub sim_active: bool,
    pub can_active: bool,
    pub status_msg: heapless::String<48>,
    pub pressed_target: Option<UiTarget>,
    pub dirty: DoubleBufferDirty,
}

impl Default for ConsoleUi {
    fn default() -> Self {
        Self::new()
    }
}

impl ConsoleUi {
    pub fn new() -> Self {
        let mut status_msg = heapless::String::new();
        let _ = status_msg.push_str("READY");
        Self {
            screen: ConsoleScreen::BootDisclaimer,
            editor_page_idx: 0,
            editing_tile_idx: None,
            draft_tile: TileConfig::signal(
                0,
                0,
                1,
                1,
                iso11783_data::decode::SignalId::EngineRpm,
                0,
            ),
            picker_group: PickerGroup::Engine,
            picker_scroll: 0,
            reset_element: Some(11),
            sim_active: false,
            can_active: false,
            status_msg,
            pressed_target: None,
            dirty: DoubleBufferDirty::new(),
        }
    }

    pub fn set_status(&mut self, msg: &str) {
        self.status_msg.clear();
        for ch in msg.chars() {
            if self.status_msg.push(ch).is_err() {
                break;
            }
        }
        self.dirty.invalidate_both();
    }

    pub fn on_layout_change(&mut self) {
        self.dirty.invalidate_both();
    }

    /// Deterministic hit rectangle for any target on its respective screen (used for both drawing & touch tests).
    pub fn target_rect(&self, config: &ConsoleConfig, target: UiTarget) -> Option<Rectangle> {
        let r = match target {
            // Boot
            UiTarget::StartSimBoat => Rectangle::new(Point::new(40, 296), Size::new(224, 84)),
            UiTarget::StartSimBatt => Rectangle::new(Point::new(288, 296), Size::new(224, 84)),
            UiTarget::StartCan => Rectangle::new(Point::new(536, 296), Size::new(224, 84)),

            // Dashboard top bar
            UiTarget::PrevPage => Rectangle::new(Point::new(8, 4), Size::new(52, 40)),
            UiTarget::NextPage => Rectangle::new(Point::new(368, 4), Size::new(52, 40)),
            UiTarget::OpenMenu => Rectangle::new(Point::new(664, 4), Size::new(128, 40)),

            // MainMenu (2 columns x 3 rows below top bar)
            UiTarget::MenuBack => Rectangle::new(Point::new(612, 4), Size::new(176, 40)),
            UiTarget::MenuPages => Rectangle::new(Point::new(28, 76), Size::new(360, 102)),
            UiTarget::MenuUnits => Rectangle::new(Point::new(412, 76), Size::new(360, 102)),
            UiTarget::MenuBus => Rectangle::new(Point::new(28, 198), Size::new(360, 102)),
            UiTarget::MenuResetCharge => Rectangle::new(Point::new(412, 198), Size::new(360, 102)),
            UiTarget::MenuUsbFlash => Rectangle::new(Point::new(28, 320), Size::new(744, 76)),

            // PageEditor
            UiTarget::EditorBack => Rectangle::new(Point::new(648, 4), Size::new(140, 40)),
            UiTarget::EditorPagePrev => Rectangle::new(Point::new(8, 4), Size::new(48, 40)),
            UiTarget::EditorPageNext => Rectangle::new(Point::new(316, 4), Size::new(48, 40)),
            UiTarget::EditorAddPage => Rectangle::new(Point::new(380, 4), Size::new(144, 40)),
            UiTarget::EditorCell(c, r) => {
                let page = self.editor_page(config);
                tile_rect(page.cols, page.rows, c, r, 1, 1)
            }

            // TileEditor
            UiTarget::TileCancel => Rectangle::new(Point::new(636, 4), Size::new(152, 40)),
            UiTarget::TilePickSignal => Rectangle::new(Point::new(28, 86), Size::new(744, 62)),
            UiTarget::TileWidget(WidgetKind::NumericCard) => {
                Rectangle::new(Point::new(28, 194), Size::new(236, 66))
            }
            UiTarget::TileWidget(WidgetKind::BarGauge) => {
                Rectangle::new(Point::new(282, 194), Size::new(236, 66))
            }
            UiTarget::TileWidget(WidgetKind::ArcDial) => {
                Rectangle::new(Point::new(536, 194), Size::new(236, 66))
            }
            UiTarget::TileSpan(1, 1) => Rectangle::new(Point::new(28, 306), Size::new(172, 62)),
            UiTarget::TileSpan(2, 1) => Rectangle::new(Point::new(218, 306), Size::new(172, 62)),
            UiTarget::TileSpan(1, 2) => Rectangle::new(Point::new(408, 306), Size::new(172, 62)),
            UiTarget::TileSpan(2, 2) => Rectangle::new(Point::new(598, 306), Size::new(174, 62)),
            UiTarget::TileSpan(_, _) => return None,
            UiTarget::TileDelete => Rectangle::new(Point::new(28, 396), Size::new(260, 62)),
            UiTarget::TileSave => Rectangle::new(Point::new(472, 396), Size::new(300, 62)),

            // SignalPicker
            UiTarget::PickerBack => Rectangle::new(Point::new(636, 4), Size::new(152, 40)),
            UiTarget::PickerGroup(g) => {
                let idx = PickerGroup::ALL.iter().position(|&x| x == g)?;
                let x = 20 + (idx as i32) * 154;
                Rectangle::new(Point::new(x, 60), Size::new(146, 44))
            }
            UiTarget::PickerItem(row) if row < PICKER_ROWS_PER_PAGE => {
                let y = 118 + (row as i32) * 56;
                Rectangle::new(Point::new(20, y), Size::new(760, 48))
            }
            UiTarget::PickerItem(_) => return None,
            UiTarget::PickerPrev => Rectangle::new(Point::new(20, 412), Size::new(160, 52)),
            UiTarget::PickerNext => Rectangle::new(Point::new(620, 412), Size::new(160, 52)),

            // UnitSettings
            UiTarget::UnitsBack => Rectangle::new(Point::new(636, 4), Size::new(152, 40)),
            UiTarget::PresetMetricAu => Rectangle::new(Point::new(28, 92), Size::new(236, 70)),
            UiTarget::PresetNautical => Rectangle::new(Point::new(282, 92), Size::new(236, 70)),
            UiTarget::PresetImperial => Rectangle::new(Point::new(536, 92), Size::new(236, 70)),
            UiTarget::UnitSpeedCycle => Rectangle::new(Point::new(28, 224), Size::new(360, 74)),
            UiTarget::UnitTempCycle => Rectangle::new(Point::new(412, 224), Size::new(360, 74)),
            UiTarget::UnitPressureCycle => Rectangle::new(Point::new(28, 318), Size::new(360, 74)),
            UiTarget::UnitDepthCycle => Rectangle::new(Point::new(412, 318), Size::new(360, 74)),

            // BusSettings
            UiTarget::BusBack => Rectangle::new(Point::new(636, 4), Size::new(152, 40)),
            UiTarget::SwitchProfile => Rectangle::new(Point::new(28, 92), Size::new(360, 78)),
            UiTarget::ToggleBusMode => Rectangle::new(Point::new(412, 92), Size::new(360, 78)),
            UiTarget::ResetTrips => Rectangle::new(Point::new(28, 192), Size::new(744, 68)),

            // Modals
            UiTarget::ResetElem(10) => Rectangle::new(Point::new(130, 226), Size::new(98, 48)),
            UiTarget::ResetElem(11) => Rectangle::new(Point::new(238, 226), Size::new(98, 48)),
            UiTarget::ResetElem(12) => Rectangle::new(Point::new(346, 226), Size::new(98, 48)),
            UiTarget::ResetElem(13) => Rectangle::new(Point::new(454, 226), Size::new(98, 48)),
            UiTarget::ResetElemAll => Rectangle::new(Point::new(562, 226), Size::new(108, 48)),
            UiTarget::ResetElem(_) => return None,
            UiTarget::CancelModal => Rectangle::new(Point::new(145, 304), Size::new(230, 68)),
            UiTarget::ConfirmChargeReset | UiTarget::ConfirmUsbFlash => {
                Rectangle::new(Point::new(425, 304), Size::new(230, 68))
            }
        };
        Some(r)
    }

    pub fn action_point(&self, config: &ConsoleConfig, target: UiTarget) -> Option<Point> {
        Some(self.target_rect(config, target)?.center())
    }

    fn editor_page<'a>(&self, config: &'a ConsoleConfig) -> &'a PageConfig {
        let idx = (self.editor_page_idx as usize).min(config.pages.len().saturating_sub(1));
        &config.pages[idx]
    }

    fn bus_pill_label(&self, config: &ConsoleConfig) -> &'static str {
        if self.can_active {
            match config.system.bus_mode {
                BusMode::Active => "CAN: ACTIVE",
                BusMode::ListenOnly => "CAN: LISTEN",
            }
        } else if self.sim_active {
            match config.system.active_profile {
                AppProfile::Boat => "SIM: BOAT",
                AppProfile::BatteryMonitor => "SIM: BATT",
            }
        } else {
            "IDLE"
        }
    }

    pub fn active_page<'a>(&self, config: &'a ConsoleConfig) -> &'a PageConfig {
        let idx = (config.system.active_page_idx as usize).min(config.pages.len().saturating_sub(1));
        &config.pages[idx]
    }

    fn build_tile_view(
        &self,
        tile: &TileConfig,
        config: &ConsoleConfig,
        node: &ConsoleBusNode,
        now_ms: u64,
    ) -> TileViewData {
        let is_hero = tile.col_span > 1 || tile.row_span > 1;
        let stale_ms = config.system.stale_timeout_ms;

        let (default_label, cat, def_dec, val, stale) = match tile.source {
            DataSource::Signal(key) => {
                let desc = signal_descriptor(key.signal);
                let cached = node.cache.get(&key);
                let is_stale = cached.map_or(true, |c| now_ms.saturating_sub(c.last_seen_ms) > stale_ms);
                let val = cached.map_or(SignalValue::NotAvailable, |c| c.value);
                (desc.label, desc.category, desc.default_decimals, val, is_stale)
            }
            DataSource::Derived(did) => {
                let meta = console_core::derived_metadata(did);
                let val = eval_derived(did, &node.cache, &node.trips, now_ms, stale_ms);
                let is_stale = matches!(val, SignalValue::NotAvailable | SignalValue::Error);
                (meta.label, Some(meta.category), meta.default_decimals, val, is_stale)
            }
        };

        let mut label: heapless::String<28> = heapless::String::new();
        if let Some(ov) = &tile.label_override {
            let _ = label.push_str(ov.as_str());
        } else {
            let _ = label.push_str(default_label);
        }

        let mut number: heapless::String<20> = heapless::String::new();
        let mut unit: heapless::String<16> = heapless::String::new();
        let mut norm_fraction = None;
        let (min_si, max_si, redline_si) = signal_range_si(tile.source);
        let span_si = (max_si - min_si).max(1e-9);
        let redline_frac = ((redline_si - min_si) / span_si).clamp(0.0, 1.0) as f32;
        let mut in_redline = false;

        match val {
            SignalValue::F64(si) if si.is_finite() => {
                let frac = ((si - min_si) / span_si).clamp(0.0, 1.0) as f32;
                norm_fraction = Some(frac);
                in_redline = redline_frac < 0.99 && si >= redline_si;

                if let Some(c) = cat {
                    if let Ok(mut pres) = config.unit_profile.resolve(c) {
                        if let Some(d) = tile.decimals_override {
                            pres = pres.with_decimals(d);
                        }
                        if let Some(fmt) = pres.format_si(si) {
                            let _ = number.push_str(fmt.number_text.as_str());
                            let _ = unit.push_str(fmt.unit_text.as_str());
                        }
                    }
                }
                if number.is_empty() {
                    let dec = tile.decimals_override.unwrap_or(def_dec).min(4) as usize;
                    let _ = write!(number, "{:.*}", dec, si);
                }
            }
            SignalValue::U32(u) => {
                let _ = write!(number, "{}", u);
                norm_fraction = Some((((u as f64) - min_si) / span_si).clamp(0.0, 1.0) as f32);
            }
            SignalValue::I32(i) => {
                let _ = write!(number, "{}", i);
                norm_fraction = Some((((i as f64) - min_si) / span_si).clamp(0.0, 1.0) as f32);
            }
            SignalValue::U64(u) => {
                let _ = write!(number, "{}", u);
            }
            SignalValue::Enum(e) => {
                let _ = write!(number, "#{}", e);
            }
            SignalValue::Bitflags(b) => {
                let _ = write!(number, "0x{:04X}", b);
            }
            SignalValue::Bool(b) => {
                let _ = number.push_str(if b { "ON" } else { "OFF" });
            }
            SignalValue::Error => {
                let _ = number.push_str("ERR");
            }
            SignalValue::F64(_) | SignalValue::NotAvailable => {
                let _ = number.push_str("--");
            }
        }

        TileViewData {
            label,
            number,
            unit,
            stale,
            is_hero,
            widget: tile.widget,
            norm_fraction,
            redline_frac,
            in_redline,
        }
    }

    fn hit_target(&self, config: &ConsoleConfig, pt: Point) -> Option<UiTarget> {
        let hit = |t: UiTarget| -> bool {
            self.target_rect(config, t)
                .map_or(false, |r| r.contains(pt))
        };

        match self.screen {
            ConsoleScreen::BootDisclaimer => {
                for t in [
                    UiTarget::StartSimBoat,
                    UiTarget::StartSimBatt,
                    UiTarget::StartCan,
                ] {
                    if hit(t) {
                        return Some(t);
                    }
                }
            }
            ConsoleScreen::Dashboard => {
                for t in [UiTarget::PrevPage, UiTarget::NextPage, UiTarget::OpenMenu] {
                    if hit(t) {
                        return Some(t);
                    }
                }
            }
            ConsoleScreen::MainMenu => {
                for t in [
                    UiTarget::MenuBack,
                    UiTarget::MenuPages,
                    UiTarget::MenuUnits,
                    UiTarget::MenuBus,
                    UiTarget::MenuResetCharge,
                    UiTarget::MenuUsbFlash,
                ] {
                    if hit(t) {
                        return Some(t);
                    }
                }
            }
            ConsoleScreen::PageEditor => {
                for t in [
                    UiTarget::EditorBack,
                    UiTarget::EditorPagePrev,
                    UiTarget::EditorPageNext,
                    UiTarget::EditorAddPage,
                ] {
                    if hit(t) {
                        return Some(t);
                    }
                }
                let page = self.editor_page(config);
                // First check existing spanning tiles
                for tile in &page.tiles {
                    let r = tile_rect(
                        page.cols,
                        page.rows,
                        tile.col,
                        tile.row,
                        tile.col_span,
                        tile.row_span,
                    );
                    if r.contains(pt) {
                        return Some(UiTarget::EditorCell(tile.col, tile.row));
                    }
                }
                // Then check empty cells
                for row in 0..page.rows {
                    for col in 0..page.cols {
                        let t = UiTarget::EditorCell(col, row);
                        if hit(t) {
                            return Some(t);
                        }
                    }
                }
            }
            ConsoleScreen::TileEditor => {
                let mut candidates: heapless::Vec<UiTarget, 12> = heapless::Vec::new();
                let _ = candidates.extend_from_slice(&[
                    UiTarget::TileCancel,
                    UiTarget::TilePickSignal,
                    UiTarget::TileWidget(WidgetKind::NumericCard),
                    UiTarget::TileWidget(WidgetKind::BarGauge),
                    UiTarget::TileWidget(WidgetKind::ArcDial),
                    UiTarget::TileSpan(1, 1),
                    UiTarget::TileSpan(2, 1),
                    UiTarget::TileSpan(1, 2),
                    UiTarget::TileSpan(2, 2),
                    UiTarget::TileSave,
                ]);
                if self.editing_tile_idx.is_some() {
                    let _ = candidates.push(UiTarget::TileDelete);
                }
                for t in candidates {
                    if hit(t) {
                        return Some(t);
                    }
                }
            }
            ConsoleScreen::SignalPicker => {
                if hit(UiTarget::PickerBack) {
                    return Some(UiTarget::PickerBack);
                }
                for &g in PickerGroup::ALL {
                    if hit(UiTarget::PickerGroup(g)) {
                        return Some(UiTarget::PickerGroup(g));
                    }
                }
                let entries = group_entries(self.picker_group);
                let remaining = entries.len().saturating_sub(self.picker_scroll);
                for r in 0..remaining.min(PICKER_ROWS_PER_PAGE) {
                    if hit(UiTarget::PickerItem(r)) {
                        return Some(UiTarget::PickerItem(r));
                    }
                }
                if hit(UiTarget::PickerPrev) {
                    return Some(UiTarget::PickerPrev);
                }
                if hit(UiTarget::PickerNext) {
                    return Some(UiTarget::PickerNext);
                }
            }
            ConsoleScreen::UnitSettings => {
                for t in [
                    UiTarget::UnitsBack,
                    UiTarget::PresetMetricAu,
                    UiTarget::PresetNautical,
                    UiTarget::PresetImperial,
                    UiTarget::UnitSpeedCycle,
                    UiTarget::UnitTempCycle,
                    UiTarget::UnitPressureCycle,
                    UiTarget::UnitDepthCycle,
                ] {
                    if hit(t) {
                        return Some(t);
                    }
                }
            }
            ConsoleScreen::BusSettings => {
                for t in [
                    UiTarget::BusBack,
                    UiTarget::SwitchProfile,
                    UiTarget::ToggleBusMode,
                    UiTarget::ResetTrips,
                ] {
                    if hit(t) {
                        return Some(t);
                    }
                }
            }
            ConsoleScreen::BatteryResetConfirm => {
                for t in [
                    UiTarget::ResetElem(10),
                    UiTarget::ResetElem(11),
                    UiTarget::ResetElem(12),
                    UiTarget::ResetElem(13),
                    UiTarget::ResetElemAll,
                    UiTarget::CancelModal,
                    UiTarget::ConfirmChargeReset,
                ] {
                    if hit(t) {
                        return Some(t);
                    }
                }
            }
            ConsoleScreen::UsbFlashConfirm => {
                for t in [UiTarget::CancelModal, UiTarget::ConfirmUsbFlash] {
                    if hit(t) {
                        return Some(t);
                    }
                }
            }
        }
        None
    }

    fn cycle_category_unit(config: &mut ConsoleConfig, cat: CategoryId, choices: &[Unit]) {
        if choices.is_empty() {
            return;
        }
        let cur = config.unit_profile.resolve_unit(cat).ok();
        let next_idx = cur
            .and_then(|u| choices.iter().position(|&c| c == u))
            .map_or(0, |i| (i + 1) % choices.len());
        let _ = config.unit_profile.set_unit(cat, choices[next_idx]);
    }

    fn apply_target(
        &mut self,
        config: &mut ConsoleConfig,
        node: &mut ConsoleBusNode,
        target: UiTarget,
    ) -> ConsoleAction {
        self.dirty.invalidate_both();
        match target {
            UiTarget::StartSimBoat => {
                self.sim_active = true;
                self.can_active = false;
                let preset = config.unit_profile.base_preset;
                let bus = config.system.bus_mode;
                *config = ConsoleConfig::default_boat();
                config.unit_profile = units::UnitProfile::from_preset(preset);
                config.system.bus_mode = bus;
                node.cache.clear();
                self.screen = ConsoleScreen::Dashboard;
                self.set_status("SIM: BOAT N2K");
                ConsoleAction::StartSim(AppProfile::Boat)
            }
            UiTarget::StartSimBatt => {
                self.sim_active = true;
                self.can_active = false;
                let preset = config.unit_profile.base_preset;
                let bus = config.system.bus_mode;
                *config = ConsoleConfig::default_battery();
                config.unit_profile = units::UnitProfile::from_preset(preset);
                config.system.bus_mode = bus;
                node.cache.clear();
                self.screen = ConsoleScreen::Dashboard;
                self.set_status("SIM: BATTERY");
                ConsoleAction::StartSim(AppProfile::BatteryMonitor)
            }
            UiTarget::StartCan => {
                self.sim_active = false;
                self.can_active = true;
                self.screen = ConsoleScreen::Dashboard;
                self.set_status("LIVE CAN BUS");
                ConsoleAction::StartCan
            }
            UiTarget::PrevPage => {
                let n = config.pages.len();
                if n > 0 {
                    let cur = config.system.active_page_idx as usize;
                    config.system.active_page_idx = if cur == 0 { (n - 1) as u8 } else { (cur - 1) as u8 };
                }
                ConsoleAction::None
            }
            UiTarget::NextPage => {
                let n = config.pages.len();
                if n > 0 {
                    config.system.active_page_idx = ((config.system.active_page_idx as usize + 1) % n) as u8;
                }
                ConsoleAction::None
            }
            UiTarget::OpenMenu => {
                self.screen = ConsoleScreen::MainMenu;
                ConsoleAction::None
            }
            UiTarget::MenuBack => {
                self.screen = ConsoleScreen::Dashboard;
                ConsoleAction::None
            }
            UiTarget::MenuPages => {
                self.editor_page_idx = config
                    .system
                    .active_page_idx
                    .min(config.pages.len().saturating_sub(1) as u8);
                self.screen = ConsoleScreen::PageEditor;
                ConsoleAction::None
            }
            UiTarget::MenuUnits => {
                self.screen = ConsoleScreen::UnitSettings;
                ConsoleAction::None
            }
            UiTarget::MenuBus => {
                self.screen = ConsoleScreen::BusSettings;
                ConsoleAction::None
            }
            UiTarget::MenuResetCharge => {
                self.screen = ConsoleScreen::BatteryResetConfirm;
                ConsoleAction::None
            }
            UiTarget::MenuUsbFlash => {
                self.screen = ConsoleScreen::UsbFlashConfirm;
                ConsoleAction::None
            }
            UiTarget::EditorBack => {
                self.screen = ConsoleScreen::MainMenu;
                ConsoleAction::None
            }
            UiTarget::EditorPagePrev => {
                let n = config.pages.len();
                if n > 0 {
                    let cur = self.editor_page_idx as usize;
                    self.editor_page_idx = if cur == 0 { (n - 1) as u8 } else { (cur - 1) as u8 };
                }
                ConsoleAction::None
            }
            UiTarget::EditorPageNext => {
                let n = config.pages.len();
                if n > 0 {
                    self.editor_page_idx = ((self.editor_page_idx as usize + 1) % n) as u8;
                }
                ConsoleAction::None
            }
            UiTarget::EditorAddPage => {
                if config.pages.len() < MAX_PAGES {
                    let mut title: heapless::String<24> = heapless::String::new();
                    let _ = write!(title, "Custom {}", config.pages.len() + 1);
                    let p = PageConfig::new(title.as_str(), 4, 3);
                    if config.pages.push(p).is_ok() {
                        self.editor_page_idx = (config.pages.len() - 1) as u8;
                        self.set_status("ADDED NEW PAGE");
                        return ConsoleAction::SaveConfig;
                    }
                }
                ConsoleAction::None
            }
            UiTarget::EditorCell(col, row) => {
                let page_idx = (self.editor_page_idx as usize).min(config.pages.len().saturating_sub(1));
                let found = config.pages[page_idx].tiles.iter().position(|t| {
                    col >= t.col
                        && col < t.col.saturating_add(t.col_span)
                        && row >= t.row
                        && row < t.row.saturating_add(t.row_span)
                });
                match found {
                    Some(idx) => {
                        self.editing_tile_idx = Some(idx);
                        self.draft_tile = config.pages[page_idx].tiles[idx].clone();
                    }
                    None => {
                        self.editing_tile_idx = None;
                        self.draft_tile = TileConfig::signal(
                            col,
                            row,
                            1,
                            1,
                            iso11783_data::decode::SignalId::EngineRpm,
                            0,
                        );
                    }
                }
                self.screen = ConsoleScreen::TileEditor;
                ConsoleAction::None
            }
            UiTarget::TileCancel => {
                self.screen = ConsoleScreen::PageEditor;
                ConsoleAction::None
            }
            UiTarget::TilePickSignal => {
                self.picker_scroll = 0;
                self.screen = ConsoleScreen::SignalPicker;
                ConsoleAction::None
            }
            UiTarget::TileWidget(kind) => {
                self.draft_tile.widget = kind;
                ConsoleAction::None
            }
            UiTarget::TileSpan(cs, rs) => {
                let mut candidate = self.draft_tile.clone();
                candidate.col_span = cs;
                candidate.row_span = rs;
                let page = self.editor_page(config);
                if page.can_place(&candidate, self.editing_tile_idx).is_ok() {
                    self.draft_tile.col_span = cs;
                    self.draft_tile.row_span = rs;
                }
                ConsoleAction::None
            }
            UiTarget::TileDelete => {
                if let Some(idx) = self.editing_tile_idx {
                    let pi = (self.editor_page_idx as usize).min(config.pages.len().saturating_sub(1));
                    if idx < config.pages[pi].tiles.len() {
                        config.pages[pi].tiles.remove(idx);
                    }
                    self.screen = ConsoleScreen::PageEditor;
                    self.set_status("TILE REMOVED");
                    return ConsoleAction::SaveConfig;
                }
                ConsoleAction::None
            }
            UiTarget::TileSave => {
                let pi = (self.editor_page_idx as usize).min(config.pages.len().saturating_sub(1));
                let res = match self.editing_tile_idx {
                    Some(idx) if idx < config.pages[pi].tiles.len() => {
                        match config.pages[pi].can_place(&self.draft_tile, Some(idx)) {
                            Ok(()) => {
                                config.pages[pi].tiles[idx] = self.draft_tile.clone();
                                Ok(())
                            }
                            Err(e) => Err(e),
                        }
                    }
                    _ => config.pages[pi].add_tile(self.draft_tile.clone()),
                };
                match res {
                    Ok(()) => {
                        config.system.active_page_idx = self.editor_page_idx;
                        self.screen = ConsoleScreen::PageEditor;
                        self.set_status("TILE SAVED");
                        ConsoleAction::SaveConfig
                    }
                    Err(LayoutError::Overlap) => {
                        self.set_status("ERROR: SPAN OVERLAPS TILE");
                        ConsoleAction::None
                    }
                    Err(LayoutError::OutOfBounds) => {
                        self.set_status("ERROR: SPAN OUT OF GRID");
                        ConsoleAction::None
                    }
                    Err(_) => {
                        self.set_status("ERROR: CANNOT PLACE TILE");
                        ConsoleAction::None
                    }
                }
            }
            UiTarget::PickerBack => {
                self.screen = ConsoleScreen::TileEditor;
                ConsoleAction::None
            }
            UiTarget::PickerGroup(g) => {
                self.picker_group = g;
                self.picker_scroll = 0;
                ConsoleAction::None
            }
            UiTarget::PickerPrev => {
                self.picker_scroll = self.picker_scroll.saturating_sub(PICKER_ROWS_PER_PAGE);
                ConsoleAction::None
            }
            UiTarget::PickerNext => {
                let len = group_entries(self.picker_group).len();
                if self.picker_scroll + PICKER_ROWS_PER_PAGE < len {
                    self.picker_scroll += PICKER_ROWS_PER_PAGE;
                }
                ConsoleAction::None
            }
            UiTarget::PickerItem(row) => {
                let entries = group_entries(self.picker_group);
                if let Some(entry) = entries.get(self.picker_scroll + row) {
                    self.draft_tile.source = entry.source;
                    self.draft_tile.label_override = None;
                    let _ = self.draft_tile.label_override.take();
                    self.screen = ConsoleScreen::TileEditor;
                }
                ConsoleAction::None
            }
            UiTarget::UnitsBack => {
                self.screen = ConsoleScreen::MainMenu;
                ConsoleAction::None
            }
            UiTarget::PresetMetricAu => {
                config.unit_profile = units::UnitProfile::metric_au();
                self.set_status("UNITS: METRIC AU");
                ConsoleAction::SaveConfig
            }
            UiTarget::PresetNautical => {
                config.unit_profile = units::UnitProfile::nautical();
                self.set_status("UNITS: NAUTICAL");
                ConsoleAction::SaveConfig
            }
            UiTarget::PresetImperial => {
                config.unit_profile = units::UnitProfile::imperial();
                self.set_status("UNITS: IMPERIAL");
                ConsoleAction::SaveConfig
            }
            UiTarget::UnitSpeedCycle => {
                Self::cycle_category_unit(
                    config,
                    CategoryId::SpeedVessel,
                    &[ucat::KNOT, ucat::KILOMETRE_PER_HOUR, ucat::MILE_PER_HOUR],
                );
                ConsoleAction::SaveConfig
            }
            UiTarget::UnitTempCycle => {
                Self::cycle_category_unit(
                    config,
                    CategoryId::Temperature,
                    &[ucat::CELSIUS, ucat::FAHRENHEIT, ucat::KELVIN],
                );
                ConsoleAction::SaveConfig
            }
            UiTarget::UnitPressureCycle => {
                Self::cycle_category_unit(
                    config,
                    CategoryId::Pressure,
                    &[ucat::KILOPASCAL, ucat::BAR, ucat::PSI],
                );
                ConsoleAction::SaveConfig
            }
            UiTarget::UnitDepthCycle => {
                Self::cycle_category_unit(
                    config,
                    CategoryId::Depth,
                    &[ucat::METRE, ucat::FOOT, ucat::FATHOM],
                );
                ConsoleAction::SaveConfig
            }
            UiTarget::BusBack => {
                self.screen = ConsoleScreen::MainMenu;
                ConsoleAction::None
            }
            UiTarget::SwitchProfile => {
                let preset = config.unit_profile.clone();
                let bus = config.system.bus_mode;
                let next_profile = match config.system.active_profile {
                    AppProfile::Boat => AppProfile::BatteryMonitor,
                    AppProfile::BatteryMonitor => AppProfile::Boat,
                };
                *config = match next_profile {
                    AppProfile::Boat => ConsoleConfig::default_boat(),
                    AppProfile::BatteryMonitor => ConsoleConfig::default_battery(),
                };
                config.unit_profile = preset;
                config.system.bus_mode = bus;
                self.editor_page_idx = 0;
                node.cache.clear();
                self.set_status(match next_profile {
                    AppProfile::Boat => "PROFILE: BOAT N2K",
                    AppProfile::BatteryMonitor => "PROFILE: BATTERY",
                });
                if self.sim_active {
                    ConsoleAction::StartSim(next_profile)
                } else {
                    ConsoleAction::SaveConfig
                }
            }
            UiTarget::ToggleBusMode => {
                let next = match config.system.bus_mode {
                    BusMode::Active => BusMode::ListenOnly,
                    BusMode::ListenOnly => BusMode::Active,
                };
                config.system.bus_mode = next;
                node.set_bus_mode(next);
                ConsoleAction::SaveConfig
            }
            UiTarget::ResetTrips => {
                node.trips.reset();
                self.set_status("TRIPS RESET TO 0");
                ConsoleAction::SaveConfig
            }
            UiTarget::ResetElem(elem) => {
                self.reset_element = Some(elem);
                ConsoleAction::None
            }
            UiTarget::ResetElemAll => {
                self.reset_element = None;
                ConsoleAction::None
            }
            UiTarget::ConfirmChargeReset => {
                match self.reset_element {
                    Some(e) => {
                        let _ = node.queue_battery_charge_reset(e);
                        self.set_status("SENT CHARGE RESET");
                    }
                    None => {
                        for e in 10u16..=13 {
                            let _ = node.queue_battery_charge_reset(e);
                        }
                        self.set_status("SENT CHARGE RESET (ALL)");
                    }
                }
                self.screen = ConsoleScreen::MainMenu;
                ConsoleAction::FlushTx
            }
            UiTarget::ConfirmUsbFlash => {
                self.set_status("REBOOTING TO USB FLASH");
                ConsoleAction::RebootToUsbFlash
            }
            UiTarget::CancelModal => {
                self.screen = ConsoleScreen::MainMenu;
                ConsoleAction::None
            }
        }
    }

    pub fn handle_touch(
        &mut self,
        config: &mut ConsoleConfig,
        node: &mut ConsoleBusNode,
        _now_ms: u64,
        ev: TouchEvent,
    ) -> ConsoleAction {
        match ev {
            TouchEvent::Pressed(x, y) | TouchEvent::Held(x, y) => {
                self.pressed_target = self.hit_target(config, Point::new(x as i32, y as i32));
                ConsoleAction::None
            }
            TouchEvent::Released(x, y) => {
                self.pressed_target = None;
                let rel = Point::new(x as i32, y as i32);
                if let Some(target) = self.hit_target(config, rel) {
                    return self.apply_target(config, node, target);
                }
                ConsoleAction::None
            }
        }
    }

    fn is_pressed_target(&self, target: UiTarget) -> bool {
        self.pressed_target == Some(target)
    }

    fn draw_top_header<D: DrawTarget<Color = Rgb565>>(
        &self,
        target: &mut D,
        title: &str,
        back_target: Option<(UiTarget, &str)>,
        config: &ConsoleConfig,
    ) {
        let _ = Rectangle::new(Point::zero(), Size::new(SCREEN_W, TOP_BAR_H as u32))
            .into_styled(
                PrimitiveStyleBuilder::new()
                    .fill_color(HEADER_BG)
                    .stroke_color(BORDER)
                    .stroke_width(1)
                    .build(),
            )
            .draw(target);

        draw_text_aligned(
            target,
            &FONT_TITLE,
            title,
            Point::new(20, TOP_BAR_H / 2),
            VerticalPosition::Center,
            HorizontalAlignment::Left,
            TEXT_PRI,
        );

        if let Some((bt, lbl)) = back_target {
            if let Some(r) = self.target_rect(config, bt) {
                draw_button(target, r, lbl, false, false, false, None);
            }
        }
    }

    fn draw_dashboard<D: DrawTarget<Color = Rgb565>>(
        &mut self,
        target: &mut D,
        config: &ConsoleConfig,
        node: &ConsoleBusNode,
        now_ms: u64,
        force_full: bool,
    ) -> bool {
        let bi = self.dirty.begin_frame();
        let need_bg = force_full || self.dirty.needs_full[bi];
        let page = self.active_page(config);

        let pressed_dash: u8 = match self.pressed_target {
            Some(UiTarget::PrevPage) => 1,
            Some(UiTarget::NextPage) => 2,
            Some(UiTarget::OpenMenu) => 3,
            _ => 0,
        };

        // Compute header hash (excluding rx_count)
        let mut h_hdr = fnv1a_bytes(0x517c_c1b7, page.title.as_bytes());
        h_hdr = fnv1a_bytes(
            h_hdr,
            &[
                config.system.active_page_idx,
                config.pages.len() as u8,
                config.system.bus_mode as u8,
                config.system.active_profile as u8,
                self.sim_active as u8,
                self.can_active as u8,
                pressed_dash,
            ],
        );

        let mut h_rx = fnv1a_bytes(0x9e37_79b9, &node.rx_count.to_le_bytes());
        h_rx = fnv1a_bytes(h_rx, &node.err_count.to_le_bytes());

        if need_bg {
            let mut excl: heapless::Vec<Rectangle, 48> = heapless::Vec::new();
            for tile in page.tiles.iter().take(MAX_TILES_PER_PAGE) {
                let rect = tile_rect(
                    page.cols,
                    page.rows,
                    tile.col,
                    tile.row,
                    tile.col_span,
                    tile.row_span,
                );
                push_rounded_exclusion(&mut excl, rect, 10);
            }
            fill_bg_excluding_rects(
                target,
                Rectangle::new(
                    Point::new(0, TOP_BAR_H),
                    Size::new(SCREEN_W, SCREEN_H - TOP_BAR_H as u32),
                ),
                &excl,
                BG,
            );
        }

        let header_dirty = need_bg || self.dirty.header_hash[bi] != h_hdr;
        let rx_dirty = header_dirty || self.dirty.rx_hash[bi] != h_rx;

        if header_dirty {
            let mut hdr_excl: heapless::Vec<Rectangle, 8> = heapless::Vec::new();
            for tgt in [UiTarget::PrevPage, UiTarget::NextPage, UiTarget::OpenMenu] {
                if let Some(r) = self.target_rect(config, tgt) {
                    push_rounded_exclusion(&mut hdr_excl, r, 8);
                }
            }
            fill_bg_excluding_rects(
                target,
                Rectangle::new(Point::zero(), Size::new(SCREEN_W, TOP_BAR_H as u32)),
                &hdr_excl,
                HEADER_BG,
            );

            if let Some(r) = self.target_rect(config, UiTarget::PrevPage) {
                draw_button(
                    target,
                    r,
                    "",
                    false,
                    false,
                    self.is_pressed_target(UiTarget::PrevPage),
                    Some(ButtonIcon::NavLeft),
                );
            }
            let mut title_line: heapless::String<48> = heapless::String::new();
            let _ = write!(
                title_line,
                "{} ({}/{})",
                page.title.as_str(),
                config.system.active_page_idx + 1,
                config.pages.len().max(1)
            );
            draw_text_aligned(
                target,
                &FONT_UI,
                title_line.as_str(),
                Point::new(70, TOP_BAR_H / 2),
                VerticalPosition::Center,
                HorizontalAlignment::Left,
                TEXT_PRI,
            );
            if let Some(r) = self.target_rect(config, UiTarget::NextPage) {
                draw_button(
                    target,
                    r,
                    "",
                    false,
                    false,
                    self.is_pressed_target(UiTarget::NextPage),
                    Some(ButtonIcon::NavRight),
                );
            }
            // Bus status badge sits cleanly right next to '>' button, outside HEADER_RX_RECT.
            let pill = Rectangle::new(Point::new(424, 12), Size::new(34, 24));
            let pill_col = if self.can_active { GREEN_OK } else { ACCENT };
            draw_text_aligned(
                target,
                &FONT_LABEL,
                self.bus_pill_label(config),
                Point::new(pill.top_left.x, TOP_BAR_H / 2),
                VerticalPosition::Center,
                HorizontalAlignment::Left,
                pill_col,
            );

            if let Some(r) = self.target_rect(config, UiTarget::OpenMenu) {
                draw_button(
                    target,
                    r,
                    "MENU",
                    false,
                    false,
                    self.is_pressed_target(UiTarget::OpenMenu),
                    Some(ButtonIcon::Settings),
                );
            }
        } else if rx_dirty {
            // Sub-rect partial repaint ONLY inside HEADER_RX_RECT!
            let _ = target.fill_solid(&HEADER_RX_RECT, HEADER_BG);
        }

        if rx_dirty {
            let mut rx_txt: heapless::String<24> = heapless::String::new();
            let _ = write!(rx_txt, "RX:{} E:{}", node.rx_count, node.err_count);
            draw_text_aligned(
                target,
                &FONT_LABEL,
                rx_txt.as_str(),
                Point::new(HEADER_RX_RECT.top_left.x + (HEADER_RX_RECT.size.width as i32) / 2, HEADER_RX_RECT.top_left.y + 16),
                VerticalPosition::Center,
                HorizontalAlignment::Center,
                ACCENT,
            );
        }

        let tile_count = page.tiles.len().min(MAX_TILES_PER_PAGE);
        let count_changed = need_bg || self.dirty.tile_count[bi] != tile_count;
        let mut any_tile_wrote = false;

        let mut new_out_hashes = [0u32; MAX_TILES_PER_PAGE];
        let mut new_val_hashes = [0u32; MAX_TILES_PER_PAGE];

        for (i, tile) in page.tiles.iter().take(tile_count).enumerate() {
            let rect = tile_rect(
                page.cols,
                page.rows,
                tile.col,
                tile.row,
                tile.col_span,
                tile.row_span,
            );
            let view = self.build_tile_view(tile, config, node, now_ms);

            let mut ho = fnv1a_bytes(0x811c_9dc5, view.label.as_bytes());
            ho = fnv1a_bytes(ho, view.unit.as_bytes());
            ho = fnv1a_bytes(ho, &[view.stale as u8, view.is_hero as u8, view.in_redline as u8, view.widget as u8]);
            ho = fnv1a_bytes(ho, &rect.top_left.x.to_le_bytes());
            ho = fnv1a_bytes(ho, &rect.top_left.y.to_le_bytes());
            ho = fnv1a_bytes(ho, &rect.size.width.to_le_bytes());
            ho = fnv1a_bytes(ho, &rect.size.height.to_le_bytes());
            new_out_hashes[i] = ho;

            let mut hv = fnv1a_bytes(0x517c_c1b7, view.number.as_bytes());
            hv = fnv1a_bytes(hv, view.unit.as_bytes());
            let frac_bits = view.norm_fraction.map_or(u32::MAX, |f| (f * 1000.0) as u32);
            hv = fnv1a_bytes(hv, &frac_bits.to_le_bytes());
            new_val_hashes[i] = hv;

            let out_dirty = count_changed || self.dirty.tile_outline_hash[bi][i] != ho;
            let val_dirty = out_dirty || self.dirty.tile_value_hash[bi][i] != hv;

            if out_dirty || val_dirty {
                any_tile_wrote = true;
                draw_tile(target, rect, &view, out_dirty, val_dirty);
            }
        }

        let wrote = need_bg || header_dirty || rx_dirty || any_tile_wrote;
        self.dirty.needs_full[bi] = false;
        self.dirty.header_hash[bi] = h_hdr;
        self.dirty.rx_hash[bi] = h_rx;
        self.dirty.tile_count[bi] = tile_count;
        self.dirty.tile_outline_hash[bi] = new_out_hashes;
        self.dirty.tile_value_hash[bi] = new_val_hashes;
        self.dirty.commit_frame(wrote);
        wrote
    }

    fn compute_non_dash_hash(&self, config: &ConsoleConfig) -> u32 {
        let mut h = fnv1a_bytes(0x811c_9dc5, &[self.screen as u8, self.editor_page_idx, self.picker_group as u8]);
        h = fnv1a_bytes(h, &self.picker_scroll.to_le_bytes());
        h = fnv1a_bytes(h, &[self.reset_element.unwrap_or(255) as u8, config.system.active_profile as u8, config.system.bus_mode as u8, config.unit_profile.base_preset as u8]);
        h = fnv1a_bytes(h, self.status_msg.as_bytes());
        match self.screen {
            ConsoleScreen::TileEditor => {
                h = fnv1a_bytes(
                    h,
                    &[
                        self.draft_tile.col,
                        self.draft_tile.row,
                        self.draft_tile.col_span,
                        self.draft_tile.row_span,
                        self.draft_tile.widget as u8,
                        self.editing_tile_idx.is_some() as u8,
                    ],
                );
            }
            ConsoleScreen::UnitSettings => {
                for cat in [CategoryId::SpeedVessel, CategoryId::Temperature, CategoryId::Pressure, CategoryId::Depth] {
                    if let Some(fmt) = config.unit_profile.format_si(cat, 0.0) {
                        h = fnv1a_bytes(h, fmt.unit_text.as_bytes());
                    }
                }
            }
            _ => {}
        }
        h
    }

    fn compute_sub_panel_hash(&self, node: &ConsoleBusNode) -> u32 {
        match self.screen {
            ConsoleScreen::MainMenu => {
                let mut h = fnv1a_bytes(0x517c_c1b7, self.status_msg.as_bytes());
                h = fnv1a_bytes(h, &node.rx_count.to_le_bytes());
                fnv1a_bytes(h, &node.tx_count.to_le_bytes())
            }
            ConsoleScreen::BusSettings => {
                let mut h = fnv1a_bytes(0x517c_c1b7, &[node.claimed_address().unwrap_or(255)]);
                h = fnv1a_bytes(h, &node.rx_count.to_le_bytes());
                h = fnv1a_bytes(h, &node.tx_count.to_le_bytes());
                h = fnv1a_bytes(h, &node.err_count.to_le_bytes());
                h = fnv1a_bytes(h, &node.trips.fuel_used_m3.to_bits().to_le_bytes());
                h = fnv1a_bytes(h, &node.trips.distance_m.to_bits().to_le_bytes());
                fnv1a_bytes(h, &node.trips.engine_run_s.to_bits().to_le_bytes())
            }
            _ => 0,
        }
    }

    fn draw_main_menu_footer_text<D: DrawTarget<Color = Rgb565>>(
        &self,
        target: &mut D,
        node: &ConsoleBusNode,
    ) {
        let mut ftxt: heapless::String<80> = heapless::String::new();
        let _ = write!(
            ftxt,
            "STATUS: {}   RX: {}   TX: {}",
            self.status_msg.as_str(),
            node.rx_count,
            node.tx_count
        );
        draw_text_aligned(
            target,
            &FONT_LABEL,
            ftxt.as_str(),
            Point::new(400, 436),
            VerticalPosition::Center,
            HorizontalAlignment::Center,
            ACCENT,
        );
    }

    fn draw_bus_stats_text<D: DrawTarget<Color = Rgb565>>(
        &self,
        target: &mut D,
        node: &ConsoleBusNode,
    ) {
        let mut l1: heapless::String<64> = heapless::String::new();
        let _ = write!(
            l1,
            "Claimed Addr: {:?}   RX: {}   TX: {}   Errors: {}",
            node.claimed_address(),
            node.rx_count,
            node.tx_count,
            node.err_count
        );
        draw_text_aligned(
            target,
            &FONT_UI,
            l1.as_str(),
            Point::new(48, 316),
            VerticalPosition::Top,
            HorizontalAlignment::Left,
            TEXT_PRI,
        );
        let mut l2: heapless::String<64> = heapless::String::new();
        let _ = write!(
            l2,
            "Trips: Fuel {:.2} L | Dist {:.2} km | Eng {:.2} h",
            node.trips.fuel_used_m3 * 1000.0,
            node.trips.distance_m / 1000.0,
            node.trips.engine_run_s / 3600.0
        );
        draw_text_aligned(
            target,
            &FONT_UI,
            l2.as_str(),
            Point::new(48, 366),
            VerticalPosition::Top,
            HorizontalAlignment::Left,
            ACCENT,
        );
    }

    fn draw_non_dashboard<D: DrawTarget<Color = Rgb565>>(
        &mut self,
        target: &mut D,
        config: &ConsoleConfig,
        node: &ConsoleBusNode,
        now_ms: u64,
        force_full: bool,
    ) -> bool {
        let bi = self.dirty.begin_frame();
        let h = self.compute_non_dash_hash(config);
        let sub_hash = self.compute_sub_panel_hash(node);
        let need_full = force_full || self.dirty.needs_full[bi] || self.dirty.screen_hash[bi] != h;
        let sub_dirty = !need_full && sub_hash != 0 && self.dirty.sub_panel_hash[bi] != sub_hash;
        if !need_full && !sub_dirty {
            return false;
        }

        if sub_dirty {
            match self.screen {
                ConsoleScreen::MainMenu => {
                    let _ = target.fill_solid(
                        &Rectangle::new(Point::new(32, 416), Size::new(736, 40)),
                        CARD_BG,
                    );
                    self.draw_main_menu_footer_text(target, node);
                }
                ConsoleScreen::BusSettings => {
                    let _ = target.fill_solid(
                        &Rectangle::new(Point::new(34, 292), Size::new(732, 148)),
                        CARD_BG,
                    );
                    self.draw_bus_stats_text(target, node);
                }
                _ => {}
            }
            self.dirty.sub_panel_hash[bi] = sub_hash;
            self.dirty.commit_frame(true);
            return true;
        }

        let bg_rect = match self.screen {
            ConsoleScreen::MainMenu
            | ConsoleScreen::PageEditor
            | ConsoleScreen::TileEditor
            | ConsoleScreen::SignalPicker
            | ConsoleScreen::UnitSettings
            | ConsoleScreen::BusSettings => Rectangle::new(
                Point::new(0, TOP_BAR_H),
                Size::new(SCREEN_W, SCREEN_H - TOP_BAR_H as u32),
            ),
            _ => Rectangle::new(Point::zero(), Size::new(SCREEN_W, SCREEN_H)),
        };

        let mut excl: heapless::Vec<Rectangle, 48> = heapless::Vec::new();
        match self.screen {
            ConsoleScreen::BootDisclaimer => {
                push_rounded_exclusion(
                    &mut excl,
                    Rectangle::new(Point::new(24, 24), Size::new(752, 240)),
                    10,
                );
                for tgt in [
                    UiTarget::StartSimBoat,
                    UiTarget::StartSimBatt,
                    UiTarget::StartCan,
                ] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        push_rounded_exclusion(&mut excl, r, 8);
                    }
                }
            }
            ConsoleScreen::MainMenu => {
                for tgt in [
                    UiTarget::MenuPages,
                    UiTarget::MenuUnits,
                    UiTarget::MenuBus,
                    UiTarget::MenuResetCharge,
                    UiTarget::MenuUsbFlash,
                ] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        push_rounded_exclusion(&mut excl, r, 8);
                    }
                }
                push_rounded_exclusion(
                    &mut excl,
                    Rectangle::new(Point::new(28, 412), Size::new(744, 48)),
                    8,
                );
            }
            ConsoleScreen::PageEditor => {
                let page = self.editor_page(config);
                let mut occupied = [[false; 6]; 6];
                for tile in &page.tiles {
                    let r = tile_rect(
                        page.cols,
                        page.rows,
                        tile.col,
                        tile.row,
                        tile.col_span,
                        tile.row_span,
                    );
                    push_rounded_exclusion(&mut excl, r, 10);
                    for dr in 0..tile.row_span {
                        for dc in 0..tile.col_span {
                            let cc = (tile.col + dc) as usize;
                            let rr = (tile.row + dr) as usize;
                            if cc < 6 && rr < 6 {
                                occupied[rr][cc] = true;
                            }
                        }
                    }
                }
                for row in 0..page.rows {
                    for col in 0..page.cols {
                        if (col as usize) < 6
                            && (row as usize) < 6
                            && occupied[row as usize][col as usize]
                        {
                            continue;
                        }
                        let r = tile_rect(page.cols, page.rows, col, row, 1, 1);
                        push_rounded_exclusion(&mut excl, r, 10);
                    }
                }
            }
            ConsoleScreen::TileEditor => {
                for tgt in [
                    UiTarget::TilePickSignal,
                    UiTarget::TileWidget(WidgetKind::NumericCard),
                    UiTarget::TileWidget(WidgetKind::BarGauge),
                    UiTarget::TileWidget(WidgetKind::ArcDial),
                    UiTarget::TileSpan(1, 1),
                    UiTarget::TileSpan(2, 1),
                    UiTarget::TileSpan(1, 2),
                    UiTarget::TileSpan(2, 2),
                    UiTarget::TileSave,
                ] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        push_rounded_exclusion(&mut excl, r, 8);
                    }
                }
                if self.editing_tile_idx.is_some() {
                    if let Some(r) = self.target_rect(config, UiTarget::TileDelete) {
                        push_rounded_exclusion(&mut excl, r, 8);
                    }
                }
            }
            ConsoleScreen::SignalPicker => {
                for &g in PickerGroup::ALL {
                    if let Some(r) = self.target_rect(config, UiTarget::PickerGroup(g)) {
                        push_rounded_exclusion(&mut excl, r, 8);
                    }
                }
                let entries = group_entries(self.picker_group);
                let visible_rows = entries
                    .len()
                    .saturating_sub(self.picker_scroll)
                    .min(PICKER_ROWS_PER_PAGE);
                for row in 0..visible_rows {
                    if let Some(r) = self.target_rect(config, UiTarget::PickerItem(row)) {
                        push_rounded_exclusion(&mut excl, r, 8);
                    }
                }
                for tgt in [UiTarget::PickerPrev, UiTarget::PickerNext] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        push_rounded_exclusion(&mut excl, r, 8);
                    }
                }
            }
            ConsoleScreen::UnitSettings => {
                for tgt in [
                    UiTarget::PresetMetricAu,
                    UiTarget::PresetNautical,
                    UiTarget::PresetImperial,
                    UiTarget::UnitSpeedCycle,
                    UiTarget::UnitTempCycle,
                    UiTarget::UnitPressureCycle,
                    UiTarget::UnitDepthCycle,
                ] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        push_rounded_exclusion(&mut excl, r, 8);
                    }
                }
            }
            ConsoleScreen::BusSettings => {
                for tgt in [
                    UiTarget::SwitchProfile,
                    UiTarget::ToggleBusMode,
                    UiTarget::ResetTrips,
                ] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        push_rounded_exclusion(&mut excl, r, 8);
                    }
                }
                push_rounded_exclusion(
                    &mut excl,
                    Rectangle::new(Point::new(28, 286), Size::new(744, 160)),
                    10,
                );
            }
            ConsoleScreen::BatteryResetConfirm => {
                push_rounded_exclusion(
                    &mut excl,
                    Rectangle::new(Point::new(100, 68), Size::new(600, 336)),
                    12,
                );
            }
            ConsoleScreen::UsbFlashConfirm => {
                push_rounded_exclusion(
                    &mut excl,
                    Rectangle::new(Point::new(100, 82), Size::new(600, 316)),
                    12,
                );
            }
            ConsoleScreen::Dashboard => {}
        }
        fill_bg_excluding_rects(target, bg_rect, &excl, BG);

        match self.screen {
            ConsoleScreen::BootDisclaimer => {
                let card = Rectangle::new(Point::new(24, 24), Size::new(752, 240));
                let _ = RoundedRectangle::with_equal_corners(card, Size::new(10, 10))
                    .into_styled(
                        PrimitiveStyleBuilder::new()
                            .fill_color(CARD_BG)
                            .stroke_color(BORDER)
                            .stroke_width(2)
                            .build(),
                    )
                    .draw(target);

                draw_text_aligned(
                    target,
                    &FONT_TITLE,
                    "CANOT MARINE & BATTERY CONSOLE",
                    Point::new(400, 56),
                    VerticalPosition::Center,
                    HorizontalAlignment::Center,
                    ACCENT,
                );
                draw_text_aligned(
                    target,
                    &FONT_UI,
                    "AUXILIARY INSTRUMENTATION DISPLAY ONLY",
                    Point::new(400, 96),
                    VerticalPosition::Center,
                    HorizontalAlignment::Center,
                    AMBER,
                );
                draw_wrapped_lines(
                    target,
                    &FONT_LABEL,
                    "Do not rely on this display as your sole navigation, depth, or engine monitor.\nVerify critical parameters against certified primary instruments.",
                    Rectangle::new(Point::new(48, 128), Size::new(704, 68)),
                    22,
                    HorizontalAlignment::Center,
                    TEXT_DIM,
                );
                draw_text_aligned(
                    target,
                    &FONT_UI,
                    "Select internal simulator (keeps USB active) or live CAN bus:",
                    Point::new(400, 226),
                    VerticalPosition::Center,
                    HorizontalAlignment::Center,
                    TEXT_PRI,
                );

                for (tgt, lbl, active, ico) in [
                    (UiTarget::StartSimBoat, "SIM: BOAT N2K", true, Some(ButtonIcon::Edit)),
                    (UiTarget::StartSimBatt, "SIM: BATTERY", false, Some(ButtonIcon::Battery)),
                    (UiTarget::StartCan, "START CAN BUS", false, Some(ButtonIcon::Settings)),
                ] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        draw_button(target, r, lbl, active, false, false, ico);
                    }
                }
            }
            ConsoleScreen::MainMenu => {
                self.draw_top_header(
                    target,
                    "CONSOLE MENU",
                    Some((UiTarget::MenuBack, "BACK TO DASH")),
                    config,
                );
                for (tgt, lbl, danger, ico) in [
                    (UiTarget::MenuPages, "PAGES & TILE EDITOR", false, Some(ButtonIcon::Edit)),
                    (UiTarget::MenuUnits, "UNITS & FORMATTING", false, Some(ButtonIcon::Settings)),
                    (UiTarget::MenuBus, "BUS, PROFILE & TRIPS", false, Some(ButtonIcon::Check)),
                    (UiTarget::MenuResetCharge, "RESET BATTERY CHARGE", true, Some(ButtonIcon::Battery)),
                    (UiTarget::MenuUsbFlash, "REBOOT TO USB FLASH", false, Some(ButtonIcon::Usb)),
                ] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        draw_button(target, r, lbl, false, danger, false, ico);
                    }
                }

                let footer = Rectangle::new(Point::new(28, 412), Size::new(744, 48));
                let _ = RoundedRectangle::with_equal_corners(footer, Size::new(8, 8))
                    .into_styled(
                        PrimitiveStyleBuilder::new()
                            .fill_color(CARD_BG)
                            .stroke_color(BORDER)
                            .stroke_width(1)
                            .build(),
                    )
                    .draw(target);
                self.draw_main_menu_footer_text(target, node);
            }
            ConsoleScreen::PageEditor => {
                let _ = Rectangle::new(Point::zero(), Size::new(SCREEN_W, TOP_BAR_H as u32))
                    .into_styled(
                        PrimitiveStyleBuilder::new()
                            .fill_color(HEADER_BG)
                            .stroke_color(BORDER)
                            .stroke_width(1)
                            .build(),
                    )
                    .draw(target);

                if let Some(r) = self.target_rect(config, UiTarget::EditorPagePrev) {
                    draw_button(target, r, "", false, false, false, Some(ButtonIcon::NavLeft));
                }
                let page = self.editor_page(config);
                let mut pt: heapless::String<36> = heapless::String::new();
                let _ = write!(
                    pt,
                    "Edit: {} ({}/{})",
                    page.title.as_str(),
                    self.editor_page_idx + 1,
                    config.pages.len().max(1)
                );
                draw_text_aligned(
                    target,
                    &FONT_UI,
                    pt.as_str(),
                    Point::new(66, TOP_BAR_H / 2),
                    VerticalPosition::Center,
                    HorizontalAlignment::Left,
                    TEXT_PRI,
                );
                if let Some(r) = self.target_rect(config, UiTarget::EditorPageNext) {
                    draw_button(target, r, "", false, false, false, Some(ButtonIcon::NavRight));
                }
                if config.pages.len() < MAX_PAGES {
                    if let Some(r) = self.target_rect(config, UiTarget::EditorAddPage) {
                        draw_button(target, r, "NEW PAGE", false, false, false, Some(ButtonIcon::Plus));
                    }
                }
                if let Some(r) = self.target_rect(config, UiTarget::EditorBack) {
                    draw_button(target, r, "DONE", true, false, false, Some(ButtonIcon::Check));
                }

                // Draw existing tiles + '+' empty cells
                let mut occupied = [[false; 6]; 6];
                for tile in &page.tiles {
                    let r = tile_rect(page.cols, page.rows, tile.col, tile.row, tile.col_span, tile.row_span);
                    for dr in 0..tile.row_span {
                        for dc in 0..tile.col_span {
                            let cc = (tile.col + dc) as usize;
                            let rr = (tile.row + dr) as usize;
                            if cc < 6 && rr < 6 {
                                occupied[rr][cc] = true;
                            }
                        }
                    }
                    let _ = RoundedRectangle::with_equal_corners(r, Size::new(10, 10))
                        .into_styled(
                            PrimitiveStyleBuilder::new()
                                .fill_color(CARD_HERO_BG)
                                .stroke_color(ACCENT)
                                .stroke_width(2)
                                .build(),
                        )
                        .draw(target);
                    let lbl = tile
                        .label_override
                        .as_deref()
                        .unwrap_or_else(|| source_default_label(tile.source));
                    draw_text_aligned(
                        target,
                        &FONT_UI,
                        lbl,
                        Point::new(r.center().x, r.center().y - 12),
                        VerticalPosition::Center,
                        HorizontalAlignment::Center,
                        TEXT_PRI,
                    );
                    let kind_txt = match tile.widget {
                        WidgetKind::NumericCard => "Numeric",
                        WidgetKind::BarGauge => "Bar Gauge",
                        WidgetKind::ArcDial => "Arc Dial",
                    };
                    let mut meta_txt: heapless::String<32> = heapless::String::new();
                    let _ = write!(meta_txt, "{} {}x{}", kind_txt, tile.col_span, tile.row_span);
                    draw_text_aligned(
                        target,
                        &FONT_LABEL,
                        meta_txt.as_str(),
                        Point::new(r.center().x, r.center().y + 14),
                        VerticalPosition::Center,
                        HorizontalAlignment::Center,
                        TEXT_DIM,
                    );
                }

                for row in 0..page.rows {
                    for col in 0..page.cols {
                        if (col as usize) < 6 && (row as usize) < 6 && occupied[row as usize][col as usize] {
                            continue;
                        }
                        let r = tile_rect(page.cols, page.rows, col, row, 1, 1);
                        let _ = RoundedRectangle::with_equal_corners(r, Size::new(10, 10))
                            .into_styled(
                                PrimitiveStyleBuilder::new()
                                    .fill_color(CARD_BG)
                                    .stroke_color(BORDER)
                                    .stroke_width(1)
                                    .build(),
                            )
                            .draw(target);
                        draw_text_aligned(
                            target,
                            &FONT_TITLE,
                            "+",
                            r.center(),
                            VerticalPosition::Center,
                            HorizontalAlignment::Center,
                            TEXT_DIM,
                        );
                    }
                }
            }
            ConsoleScreen::TileEditor => {
                let hdr = if self.editing_tile_idx.is_some() {
                    "EDIT TILE"
                } else {
                    "NEW TILE"
                };
                self.draw_top_header(target, hdr, Some((UiTarget::TileCancel, "CANCEL")), config);

                draw_text_aligned(
                    target,
                    &FONT_LABEL,
                    "SIGNAL / CALCULATED SOURCE:",
                    Point::new(28, 66),
                    VerticalPosition::Top,
                    HorizontalAlignment::Left,
                    TEXT_DIM,
                );
                if let Some(r) = self.target_rect(config, UiTarget::TilePickSignal) {
                    let mut sline: heapless::String<48> = heapless::String::new();
                    let _ = write!(
                        sline,
                        "SOURCE: {}   (TAP TO CHANGE)",
                        source_default_label(self.draft_tile.source)
                    );
                    draw_button(target, r, sline.as_str(), false, false, false, Some(ButtonIcon::Edit));
                }

                draw_text_aligned(
                    target,
                    &FONT_LABEL,
                    "WIDGET STYLE:",
                    Point::new(28, 172),
                    VerticalPosition::Top,
                    HorizontalAlignment::Left,
                    TEXT_DIM,
                );
                for (kind, lbl) in [
                    (WidgetKind::NumericCard, "NUMERIC CARD"),
                    (WidgetKind::BarGauge, "BAR GAUGE"),
                    (WidgetKind::ArcDial, "ARC DIAL"),
                ] {
                    if let Some(r) = self.target_rect(config, UiTarget::TileWidget(kind)) {
                        draw_button(
                            target,
                            r,
                            lbl,
                            self.draft_tile.widget == kind,
                            false,
                            false,
                            None,
                        );
                    }
                }

                draw_text_aligned(
                    target,
                    &FONT_LABEL,
                    "GRID SPAN SIZE:",
                    Point::new(28, 284),
                    VerticalPosition::Top,
                    HorizontalAlignment::Left,
                    TEXT_DIM,
                );
                let page = self.editor_page(config);
                for (cs, rs, lbl) in [
                    (1u8, 1u8, "1 x 1"),
                    (2u8, 1u8, "2 x 1"),
                    (1u8, 2u8, "1 x 2"),
                    (2u8, 2u8, "2 x 2"),
                ] {
                    if let Some(r) = self.target_rect(config, UiTarget::TileSpan(cs, rs)) {
                        let mut cand = self.draft_tile.clone();
                        cand.col_span = cs;
                        cand.row_span = rs;
                        let fits = page.can_place(&cand, self.editing_tile_idx).is_ok();
                        let active = self.draft_tile.col_span == cs && self.draft_tile.row_span == rs;
                        draw_button(
                            target,
                            r,
                            if fits { lbl } else { "NO FIT" },
                            active,
                            false,
                            false,
                            None,
                        );
                    }
                }

                if self.editing_tile_idx.is_some() {
                    if let Some(r) = self.target_rect(config, UiTarget::TileDelete) {
                        draw_button(target, r, "DELETE TILE", false, true, false, Some(ButtonIcon::Trash));
                    }
                }
                if let Some(r) = self.target_rect(config, UiTarget::TileSave) {
                    draw_button(target, r, "SAVE TILE", true, false, false, Some(ButtonIcon::Check));
                }
            }
            ConsoleScreen::SignalPicker => {
                self.draw_top_header(
                    target,
                    "SELECT SIGNAL SOURCE",
                    Some((UiTarget::PickerBack, "BACK")),
                    config,
                );
                for &g in PickerGroup::ALL {
                    if let Some(r) = self.target_rect(config, UiTarget::PickerGroup(g)) {
                        draw_button(
                            target,
                            r,
                            g.label(),
                            self.picker_group == g,
                            false,
                            false,
                            None,
                        );
                    }
                }
                let entries = group_entries(self.picker_group);
                for row in 0..PICKER_ROWS_PER_PAGE {
                    let Some(entry) = entries.get(self.picker_scroll + row) else {
                        break;
                    };
                    if let Some(r) = self.target_rect(config, UiTarget::PickerItem(row)) {
                        let preview_tile = TileConfig {
                            col: 0,
                            row: 0,
                            col_span: 1,
                            row_span: 1,
                            source: entry.source,
                            widget: WidgetKind::NumericCard,
                            label_override: None,
                            decimals_override: None,
                        };
                        let pv = self.build_tile_view(&preview_tile, config, node, now_ms);
                        let mut line: heapless::String<64> = heapless::String::new();
                        let _ = write!(line, "{}   [{} {}]", entry.label, pv.number.as_str(), pv.unit.as_str());
                        draw_button(
                            target,
                            r,
                            line.as_str(),
                            self.draft_tile.source == entry.source,
                            false,
                            false,
                            None,
                        );
                    }
                }
                if let Some(r) = self.target_rect(config, UiTarget::PickerPrev) {
                    draw_button(target, r, "PREV", false, false, false, Some(ButtonIcon::NavLeft));
                }
                let mut pg_lbl: heapless::String<24> = heapless::String::new();
                let total_pages = (entries.len() + PICKER_ROWS_PER_PAGE - 1) / PICKER_ROWS_PER_PAGE;
                let cur_p = self.picker_scroll / PICKER_ROWS_PER_PAGE + 1;
                let _ = write!(pg_lbl, "Page {} / {}", cur_p, total_pages.max(1));
                draw_text_aligned(
                    target,
                    &FONT_UI,
                    pg_lbl.as_str(),
                    Point::new(400, 438),
                    VerticalPosition::Center,
                    HorizontalAlignment::Center,
                    TEXT_DIM,
                );
                if let Some(r) = self.target_rect(config, UiTarget::PickerNext) {
                    draw_button(target, r, "NEXT", false, false, false, Some(ButtonIcon::NavRight));
                }
            }
            ConsoleScreen::UnitSettings => {
                self.draw_top_header(
                    target,
                    "UNITS & FORMATTING",
                    Some((UiTarget::UnitsBack, "BACK")),
                    config,
                );
                draw_text_aligned(
                    target,
                    &FONT_LABEL,
                    "BASE PRESET:",
                    Point::new(28, 68),
                    VerticalPosition::Top,
                    HorizontalAlignment::Left,
                    TEXT_DIM,
                );
                for (tgt, lbl, p) in [
                    (UiTarget::PresetMetricAu, "METRIC AU", PresetId::MetricAu),
                    (UiTarget::PresetNautical, "NAUTICAL", PresetId::Nautical),
                    (UiTarget::PresetImperial, "IMPERIAL", PresetId::Imperial),
                ] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        draw_button(
                            target,
                            r,
                            lbl,
                            config.unit_profile.base_preset == p,
                            false,
                            false,
                            None,
                        );
                    }
                }

                draw_text_aligned(
                    target,
                    &FONT_LABEL,
                    "PER-CATEGORY OVERRIDES (TAP TO CYCLE):",
                    Point::new(28, 198),
                    VerticalPosition::Top,
                    HorizontalAlignment::Left,
                    TEXT_DIM,
                );
                for (tgt, name, cat) in [
                    (UiTarget::UnitSpeedCycle, "Vessel Speed", CategoryId::SpeedVessel),
                    (UiTarget::UnitTempCycle, "Temperature", CategoryId::Temperature),
                    (UiTarget::UnitPressureCycle, "Pressure", CategoryId::Pressure),
                    (UiTarget::UnitDepthCycle, "Water Depth", CategoryId::Depth),
                ] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        let fmt = config.unit_profile.format_si(cat, 0.0);
                        let sym = fmt.as_ref().map_or("?", |f| f.unit_text.as_str());
                        let mut lbl: heapless::String<36> = heapless::String::new();
                        let _ = write!(lbl, "{}: {}", name, sym);
                        draw_button(target, r, lbl.as_str(), false, false, false, None);
                    }
                }
            }
            ConsoleScreen::BusSettings => {
                self.draw_top_header(
                    target,
                    "BUS, PROFILE & TRIP COUNTERS",
                    Some((UiTarget::BusBack, "BACK")),
                    config,
                );
                if let Some(r) = self.target_rect(config, UiTarget::SwitchProfile) {
                    let lbl = match config.system.active_profile {
                        AppProfile::Boat => "PROFILE: BOAT N2K",
                        AppProfile::BatteryMonitor => "PROFILE: BATTERY",
                    };
                    draw_button(
                        target,
                        r,
                        lbl,
                        config.system.active_profile == AppProfile::BatteryMonitor,
                        false,
                        false,
                        None,
                    );
                }
                if let Some(r) = self.target_rect(config, UiTarget::ToggleBusMode) {
                    let lbl = match config.system.bus_mode {
                        BusMode::Active => "BUS: ACTIVE N2K",
                        BusMode::ListenOnly => "BUS: LISTEN-ONLY",
                    };
                    draw_button(
                        target,
                        r,
                        lbl,
                        config.system.bus_mode == BusMode::Active,
                        false,
                        false,
                        None,
                    );
                }
                if let Some(r) = self.target_rect(config, UiTarget::ResetTrips) {
                    draw_button(target, r, "RESET TRIP ACCUMULATORS", false, false, false, Some(ButtonIcon::Trash));
                }

                let card = Rectangle::new(Point::new(28, 286), Size::new(744, 160));
                let _ = RoundedRectangle::with_equal_corners(card, Size::new(10, 10))
                    .into_styled(
                        PrimitiveStyleBuilder::new()
                            .fill_color(CARD_BG)
                            .stroke_color(BORDER)
                            .stroke_width(2)
                            .build(),
                    )
                    .draw(target);
                self.draw_bus_stats_text(target, node);
            }
            ConsoleScreen::BatteryResetConfirm => {
                let modal = Rectangle::new(Point::new(100, 68), Size::new(600, 336));
                let _ = RoundedRectangle::with_equal_corners(modal, Size::new(12, 12))
                    .into_styled(
                        PrimitiveStyleBuilder::new()
                            .fill_color(HEADER_BG)
                            .stroke_color(AMBER)
                            .stroke_width(3)
                            .build(),
                    )
                    .draw(target);
                draw_text_aligned(
                    target,
                    &FONT_TITLE,
                    "CONFIRM BATTERY CHARGE RESET",
                    Point::new(400, 104),
                    VerticalPosition::Center,
                    HorizontalAlignment::Center,
                    AMBER,
                );
                draw_text_aligned(
                    target,
                    &FONT_UI,
                    "Broadcasts PGN 0x00CB00 Command::Value = 0",
                    Point::new(400, 148),
                    VerticalPosition::Center,
                    HorizontalAlignment::Center,
                    TEXT_PRI,
                );
                draw_text_aligned(
                    target,
                    &FONT_LABEL,
                    "Select element (10=Solar, 11=House, 12=Aux, 13=Load):",
                    Point::new(400, 192),
                    VerticalPosition::Center,
                    HorizontalAlignment::Center,
                    TEXT_DIM,
                );

                for (tgt, lbl, sel) in [
                    (UiTarget::ResetElem(10), "E10", self.reset_element == Some(10)),
                    (UiTarget::ResetElem(11), "E11", self.reset_element == Some(11)),
                    (UiTarget::ResetElem(12), "E12", self.reset_element == Some(12)),
                    (UiTarget::ResetElem(13), "E13", self.reset_element == Some(13)),
                    (UiTarget::ResetElemAll, "ALL", self.reset_element.is_none()),
                ] {
                    if let Some(r) = self.target_rect(config, tgt) {
                        draw_button(target, r, lbl, sel, false, false, None);
                    }
                }
                if let Some(r) = self.target_rect(config, UiTarget::CancelModal) {
                    draw_button(target, r, "CANCEL", false, false, false, None);
                }
                if let Some(r) = self.target_rect(config, UiTarget::ConfirmChargeReset) {
                    draw_button(target, r, "RESET TO 0", false, true, false, Some(ButtonIcon::Warning));
                }
            }
            ConsoleScreen::UsbFlashConfirm => {
                let modal = Rectangle::new(Point::new(100, 82), Size::new(600, 316));
                let _ = RoundedRectangle::with_equal_corners(modal, Size::new(12, 12))
                    .into_styled(
                        PrimitiveStyleBuilder::new()
                            .fill_color(HEADER_BG)
                            .stroke_color(BORDER_STALE)
                            .stroke_width(3)
                            .build(),
                    )
                    .draw(target);
                draw_text_aligned(
                    target,
                    &FONT_TITLE,
                    "REBOOT TO USB FLASH MODE?",
                    Point::new(400, 124),
                    VerticalPosition::Center,
                    HorizontalAlignment::Center,
                    AMBER,
                );
                draw_wrapped_lines(
                    target,
                    &FONT_UI,
                    "On ESP32-S3 hardware, this deactivates CAN transceiver MUX (USB_SEL=false) and resets so esptool/probe-rs can flash over USB.",
                    Rectangle::new(Point::new(136, 166), Size::new(528, 96)),
                    28,
                    HorizontalAlignment::Center,
                    TEXT_PRI,
                );
                if let Some(r) = self.target_rect(config, UiTarget::CancelModal) {
                    draw_button(target, r, "CANCEL", false, false, false, None);
                }
                if let Some(r) = self.target_rect(config, UiTarget::ConfirmUsbFlash) {
                    draw_button(target, r, "REBOOT USB", false, true, false, Some(ButtonIcon::Usb));
                }
            }
            ConsoleScreen::Dashboard => {}
        }

        self.dirty.needs_full[bi] = false;
        self.dirty.screen_hash[bi] = h;
        self.dirty.sub_panel_hash[bi] = sub_hash;
        self.dirty.commit_frame(true);
        true
    }

    pub fn render_full<D: DrawTarget<Color = Rgb565> + OriginDimensions>(
        &mut self,
        target: &mut D,
        config: &ConsoleConfig,
        node: &ConsoleBusNode,
        now_ms: u64,
    ) {
        match self.screen {
            ConsoleScreen::Dashboard => {
                let _ = self.draw_dashboard(target, config, node, now_ms, true);
            }
            _ => {
                let _ = self.draw_non_dashboard(target, config, node, now_ms, true);
            }
        }
    }

    pub fn render_frame<D: DrawTarget<Color = Rgb565> + OriginDimensions>(
        &mut self,
        target: &mut D,
        config: &ConsoleConfig,
        node: &ConsoleBusNode,
        now_ms: u64,
    ) -> bool {
        match self.screen {
            ConsoleScreen::Dashboard => self.draw_dashboard(target, config, node, now_ms, false),
            _ => self.draw_non_dashboard(target, config, node, now_ms, false),
        }
    }
}
