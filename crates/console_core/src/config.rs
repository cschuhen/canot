use serde::{Deserialize, Serialize};
use units::UnitProfile;

use crate::derived::DerivedId;
use crate::signal_cache::SignalKey;
use iso11783_data::decode::SignalId;

pub const MAX_PAGES: usize = 6;
pub const MAX_TILES_PER_PAGE: usize = 12;

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AppProfile {
    Boat,
    BatteryMonitor,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum BusMode {
    Active,
    ListenOnly,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum WidgetKind {
    NumericCard,
    BarGauge,
    ArcDial,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DataSource {
    Signal(SignalKey),
    Derived(DerivedId),
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct TileConfig {
    pub col: u8,
    pub row: u8,
    pub col_span: u8,
    pub row_span: u8,
    pub source: DataSource,
    pub widget: WidgetKind,
    pub label_override: Option<heapless::String<24>>,
    pub decimals_override: Option<u8>,
}

impl TileConfig {
    pub fn signal(col: u8, row: u8, col_span: u8, row_span: u8, signal: SignalId, instance: u16) -> Self {
        Self {
            col,
            row,
            col_span,
            row_span,
            source: DataSource::Signal(SignalKey::new(signal, instance)),
            widget: WidgetKind::NumericCard,
            label_override: None,
            decimals_override: None,
        }
    }

    pub fn derived(col: u8, row: u8, col_span: u8, row_span: u8, derived: DerivedId) -> Self {
        Self {
            col,
            row,
            col_span,
            row_span,
            source: DataSource::Derived(derived),
            widget: WidgetKind::NumericCard,
            label_override: None,
            decimals_override: None,
        }
    }

    pub fn with_label(mut self, label: &str) -> Self {
        let mut s = heapless::String::new();
        for ch in label.chars() {
            if s.push(ch).is_err() {
                break;
            }
        }
        self.label_override = Some(s);
        self
    }

    pub fn with_decimals(mut self, decimals: u8) -> Self {
        self.decimals_override = Some(decimals);
        self
    }

    pub fn overlaps(&self, other: &TileConfig) -> bool {
        let a_x1 = self.col;
        let a_x2 = self.col.saturating_add(self.col_span);
        let a_y1 = self.row;
        let a_y2 = self.row.saturating_add(self.row_span);

        let b_x1 = other.col;
        let b_x2 = other.col.saturating_add(other.col_span);
        let b_y1 = other.row;
        let b_y2 = other.row.saturating_add(other.row_span);

        a_x1 < b_x2 && b_x1 < a_x2 && a_y1 < b_y2 && b_y1 < a_y2
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum LayoutError {
    ZeroSpan,
    OutOfBounds,
    Overlap,
    PageFull,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PageConfig {
    pub title: heapless::String<24>,
    pub cols: u8,
    pub rows: u8,
    pub tiles: heapless::Vec<TileConfig, MAX_TILES_PER_PAGE>,
}

impl PageConfig {
    pub fn new(title: &str, cols: u8, rows: u8) -> Self {
        let mut t = heapless::String::new();
        for ch in title.chars() {
            if t.push(ch).is_err() {
                break;
            }
        }
        Self {
            title: t,
            cols,
            rows,
            tiles: heapless::Vec::new(),
        }
    }

    pub fn can_place(&self, tile: &TileConfig, ignore_idx: Option<usize>) -> Result<(), LayoutError> {
        if tile.col_span == 0 || tile.row_span == 0 {
            return Err(LayoutError::ZeroSpan);
        }
        if tile.col.saturating_add(tile.col_span) > self.cols
            || tile.row.saturating_add(tile.row_span) > self.rows
        {
            return Err(LayoutError::OutOfBounds);
        }
        for (idx, existing) in self.tiles.iter().enumerate() {
            if Some(idx) == ignore_idx {
                continue;
            }
            if tile.overlaps(existing) {
                return Err(LayoutError::Overlap);
            }
        }
        Ok(())
    }

    pub fn add_tile(&mut self, tile: TileConfig) -> Result<(), LayoutError> {
        self.can_place(&tile, None)?;
        self.tiles.push(tile).map_err(|_| LayoutError::PageFull)
    }

    pub fn validate(&self) -> Result<(), LayoutError> {
        for (idx, tile) in self.tiles.iter().enumerate() {
            self.can_place(tile, Some(idx))?;
        }
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SystemConfig {
    pub active_profile: AppProfile,
    pub bus_mode: BusMode,
    pub active_page_idx: u8,
    pub stale_timeout_ms: u64,
}

impl Default for SystemConfig {
    fn default() -> Self {
        Self {
            active_profile: AppProfile::Boat,
            bus_mode: BusMode::Active,
            active_page_idx: 0,
            stale_timeout_ms: 5000,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ConsoleConfig {
    pub system: SystemConfig,
    pub unit_profile: UnitProfile,
    pub pages: heapless::Vec<PageConfig, MAX_PAGES>,
}

impl Default for ConsoleConfig {
    fn default() -> Self {
        Self::default_boat()
    }
}

impl ConsoleConfig {
    pub fn default_boat() -> Self {
        let mut pages = heapless::Vec::new();

        // Page 1: Engine & Fuel (4x3 spanning grid)
        let mut p1 = PageConfig::new("Engine & Fuel", 4, 3);
        let _ = p1.add_tile(TileConfig::signal(0, 0, 2, 1, SignalId::EngineRpm, 0));
        let _ = p1.add_tile(TileConfig::derived(2, 0, 2, 1, DerivedId::FuelEconomy { instance: 0 }));
        let _ = p1.add_tile(TileConfig::signal(0, 1, 1, 1, SignalId::FuelRate, 0));
        let _ = p1.add_tile(TileConfig::signal(1, 1, 1, 1, SignalId::EngineTemp, 0));
        let _ = p1.add_tile(TileConfig::signal(2, 1, 1, 1, SignalId::OilPressure, 0));
        let _ = p1.add_tile(TileConfig::signal(3, 1, 1, 1, SignalId::AlternatorVoltage, 0));
        let _ = p1.add_tile(TileConfig::signal(0, 2, 1, 1, SignalId::FluidLevel, 0));
        let _ = p1.add_tile(TileConfig::signal(1, 2, 1, 1, SignalId::EngineTrim, 0));
        let _ = p1.add_tile(TileConfig::derived(2, 2, 1, 1, DerivedId::TripFuelUsed { instance: 0 }));
        let _ = p1.add_tile(TileConfig::signal(3, 2, 1, 1, SignalId::EngineHours, 0));

        // Page 2: Nav & Depth (4x3 spanning grid)
        let mut p2 = PageConfig::new("Nav & Depth", 4, 3);
        let _ = p2.add_tile(TileConfig::signal(0, 0, 2, 1, SignalId::Sog, 0));
        let _ = p2.add_tile(TileConfig::signal(2, 0, 2, 1, SignalId::WaterDepth, 0));
        let _ = p2.add_tile(TileConfig::signal(0, 1, 1, 1, SignalId::Cog, 0));
        let _ = p2.add_tile(TileConfig::signal(1, 1, 1, 1, SignalId::ActualTemp, 0).with_label("Sea Temp"));
        let _ = p2.add_tile(TileConfig::derived(2, 1, 1, 1, DerivedId::TripDistance));
        let _ = p2.add_tile(TileConfig::derived(3, 1, 1, 1, DerivedId::TripAvgFuelEconomy { instance: 0 }));
        let _ = p2.add_tile(TileConfig::signal(0, 2, 2, 1, SignalId::N2kBatteryVoltage, 0));
        let _ = p2.add_tile(TileConfig::signal(2, 2, 1, 1, SignalId::GnssSatellites, 0));
        let _ = p2.add_tile(TileConfig::derived(3, 2, 1, 1, DerivedId::TripEngineHours { instance: 0 }));

        let _ = pages.push(p1);
        let _ = pages.push(p2);

        Self {
            system: SystemConfig {
                active_profile: AppProfile::Boat,
                ..SystemConfig::default()
            },
            unit_profile: UnitProfile::metric_au(),
            pages,
        }
    }

    pub fn default_battery() -> Self {
        let mut pages = heapless::Vec::new();

        // Battery Monitor channels: 10 = Solar, 11 = House, 12 = Aux, 13 = Load
        let mut p1 = PageConfig::new("Battery Bank", 4, 3);
        let _ = p1.add_tile(TileConfig::signal(0, 0, 1, 1, SignalId::CanotVoltage, 11).with_label("House V"));
        let _ = p1.add_tile(TileConfig::signal(1, 0, 1, 1, SignalId::CanotCurrent, 11).with_label("House A"));
        let _ = p1.add_tile(TileConfig::derived(2, 0, 1, 1, DerivedId::DcPower { element: 11 }).with_label("House W"));
        let _ = p1.add_tile(TileConfig::signal(3, 0, 1, 1, SignalId::CanotTotalCharge, 11).with_label("House Ah"));

        let _ = p1.add_tile(TileConfig::signal(0, 1, 1, 1, SignalId::CanotCurrent, 10).with_label("Solar A"));
        let _ = p1.add_tile(TileConfig::derived(1, 1, 1, 1, DerivedId::DcPower { element: 10 }).with_label("Solar W"));
        let _ = p1.add_tile(TileConfig::signal(2, 1, 1, 1, SignalId::CanotCurrent, 13).with_label("Load A"));
        let _ = p1.add_tile(TileConfig::derived(3, 1, 1, 1, DerivedId::DcPower { element: 13 }).with_label("Load W"));

        let _ = p1.add_tile(TileConfig::derived(0, 2, 2, 1, DerivedId::NetBankCurrent));
        let _ = p1.add_tile(TileConfig::derived(2, 2, 2, 1, DerivedId::NetBankPower));

        let _ = pages.push(p1);

        Self {
            system: SystemConfig {
                active_profile: AppProfile::BatteryMonitor,
                ..SystemConfig::default()
            },
            unit_profile: UnitProfile::metric_au(),
            pages,
        }
    }
}
