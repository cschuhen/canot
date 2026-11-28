use console_core::{derived_metadata, DerivedId, DataSource, SignalKey};
use iso11783_data::decode::{signal_descriptor, SignalId};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PickerGroup {
    Engine,
    FuelTrip,
    Navigation,
    Battery,
    Derived,
}

impl PickerGroup {
    pub const ALL: &'static [PickerGroup] = &[
        PickerGroup::Engine,
        PickerGroup::FuelTrip,
        PickerGroup::Navigation,
        PickerGroup::Battery,
        PickerGroup::Derived,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            PickerGroup::Engine => "Engine",
            PickerGroup::FuelTrip => "Fuel & Trip",
            PickerGroup::Navigation => "Nav & Env",
            PickerGroup::Battery => "Battery",
            PickerGroup::Derived => "Derived",
        }
    }
}

#[derive(Copy, Clone, Debug)]
pub struct CatalogEntry {
    pub source: DataSource,
    pub label: &'static str,
    pub group: PickerGroup,
}

static ENGINE_ENTRIES: &[CatalogEntry] = &[
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::EngineRpm, 0)), label: "Engine RPM", group: PickerGroup::Engine },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::EngineTemp, 0)), label: "Coolant Temp", group: PickerGroup::Engine },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::OilPressure, 0)), label: "Oil Pressure", group: PickerGroup::Engine },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::OilTemp, 0)), label: "Oil Temp", group: PickerGroup::Engine },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::CoolantPressure, 0)), label: "Coolant Press", group: PickerGroup::Engine },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::BoostPressure, 0)), label: "Boost Press", group: PickerGroup::Engine },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::AlternatorVoltage, 0)), label: "Alt Voltage", group: PickerGroup::Engine },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::EngineTrim, 0)), label: "Engine Trim", group: PickerGroup::Engine },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::EngineLoad, 0)), label: "Engine Load", group: PickerGroup::Engine },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::EngineHours, 0)), label: "Engine Hours", group: PickerGroup::Engine },
];

static FUEL_ENTRIES: &[CatalogEntry] = &[
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::FuelRate, 0)), label: "Fuel Flow", group: PickerGroup::FuelTrip },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::FluidLevel, 0)), label: "Fuel Level", group: PickerGroup::FuelTrip },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::FuelPressure, 0)), label: "Fuel Pressure", group: PickerGroup::FuelTrip },
    CatalogEntry { source: DataSource::Derived(DerivedId::FuelEconomy { instance: 0 }), label: "Fuel Economy", group: PickerGroup::FuelTrip },
    CatalogEntry { source: DataSource::Derived(DerivedId::TripFuelUsed { instance: 0 }), label: "Trip Fuel Used", group: PickerGroup::FuelTrip },
    CatalogEntry { source: DataSource::Derived(DerivedId::TripAvgFuelEconomy { instance: 0 }), label: "Trip Avg Econ", group: PickerGroup::FuelTrip },
    CatalogEntry { source: DataSource::Derived(DerivedId::TripDistance), label: "Trip Distance", group: PickerGroup::FuelTrip },
    CatalogEntry { source: DataSource::Derived(DerivedId::TripEngineHours { instance: 0 }), label: "Trip Eng Hrs", group: PickerGroup::FuelTrip },
];

static NAV_ENTRIES: &[CatalogEntry] = &[
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::Sog, 0)), label: "SOG", group: PickerGroup::Navigation },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::Cog, 0)), label: "COG", group: PickerGroup::Navigation },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::WaterDepth, 0)), label: "Water Depth", group: PickerGroup::Navigation },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::SpeedWater, 0)), label: "Speed Water", group: PickerGroup::Navigation },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::ActualTemp, 0)), label: "Sea Temp", group: PickerGroup::Navigation },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::OutsideAirTemp, 0)), label: "Air Temp", group: PickerGroup::Navigation },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::BaroPressure130310, 0)), label: "Baro Press", group: PickerGroup::Navigation },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::GnssSatellites, 0)), label: "GNSS Sats", group: PickerGroup::Navigation },
];

static BATTERY_ENTRIES: &[CatalogEntry] = &[
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::N2kBatteryVoltage, 0)), label: "N2K Batt V", group: PickerGroup::Battery },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::N2kBatteryCurrent, 0)), label: "N2K Batt A", group: PickerGroup::Battery },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::CanotVoltage, 11)), label: "House V (11)", group: PickerGroup::Battery },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::CanotCurrent, 11)), label: "House A (11)", group: PickerGroup::Battery },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::CanotTotalCharge, 11)), label: "House Ah (11)", group: PickerGroup::Battery },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::CanotCurrent, 10)), label: "Solar A (10)", group: PickerGroup::Battery },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::CanotCurrent, 13)), label: "Load A (13)", group: PickerGroup::Battery },
    CatalogEntry { source: DataSource::Signal(SignalKey::new(SignalId::CanotTemperature, 11)), label: "Batt Temp (11)", group: PickerGroup::Battery },
];

static DERIVED_ENTRIES: &[CatalogEntry] = &[
    CatalogEntry { source: DataSource::Derived(DerivedId::FuelEconomy { instance: 0 }), label: "Fuel Econ", group: PickerGroup::Derived },
    CatalogEntry { source: DataSource::Derived(DerivedId::DcPower { element: 11 }), label: "House Power", group: PickerGroup::Derived },
    CatalogEntry { source: DataSource::Derived(DerivedId::DcPower { element: 10 }), label: "Solar Power", group: PickerGroup::Derived },
    CatalogEntry { source: DataSource::Derived(DerivedId::DcPower { element: 13 }), label: "Load Power", group: PickerGroup::Derived },
    CatalogEntry { source: DataSource::Derived(DerivedId::NetBankCurrent), label: "Net Bank Amps", group: PickerGroup::Derived },
    CatalogEntry { source: DataSource::Derived(DerivedId::NetBankPower), label: "Net Bank Power", group: PickerGroup::Derived },
    CatalogEntry { source: DataSource::Derived(DerivedId::TripFuelUsed { instance: 0 }), label: "Trip Fuel", group: PickerGroup::Derived },
    CatalogEntry { source: DataSource::Derived(DerivedId::TripDistance), label: "Trip Dist", group: PickerGroup::Derived },
];

pub fn group_entries(group: PickerGroup) -> &'static [CatalogEntry] {
    match group {
        PickerGroup::Engine => ENGINE_ENTRIES,
        PickerGroup::FuelTrip => FUEL_ENTRIES,
        PickerGroup::Navigation => NAV_ENTRIES,
        PickerGroup::Battery => BATTERY_ENTRIES,
        PickerGroup::Derived => DERIVED_ENTRIES,
    }
}

pub fn source_default_label(source: DataSource) -> &'static str {
    match source {
        DataSource::Signal(k) => signal_descriptor(k.signal).label,
        DataSource::Derived(d) => derived_metadata(d).label,
    }
}

/// Returns `(min_si, max_si, redline_si)` in canonical SI units for gauges and arc dials.
pub fn signal_range_si(source: DataSource) -> (f64, f64, f64) {
    match source {
        DataSource::Signal(k) => match k.signal {
            SignalId::EngineRpm => (0.0, 100.0, 86.7),               // 0..6000 rpm, redline 5200
            SignalId::EngineTemp | SignalId::N2kBatteryTemp => (293.15, 383.15, 368.15), // 20..110 C
            SignalId::OilPressure | SignalId::CoolantPressure => (0.0, 600_000.0, 520_000.0), // 0..600 kPa
            SignalId::BoostPressure => (0.0, 300_000.0, 260_000.0),
            SignalId::FuelPressure => (0.0, 500_000.0, 450_000.0),
            SignalId::AlternatorVoltage | SignalId::N2kBatteryVoltage | SignalId::CanotVoltage => (10.0, 16.0, 15.0),
            SignalId::FluidLevel | SignalId::EngineTrim | SignalId::EngineLoad | SignalId::EngineTorque => (0.0, 1.0, 1.0), // Ratio SI (0..100%)
            SignalId::FuelRate => (0.0, 0.000_030, 0.000_025),         // 0..108 L/h
            SignalId::EngineHours => (0.0, 36_000_000.0, 36_000_000.0), // 0..10,000 h (no redline)
            SignalId::Sog | SignalId::SpeedWater | SignalId::SpeedGround128259 => (0.0, 25.0, 25.0),
            SignalId::WaterDepth => (0.0, 50.0, 50.0),
            SignalId::Cog => (0.0, core::f64::consts::TAU, core::f64::consts::TAU),
            SignalId::CanotCurrent | SignalId::N2kBatteryCurrent => (-50.0, 50.0, 42.0),
            SignalId::CanotTotalCharge => (0.0, 1_080_000.0, 1_080_000.0), // 0..300 Ah
            SignalId::ActualTemp | SignalId::WaterTemp | SignalId::OutsideAirTemp | SignalId::CanotTemperature => (273.15, 323.15, 318.15),
            _ => (0.0, 100.0, 100.0),
        },
        DataSource::Derived(d) => match d {
            DerivedId::FuelEconomy { .. } | DerivedId::TripAvgFuelEconomy { .. } => (0.0, 0.003, 0.003),
            DerivedId::DcPower { .. } | DerivedId::NetBankPower => (-500.0, 500.0, 450.0),
            DerivedId::NetBankCurrent => (-50.0, 50.0, 42.0),
            _ => (0.0, 100.0, 100.0),
        },
    }
}
