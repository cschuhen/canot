use iso11783_data::decode::{SignalId, SignalValue};
use serde::{Deserialize, Serialize};
use units::CategoryId;

use crate::signal_cache::{SignalCache, SignalKey};

/// Minimum boat speed (m/s) before instantaneous fuel economy is computed (~0.5 knots).
const MIN_SPEED_FOR_ECONOMY_MPS: f64 = 0.25;
/// Minimum engine RPM (in Hz = rev/s; 100 rpm = 1.667 Hz) to accumulate engine hours.
const MIN_RPM_HZ_FOR_HOURS: f64 = 100.0 / 60.0;

/// Built-in typed derived calculators selectable on dashboard tiles.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DerivedId {
    FuelEconomy { instance: u16 },
    DcPower { element: u16 },
    NetBankCurrent,
    NetBankPower,
    TripFuelUsed { instance: u16 },
    TripDistance,
    TripAvgFuelEconomy { instance: u16 },
    TripEngineHours { instance: u16 },
}

/// Static display metadata for a [`DerivedId`].
#[derive(Copy, Clone, Debug)]
pub struct DerivedMeta {
    pub label: &'static str,
    pub category: CategoryId,
    pub default_decimals: u8,
}

pub fn derived_metadata(id: DerivedId) -> DerivedMeta {
    match id {
        DerivedId::FuelEconomy { .. } => DerivedMeta {
            label: "Fuel Econ",
            category: CategoryId::FuelEconomy,
            default_decimals: 1,
        },
        DerivedId::DcPower { .. } => DerivedMeta {
            label: "Power",
            category: CategoryId::Power,
            default_decimals: 1,
        },
        DerivedId::NetBankCurrent => DerivedMeta {
            label: "Bank Amps",
            category: CategoryId::Current,
            default_decimals: 2,
        },
        DerivedId::NetBankPower => DerivedMeta {
            label: "Bank Power",
            category: CategoryId::Power,
            default_decimals: 1,
        },
        DerivedId::TripFuelUsed { .. } => DerivedMeta {
            label: "Trip Fuel",
            category: CategoryId::Volume,
            default_decimals: 1,
        },
        DerivedId::TripDistance => DerivedMeta {
            label: "Trip Dist",
            category: CategoryId::DistanceLarge,
            default_decimals: 2,
        },
        DerivedId::TripAvgFuelEconomy { .. } => DerivedMeta {
            label: "Avg Econ",
            category: CategoryId::FuelEconomy,
            default_decimals: 1,
        },
        DerivedId::TripEngineHours { .. } => DerivedMeta {
            label: "Trip Hrs",
            category: CategoryId::TimeHours,
            default_decimals: 2,
        },
    }
}

/// Persistent, user-resettable trip accumulators stored in canonical SI units.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TripAccumulators {
    /// Total fuel consumed in m³ (1 L = 1e-3 m³).
    pub fuel_used_m3: f64,
    /// Total distance travelled in m.
    pub distance_m: f64,
    /// Total engine run time in seconds.
    pub engine_run_s: f64,

    #[serde(skip)]
    last_saved_fuel_m3: f64,
    #[serde(skip)]
    last_saved_distance_m: f64,
    #[serde(skip)]
    last_saved_run_s: f64,
    #[serde(skip)]
    last_save_ms: u64,
    #[serde(skip)]
    force_dirty: bool,
}

impl Default for TripAccumulators {
    fn default() -> Self {
        Self::new()
    }
}

impl TripAccumulators {
    pub const fn new() -> Self {
        Self {
            fuel_used_m3: 0.0,
            distance_m: 0.0,
            engine_run_s: 0.0,
            last_saved_fuel_m3: 0.0,
            last_saved_distance_m: 0.0,
            last_saved_run_s: 0.0,
            last_save_ms: 0,
            force_dirty: false,
        }
    }

    /// Sync baseline markers right after loading persisted state from Flash/disk.
    pub fn sync_saved_baseline(&mut self, now_ms: u64) {
        self.last_saved_fuel_m3 = self.fuel_used_m3;
        self.last_saved_distance_m = self.distance_m;
        self.last_saved_run_s = self.engine_run_s;
        self.last_save_ms = now_ms;
        self.force_dirty = false;
    }

    /// Reset all trip accumulators to zero and mark for immediate persistence.
    pub fn reset(&mut self) {
        self.fuel_used_m3 = 0.0;
        self.distance_m = 0.0;
        self.engine_run_s = 0.0;
        self.force_dirty = true;
    }

    /// Integrate fresh fuel flow, SOG, and RPM readings over elapsed `dt_ms`.
    pub fn integrate(&mut self, cache: &SignalCache, dt_ms: u64, now_ms: u64, stale_ms: u64) {
        if dt_ms == 0 {
            return;
        }
        let dt_s = dt_ms as f64 / 1000.0;

        if let Some(SignalValue::F64(rate_m3_s)) = cache
            .get_fresh(&SignalKey::new(SignalId::FuelRate, 0), now_ms, stale_ms)
            .map(|c| c.value)
        {
            if rate_m3_s > 0.0 && rate_m3_s.is_finite() {
                self.fuel_used_m3 += rate_m3_s * dt_s;
            }
        }

        if let Some(SignalValue::F64(sog_mps)) = cache
            .get_fresh(&SignalKey::new(SignalId::Sog, 0), now_ms, stale_ms)
            .map(|c| c.value)
        {
            if sog_mps >= MIN_SPEED_FOR_ECONOMY_MPS && sog_mps.is_finite() {
                self.distance_m += sog_mps * dt_s;
            }
        }

        if let Some(SignalValue::F64(rpm_hz)) = cache
            .get_fresh(&SignalKey::new(SignalId::EngineRpm, 0), now_ms, stale_ms)
            .map(|c| c.value)
        {
            if rpm_hz >= MIN_RPM_HZ_FOR_HOURS && rpm_hz.is_finite() {
                self.engine_run_s += dt_s;
            }
        }
    }

    /// Wear-leveling heuristic: save when reset, or enough delta + time elapsed (>= 60 s).
    pub fn should_persist(&self, now_ms: u64) -> bool {
        if self.force_dirty {
            return true;
        }
        if now_ms.saturating_sub(self.last_save_ms) < 60_000 {
            return false;
        }
        abs_f64(self.fuel_used_m3 - self.last_saved_fuel_m3) >= 0.000_1 // >= 0.1 L
            || abs_f64(self.distance_m - self.last_saved_distance_m) >= 100.0 // >= 100 m
            || abs_f64(self.engine_run_s - self.last_saved_run_s) >= 60.0 // >= 1 min
    }

    pub fn mark_persisted(&mut self, now_ms: u64) {
        self.sync_saved_baseline(now_ms);
    }
}

#[inline]
fn abs_f64(v: f64) -> f64 {
    if v < 0.0 { -v } else { v }
}

fn fresh_f64(cache: &SignalCache, signal: SignalId, instance: u16, now_ms: u64, stale_ms: u64) -> Option<f64> {
    match cache.get_fresh(&SignalKey::new(signal, instance), now_ms, stale_ms)?.value {
        SignalValue::F64(v) if v.is_finite() => Some(v),
        _ => None,
    }
}

/// Evaluate a [`DerivedId`] into a canonical SI [`SignalValue`].
pub fn eval_derived(
    id: DerivedId,
    cache: &SignalCache,
    trips: &TripAccumulators,
    now_ms: u64,
    stale_ms: u64,
) -> SignalValue {
    match id {
        DerivedId::FuelEconomy { instance } => {
            let Some(rate) = fresh_f64(cache, SignalId::FuelRate, instance, now_ms, stale_ms) else {
                return SignalValue::NotAvailable;
            };
            let Some(sog) = fresh_f64(cache, SignalId::Sog, 0, now_ms, stale_ms) else {
                return SignalValue::NotAvailable;
            };
            if sog < MIN_SPEED_FOR_ECONOMY_MPS || rate < 0.0 {
                return SignalValue::NotAvailable;
            }
            SignalValue::F64(rate / sog)
        }
        DerivedId::DcPower { element } => {
            let Some(v) = fresh_f64(cache, SignalId::CanotVoltage, element, now_ms, stale_ms) else {
                return SignalValue::NotAvailable;
            };
            let Some(i) = fresh_f64(cache, SignalId::CanotCurrent, element, now_ms, stale_ms) else {
                return SignalValue::NotAvailable;
            };
            SignalValue::F64(v * i)
        }
        DerivedId::NetBankCurrent => {
            let mut sum = 0.0;
            let mut any = false;
            for elem in [11u16, 12u16] {
                if let Some(i) = fresh_f64(cache, SignalId::CanotCurrent, elem, now_ms, stale_ms) {
                    sum += i;
                    any = true;
                }
            }
            if any {
                SignalValue::F64(sum)
            } else {
                SignalValue::NotAvailable
            }
        }
        DerivedId::NetBankPower => {
            let mut sum = 0.0;
            let mut any = false;
            for elem in [11u16, 12u16] {
                if let (Some(v), Some(i)) = (
                    fresh_f64(cache, SignalId::CanotVoltage, elem, now_ms, stale_ms),
                    fresh_f64(cache, SignalId::CanotCurrent, elem, now_ms, stale_ms),
                ) {
                    sum += v * i;
                    any = true;
                }
            }
            if any {
                SignalValue::F64(sum)
            } else {
                SignalValue::NotAvailable
            }
        }
        DerivedId::TripFuelUsed { .. } => SignalValue::F64(trips.fuel_used_m3),
        DerivedId::TripDistance => SignalValue::F64(trips.distance_m),
        DerivedId::TripAvgFuelEconomy { .. } => {
            if trips.distance_m < 10.0 {
                SignalValue::NotAvailable
            } else {
                SignalValue::F64(trips.fuel_used_m3 / trips.distance_m)
            }
        }
        DerivedId::TripEngineHours { .. } => SignalValue::F64(trips.engine_run_s),
    }
}
