#[cfg(feature = "alloc")]
use serde::{de::DeserializeOwned, Serialize};

#[cfg(feature = "alloc")]
use crate::config::{ConsoleConfig, PageConfig, SystemConfig, MAX_PAGES};
#[cfg(feature = "alloc")]
use crate::derived::TripAccumulators;
#[cfg(feature = "alloc")]
use units::UnitProfile;

pub const PATH_SYSTEM: &str = "config/system.json";
pub const PATH_UNITS: &str = "config/units.json";
pub const PATH_PAGES: &str = "config/pages.json";
pub const PATH_TRIP: &str = "state/trip.json";

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum StoreError {
    NotFound,
    Io,
    Serialize,
    Deserialize,
}

/// Abstract file-oriented storage backend (implemented by `littlefs2` on ESP32-S3 Flash
/// and `std::fs` on PC `console_sim`).
pub trait StorageBackend {
    fn read_file(&mut self, path: &str, out: &mut [u8]) -> Result<usize, StoreError>;
    fn write_file(&mut self, path: &str, data: &[u8]) -> Result<(), StoreError>;
}

/// Coordinates JSON load/save of [`ConsoleConfig`] and [`TripAccumulators`].
pub struct ConfigStore<B: StorageBackend> {
    backend: B,
}

impl<B: StorageBackend> ConfigStore<B> {
    pub fn new(backend: B) -> Self {
        Self { backend }
    }

    pub fn backend_mut(&mut self) -> &mut B {
        &mut self.backend
    }

    #[cfg(feature = "alloc")]
    pub fn save_json<T: Serialize>(&mut self, path: &str, val: &T) -> Result<(), StoreError> {
        let json = serde_json::to_vec(val).map_err(|_| StoreError::Serialize)?;
        self.backend.write_file(path, &json)
    }

    #[cfg(feature = "alloc")]
    pub fn load_json<T: DeserializeOwned>(&mut self, path: &str) -> Result<T, StoreError> {
        let mut buf = alloc::vec![0u8; 8192];
        let n = self.backend.read_file(path, &mut buf)?;
        serde_json::from_slice(&buf[..n]).map_err(|_| StoreError::Deserialize)
    }

    #[cfg(feature = "alloc")]
    pub fn load_console_config_or_default(&mut self) -> ConsoleConfig {
        let system: SystemConfig = self.load_json(PATH_SYSTEM).unwrap_or_default();
        let mut def = match system.active_profile {
            crate::config::AppProfile::Boat => ConsoleConfig::default_boat(),
            crate::config::AppProfile::BatteryMonitor => ConsoleConfig::default_battery(),
        };
        def.system = system;
        if let Ok(up) = self.load_json::<UnitProfile>(PATH_UNITS) {
            def.unit_profile = up;
        }
        if let Ok(pages) = self.load_json::<heapless::Vec<PageConfig, MAX_PAGES>>(PATH_PAGES) {
            if !pages.is_empty() && pages.iter().all(|p| p.validate().is_ok()) {
                def.pages = pages;
            }
        }
        def
    }

    #[cfg(feature = "alloc")]
    pub fn save_console_config(&mut self, cfg: &ConsoleConfig) -> Result<(), StoreError> {
        self.save_json(PATH_SYSTEM, &cfg.system)?;
        self.save_json(PATH_UNITS, &cfg.unit_profile)?;
        self.save_json(PATH_PAGES, &cfg.pages)?;
        Ok(())
    }

    #[cfg(feature = "alloc")]
    pub fn load_trip_or_default(&mut self, now_ms: u64) -> TripAccumulators {
        let mut trip: TripAccumulators = self.load_json(PATH_TRIP).unwrap_or_default();
        trip.sync_saved_baseline(now_ms);
        trip
    }

    #[cfg(feature = "alloc")]
    pub fn save_trip(&mut self, trip: &mut TripAccumulators, now_ms: u64) -> Result<(), StoreError> {
        self.save_json(PATH_TRIP, trip)?;
        trip.mark_persisted(now_ms);
        Ok(())
    }
}

#[cfg(feature = "std")]
pub struct StdFsStore {
    root: std::path::PathBuf,
}

#[cfg(feature = "std")]
impl StdFsStore {
    pub fn new(root: impl Into<std::path::PathBuf>) -> Self {
        Self { root: root.into() }
    }
}

#[cfg(feature = "std")]
impl StorageBackend for StdFsStore {
    fn read_file(&mut self, path: &str, out: &mut [u8]) -> Result<usize, StoreError> {
        let full = self.root.join(path);
        let bytes = match std::fs::read(&full) {
            Ok(b) => b,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Err(StoreError::NotFound),
            Err(_) => return Err(StoreError::Io),
        };
        if bytes.len() > out.len() {
            return Err(StoreError::Io);
        }
        out[..bytes.len()].copy_from_slice(&bytes);
        Ok(bytes.len())
    }

    fn write_file(&mut self, path: &str, data: &[u8]) -> Result<(), StoreError> {
        let full = self.root.join(path);
        if let Some(parent) = full.parent() {
            std::fs::create_dir_all(parent).map_err(|_| StoreError::Io)?;
        }
        std::fs::write(&full, data).map_err(|_| StoreError::Io)
    }
}
