#![cfg_attr(not(feature = "std"), no_std)]

//! Shared core logic for the CANOT touchscreen console and PC simulator.

#[cfg(feature = "alloc")]
extern crate alloc;

pub mod config;
pub mod derived;
pub mod n2k_node;
pub mod persistence;
pub mod signal_cache;
pub mod sim;

pub use config::{
    AppProfile, BusMode, ConsoleConfig, DataSource, LayoutError, PageConfig, SystemConfig,
    TileConfig, WidgetKind,
};
pub use derived::{
    derived_metadata, eval_derived, DerivedId, DerivedMeta, TripAccumulators,
};
pub use n2k_node::{ConsoleBusNode, NodeSnapshot};
pub use persistence::{ConfigStore, StorageBackend, StoreError};
#[cfg(feature = "std")]
pub use persistence::StdFsStore;
pub use signal_cache::{CachedSignal, SignalCache, SignalKey};
pub use sim::{CanSimEngine, SimMode};
