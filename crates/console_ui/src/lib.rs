#![cfg_attr(not(feature = "std"), no_std)]

//! `#![no_std]` marine touchscreen UI (`800×480` RGB565) with double-buffered dirty tracking,
//! spanning tile editor, numeric cards, bar gauges, and radial arc dials.

pub mod catalog;
pub mod dirty;
pub mod theme;
pub mod ui;
pub mod widgets;

pub use ui::{ConsoleAction, ConsoleScreen, ConsoleUi, TouchEvent, UiTarget};
pub use widgets::{SCREEN_H, SCREEN_W, TOP_BAR_H};
