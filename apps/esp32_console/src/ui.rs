//! Placeholder dashboard UI rendered with `embedded-graphics` onto the
//! 800×480 `ws_esp32_s3_touch_lcd_5::Framebuffer`.
//!
//! Uses dirty-rectangle updates after initial boot so 1 Hz telemetry updates
//! only touch ~15–20 KB of PSRAM instead of re-filling all 768 KB.

use core::fmt::Write;
use embedded_graphics::{
    mono_font::{
        MonoTextStyle,
        ascii::{FONT_10X20, FONT_9X18_BOLD},
    },
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyleBuilder, Rectangle, RoundedRectangle},
    text::{Alignment, Text},
};
use heapless::String;
use ws_esp32_s3_touch_lcd_5::Framebuffer;

/// Snapshot of state displayed on the placeholder console screen.
#[derive(Clone, Copy)]
pub struct ConsoleState {
    pub can_active: bool,
    pub can_rx_count: u32,
    pub can_tx_count: u32,
    pub can_err_count: u32,
    pub last_can_id: Option<u32>,
    pub last_can_ext: bool,
    pub last_can_dlc: u8,
    pub last_can_data: [u8; 8],
    pub last_touch: Option<(u16, u16)>,
    pub core0_tenths: u16,
    pub core1_pct: u8,
    pub status_msg: &'static str,
}

/// Interactive touch actions on the placeholder screen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    SendPing,
    ResetStats,
    UsbReboot,
}

/// Tracks which regions of a framebuffer need to be redrawn.
#[derive(Clone, Copy, Default)]
pub struct Dirty {
    pub header: bool,
    pub can: bool,
    pub touch: bool,
    pub cpu: bool,
    pub buttons: bool,
}

impl Dirty {
    pub const ALL: Self = Self {
        header: true,
        can: true,
        touch: true,
        cpu: true,
        buttons: true,
    };

    pub fn any(self) -> bool {
        self.header || self.can || self.touch || self.cpu || self.buttons
    }

    pub fn merge(&mut self, other: Self) {
        self.header |= other.header;
        self.can |= other.can;
        self.touch |= other.touch;
        self.cpu |= other.cpu;
        self.buttons |= other.buttons;
    }
}

const BTN_SEND: Rectangle = Rectangle::new(Point::new(40, 360), Size::new(220, 80));
const BTN_RESET: Rectangle = Rectangle::new(Point::new(290, 360), Size::new(220, 80));
const BTN_USB: Rectangle = Rectangle::new(Point::new(540, 360), Size::new(220, 80));

/// Hit-test a touch coordinate against the UI buttons.
pub fn hit_test(x: u16, y: u16) -> Option<Action> {
    let pt = Point::new(x as i32, y as i32);
    if BTN_SEND.contains(pt) {
        Some(Action::SendPing)
    } else if BTN_RESET.contains(pt) {
        Some(Action::ResetStats)
    } else if BTN_USB.contains(pt) {
        Some(Action::UsbReboot)
    } else {
        None
    }
}

/// Render the entire screen (static chrome + all dynamic regions) and flip.
/// Call twice at boot so both PSRAM buffers start with identical chrome.
pub fn render_full(fb: &mut Framebuffer, state: &ConsoleState, active_btn: Option<Action>) {
    let bg = Rgb565::new(2, 4, 5);
    let panel_bg = Rgb565::new(4, 9, 10);
    let header_bg = Rgb565::new(3, 14, 18);
    let accent = Rgb565::new(0, 48, 28);
    let border_col = Rgb565::new(8, 20, 20);

    let _ = fb.clear(bg);

    let _ = Rectangle::new(Point::new(0, 0), Size::new(800, 64))
        .into_styled(PrimitiveStyleBuilder::new().fill_color(header_bg).build())
        .draw(fb);

    let title_style = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let sub_style = MonoTextStyle::new(&FONT_9X18_BOLD, accent);
    let _ = Text::new("CANOT // ESP32-S3 CONSOLE", Point::new(24, 40), title_style).draw(fb);

    let card_style = PrimitiveStyleBuilder::new()
        .fill_color(panel_bg)
        .stroke_color(border_col)
        .stroke_width(2)
        .build();

    let _ = RoundedRectangle::with_equal_corners(
        Rectangle::new(Point::new(40, 90), Size::new(720, 150)),
        Size::new(12, 12),
    )
    .into_styled(card_style)
    .draw(fb);
    let _ = Text::new("CAN BUS (TWAI0 @ 250 kbit/s)", Point::new(60, 122), sub_style).draw(fb);

    let _ = RoundedRectangle::with_equal_corners(
        Rectangle::new(Point::new(40, 260), Size::new(720, 80)),
        Size::new(12, 12),
    )
    .into_styled(card_style)
    .draw(fb);

    draw_regions(fb, state, active_btn, Dirty::ALL);
    fb.flip();
}

/// Redraw only the dirty sub-regions in the current back buffer and flip.
pub fn render_dirty(
    fb: &mut Framebuffer,
    state: &ConsoleState,
    active_btn: Option<Action>,
    dirty: Dirty,
) {
    draw_regions(fb, state, active_btn, dirty);
    fb.flip();
}

fn draw_regions(
    fb: &mut Framebuffer,
    state: &ConsoleState,
    active_btn: Option<Action>,
    dirty: Dirty,
) {
    let panel_bg = Rgb565::new(4, 9, 10);
    let header_bg = Rgb565::new(3, 14, 18);
    let accent = Rgb565::new(0, 48, 28);

    let sub_style = MonoTextStyle::new(&FONT_9X18_BOLD, accent);
    let body_style = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let dim_style = MonoTextStyle::new(&FONT_9X18_BOLD, Rgb565::new(18, 36, 18));

    if dirty.header {
        let _ = fb.fill_solid(
            &Rectangle::new(Point::new(540, 14), Size::new(244, 36)),
            header_bg,
        );
        let bus_label = if state.can_active {
            "CAN 250 kbps"
        } else {
            "USB FLASH READY"
        };
        let _ = Text::with_alignment(bus_label, Point::new(776, 40), sub_style, Alignment::Right)
            .draw(fb);
    }

    if dirty.can {
        let _ = fb.fill_solid(
            &Rectangle::new(Point::new(56, 136), Size::new(690, 90)),
            panel_bg,
        );
        let mut line1: String<64> = String::new();
        let _ = write!(
            line1,
            "RX: {:<8}  TX: {:<8}  ERR: {}",
            state.can_rx_count, state.can_tx_count, state.can_err_count
        );
        let _ = Text::new(&line1, Point::new(60, 162), body_style).draw(fb);

        let mut line2: String<80> = String::new();
        if let Some(id) = state.last_can_id {
            if state.last_can_ext {
                let _ = write!(line2, "LAST EXT 0x{:08X} [{}]:", id, state.last_can_dlc);
            } else {
                let _ = write!(line2, "LAST STD 0x{:03X} [{}]:", id, state.last_can_dlc);
            }
            for b in &state.last_can_data[..(state.last_can_dlc as usize).min(8)] {
                let _ = write!(line2, " {:02X}", b);
            }
        } else {
            let _ = write!(line2, "LAST FRAME: (waiting for bus traffic)");
        }
        let _ = Text::new(&line2, Point::new(60, 205), body_style).draw(fb);
    }

    if dirty.touch {
        let _ = fb.fill_solid(
            &Rectangle::new(Point::new(56, 272), Size::new(690, 28)),
            panel_bg,
        );
        let mut touch_line: String<64> = String::new();
        match state.last_touch {
            Some((x, y)) => {
                let _ = write!(
                    touch_line,
                    "TOUCH: ({:3}, {:3})   STATUS: {}",
                    x, y, state.status_msg
                );
            }
            None => {
                let _ = write!(touch_line, "TOUCH: (none)       STATUS: {}", state.status_msg);
            }
        }
        let _ = Text::new(&touch_line, Point::new(60, 292), dim_style).draw(fb);
    }

    if dirty.cpu {
        let _ = fb.fill_solid(
            &Rectangle::new(Point::new(56, 302), Size::new(340, 26)),
            panel_bg,
        );
        let mut cpu_line: String<64> = String::new();
        let _ = write!(
            cpu_line,
            "CPU0: {}.{}%   CPU1: {}%",
            state.core0_tenths / 10,
            state.core0_tenths % 10,
            state.core1_pct
        );
        let _ = Text::new(&cpu_line, Point::new(60, 322), dim_style).draw(fb);
    }

    if dirty.buttons {
        draw_button(
            fb,
            BTN_SEND,
            "SEND PING",
            active_btn == Some(Action::SendPing),
            Rgb565::new(0, 24, 14),
        );
        draw_button(
            fb,
            BTN_RESET,
            "RESET STATS",
            active_btn == Some(Action::ResetStats),
            Rgb565::new(14, 14, 14),
        );
        let usb_label = if state.can_active {
            "USB FLASH"
        } else {
            "START CAN"
        };
        draw_button(
            fb,
            BTN_USB,
            usb_label,
            active_btn == Some(Action::UsbReboot),
            Rgb565::new(18, 12, 4),
        );
    }
}

fn draw_button(
    fb: &mut Framebuffer,
    rect: Rectangle,
    label: &str,
    pressed: bool,
    fill: Rgb565,
) {
    let bg = if pressed { Rgb565::new(0, 44, 24) } else { fill };
    let stroke = if pressed { Rgb565::WHITE } else { Rgb565::new(14, 28, 14) };

    let style = PrimitiveStyleBuilder::new()
        .fill_color(bg)
        .stroke_color(stroke)
        .stroke_width(2)
        .build();

    let _ = RoundedRectangle::with_equal_corners(rect, Size::new(10, 10))
        .into_styled(style)
        .draw(fb);

    let center = rect.center();
    let text_style = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let _ = Text::with_alignment(
        label,
        Point::new(center.x, center.y + 6),
        text_style,
        Alignment::Center,
    )
    .draw(fb);
}
