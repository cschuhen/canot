use core::f32::consts::PI;

use console_core::WidgetKind;
use embedded_graphics::{
    image::Image,
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{Arc, Line, PrimitiveStyleBuilder, Rectangle, RoundedRectangle, StrokeAlignment},
};
use embedded_iconoir::{icons::size24px, prelude::IconoirNewIcon};
#[cfg(not(feature = "std"))]
use micromath::F32Ext;
use u8g2_fonts::types::{HorizontalAlignment, VerticalPosition};

use crate::theme::{
    draw_text_aligned, ACCENT, AMBER, BORDER, BORDER_HERO, BORDER_STALE, BTN_ACTIVE,
    BTN_ACTIVE_BORDER, BTN_FILL, CARD_BG, CARD_HERO_BG, FONT_HERO, FONT_LABEL, FONT_NUM, FONT_UI,
    GAUGE_REDLINE, GAUGE_TRACK, RED_FILL, RED_WARN, TEXT_DIM, TEXT_PRI,
};

pub const SCREEN_W: u32 = 800;
pub const SCREEN_H: u32 = 480;
pub const TOP_BAR_H: i32 = 48;

const GRID_MARGIN: i32 = 10;
const GRID_GAP: i32 = 10;

/// Compute pixel rectangle for a tile in a `cols × rows` spanning grid below the header bar.
pub fn tile_rect(cols: u8, rows: u8, col: u8, row: u8, col_span: u8, row_span: u8) -> Rectangle {
    let cols = (cols.max(1)) as i32;
    let rows = (rows.max(1)) as i32;
    let usable_w = SCREEN_W as i32 - 2 * GRID_MARGIN - (cols - 1) * GRID_GAP;
    let usable_h = SCREEN_H as i32 - TOP_BAR_H - 2 * GRID_MARGIN - (rows - 1) * GRID_GAP;
    let cell_w = usable_w / cols;
    let cell_h = usable_h / rows;

    let c = (col as i32).clamp(0, cols - 1);
    let r = (row as i32).clamp(0, rows - 1);
    let cs = (col_span.max(1) as i32).min(cols - c);
    let rs = (row_span.max(1) as i32).min(rows - r);

    let x = GRID_MARGIN + c * (cell_w + GRID_GAP);
    let y = TOP_BAR_H + GRID_MARGIN + r * (cell_h + GRID_GAP);
    let w = cs * cell_w + (cs - 1) * GRID_GAP;
    let h = rs * cell_h + (rs - 1) * GRID_GAP;
    Rectangle::new(Point::new(x, y), Size::new(w as u32, h as u32))
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ButtonIcon {
    NavLeft,
    NavRight,
    Settings,
    Battery,
    Usb,
    Edit,
    Plus,
    Trash,
    Check,
    Warning,
}

fn draw_iconoir<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    icon: ButtonIcon,
    tl: Point,
    color: Rgb565,
) {
    macro_rules! render {
        ($ty:ty) => {{
            let ico = <$ty>::new(color);
            let _ = Image::new(&ico, tl).draw(target);
        }};
    }
    match icon {
        ButtonIcon::NavLeft => render!(size24px::navigation::NavArrowLeft),
        ButtonIcon::NavRight => render!(size24px::navigation::NavArrowRight),
        ButtonIcon::Settings => render!(size24px::system::Settings),
        ButtonIcon::Battery => render!(size24px::system::BatteryCharging),
        ButtonIcon::Usb => render!(size24px::connectivity::Usb),
        ButtonIcon::Edit => render!(size24px::editor::EditPencil),
        ButtonIcon::Plus => render!(size24px::actions::Plus),
        ButtonIcon::Trash => render!(size24px::actions::Trash),
        ButtonIcon::Check => render!(size24px::actions::Check),
        ButtonIcon::Warning => render!(size24px::actions::WarningTriangle),
    }
}

pub fn draw_button<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    rect: Rectangle,
    label: &str,
    active: bool,
    danger: bool,
    pressed: bool,
    icon: Option<ButtonIcon>,
) {
    let (fill, stroke) = if pressed {
        if danger {
            (RED_WARN, TEXT_PRI)
        } else {
            (BTN_ACTIVE, ACCENT)
        }
    } else if danger {
        (RED_FILL, RED_WARN)
    } else if active {
        (BTN_ACTIVE, BTN_ACTIVE_BORDER)
    } else {
        (BTN_FILL, BORDER)
    };

    let _ = RoundedRectangle::with_equal_corners(rect, Size::new(8, 8))
        .into_styled(
            PrimitiveStyleBuilder::new()
                .fill_color(fill)
                .stroke_color(stroke)
                .stroke_width(2)
                .build(),
        )
        .draw(target);

    let cy = rect.top_left.y + (rect.size.height as i32) / 2;
    match icon {
        Some(ic) if label.is_empty() => {
            let tl = Point::new(
                rect.top_left.x + (rect.size.width as i32) / 2 - 12,
                cy - 12,
            );
            draw_iconoir(target, ic, tl, TEXT_PRI);
        }
        Some(ic) => {
            let tl = Point::new(rect.top_left.x + 12, cy - 12);
            draw_iconoir(target, ic, tl, TEXT_PRI);
            let text_cx = rect.top_left.x + 24 + ((rect.size.width as i32 - 24) / 2);
            draw_text_aligned(
                target,
                &FONT_UI,
                label,
                Point::new(text_cx, cy),
                VerticalPosition::Center,
                HorizontalAlignment::Center,
                TEXT_PRI,
            );
        }
        None => {
            let text_cx = rect.top_left.x + (rect.size.width as i32) / 2;
            draw_text_aligned(
                target,
                &FONT_UI,
                label,
                Point::new(text_cx, cy),
                VerticalPosition::Center,
                HorizontalAlignment::Center,
                TEXT_PRI,
            );
        }
    }
}

#[derive(Clone)]
pub struct TileViewData {
    pub label: heapless::String<28>,
    pub number: heapless::String<20>,
    pub unit: heapless::String<16>,
    pub stale: bool,
    pub is_hero: bool,
    pub widget: WidgetKind,
    pub norm_fraction: Option<f32>,
    pub redline_frac: f32,
    pub in_redline: bool,
}

/// Safe strictly-interior rectangle inside a 10px-radius, 2px-stroke tile card
/// excluding the top label header strip (`y + 28`).
#[inline]
pub fn tile_inner_rect(rect: Rectangle) -> Rectangle {
    Rectangle::new(
        Point::new(rect.top_left.x + 8, rect.top_left.y + 28),
        Size::new(
            rect.size.width.saturating_sub(16),
            rect.size.height.saturating_sub(36),
        ),
    )
}

fn draw_card_frame<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    rect: Rectangle,
    view: &TileViewData,
) -> (Rgb565, Rgb565) {
    let bg = if view.is_hero { CARD_HERO_BG } else { CARD_BG };
    let border = if view.stale {
        BORDER_STALE
    } else if view.in_redline {
        RED_WARN
    } else if view.is_hero {
        BORDER_HERO
    } else {
        BORDER
    };

    let _ = RoundedRectangle::with_equal_corners(rect, Size::new(10, 10))
        .into_styled(
            PrimitiveStyleBuilder::new()
                .fill_color(bg)
                .stroke_color(border)
                .stroke_width(2)
                .build(),
        )
        .draw(target);

    draw_text_aligned(
        target,
        &FONT_LABEL,
        view.label.as_str(),
        Point::new(rect.top_left.x + 12, rect.top_left.y + 8),
        VerticalPosition::Top,
        HorizontalAlignment::Left,
        TEXT_DIM,
    );

    let val_col = if view.stale {
        AMBER
    } else if view.in_redline {
        RED_WARN
    } else {
        TEXT_PRI
    };
    (bg, val_col)
}

pub fn draw_tile<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    rect: Rectangle,
    view: &TileViewData,
    outline_dirty: bool,
    value_dirty: bool,
) {
    if !outline_dirty && !value_dirty {
        return;
    }

    let bg = if view.is_hero { CARD_HERO_BG } else { CARD_BG };
    let val_col = if view.stale {
        AMBER
    } else if view.in_redline {
        RED_WARN
    } else {
        TEXT_PRI
    };

    if outline_dirty {
        let _ = draw_card_frame(target, rect, view);
    }

    let inner = tile_inner_rect(rect);
    if value_dirty && !outline_dirty {
        let _ = target.fill_solid(&inner, bg);
    }

    match view.widget {
        WidgetKind::NumericCard => draw_numeric_inner(target, inner, view, val_col),
        WidgetKind::BarGauge => draw_bar_gauge_inner(target, inner, view, val_col),
        WidgetKind::ArcDial => draw_arc_dial_inner(target, inner, view, val_col),
    }
}

fn draw_numeric_inner<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    inner: Rectangle,
    view: &TileViewData,
    val_col: Rgb565,
) {
    let font = if view.is_hero && view.number.len() <= 7 {
        &FONT_HERO
    } else {
        &FONT_NUM
    };

    let mid_y = inner.top_left.y + (inner.size.height as i32 - 18) / 2;
    let cx = inner.top_left.x + (inner.size.width as i32) / 2;
    draw_text_aligned(
        target,
        font,
        view.number.as_str(),
        Point::new(cx, mid_y),
        VerticalPosition::Center,
        HorizontalAlignment::Center,
        val_col,
    );

    if !view.unit.is_empty() {
        draw_text_aligned(
            target,
            &FONT_UI,
            view.unit.as_str(),
            Point::new(inner.top_left.x + inner.size.width as i32 - 4, inner.top_left.y + inner.size.height as i32 - 2),
            VerticalPosition::Bottom,
            HorizontalAlignment::Right,
            ACCENT,
        );
    }
}

fn draw_bar_gauge_inner<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    inner: Rectangle,
    view: &TileViewData,
    val_col: Rgb565,
) {
    let cx = inner.top_left.x + (inner.size.width as i32) / 2;
    let frac = view.norm_fraction.unwrap_or(0.0).clamp(0.0, 1.0);
    let fill_col = if view.stale {
        AMBER
    } else if view.in_redline {
        GAUGE_REDLINE
    } else {
        ACCENT
    };

    if inner.size.width >= inner.size.height {
        // Horizontal bar in lower half; crisp number + unit above.
        let val_y = inner.top_left.y + (inner.size.height as i32 - 36) / 2;
        draw_text_aligned(
            target,
            &FONT_NUM,
            view.number.as_str(),
            Point::new(inner.top_left.x + 6, val_y),
            VerticalPosition::Center,
            HorizontalAlignment::Left,
            val_col,
        );
        if !view.unit.is_empty() {
            draw_text_aligned(
                target,
                &FONT_UI,
                view.unit.as_str(),
                Point::new(inner.top_left.x + inner.size.width as i32 - 6, val_y),
                VerticalPosition::Center,
                HorizontalAlignment::Right,
                ACCENT,
            );
        }

        let bar_h = 18u32;
        let bar_w = inner.size.width.saturating_sub(12);
        let bar_x = inner.top_left.x + 6;
        let bar_y = inner.top_left.y + inner.size.height as i32 - bar_h as i32 - 4;
        let track = Rectangle::new(Point::new(bar_x, bar_y), Size::new(bar_w, bar_h));
        let _ = track
            .into_styled(
                PrimitiveStyleBuilder::new()
                    .fill_color(GAUGE_TRACK)
                    .stroke_color(BORDER)
                    .stroke_width(1)
                    .build(),
            )
            .draw(target);

        let fill_w = ((bar_w.saturating_sub(4)) as f32 * frac) as u32;
        if fill_w > 0 {
            let _ = Rectangle::new(
                Point::new(bar_x + 2, bar_y + 2),
                Size::new(fill_w, bar_h - 4),
            )
            .into_styled(PrimitiveStyleBuilder::new().fill_color(fill_col).build())
            .draw(target);
        }

        // Redline zone marker
        if view.redline_frac > 0.05 && view.redline_frac < 0.99 {
            let rx = bar_x + 2 + ((bar_w.saturating_sub(4)) as f32 * view.redline_frac) as i32;
            let _ = Line::new(Point::new(rx, bar_y), Point::new(rx, bar_y + bar_h as i32 - 1))
                .into_styled(PrimitiveStyleBuilder::new().stroke_color(GAUGE_REDLINE).stroke_width(2).build())
                .draw(target);
        }
    } else {
        // Vertical bar on left, numeric + unit on right.
        let bar_w = 22u32;
        let bar_h = inner.size.height.saturating_sub(12);
        let bar_x = inner.top_left.x + 8;
        let bar_y = inner.top_left.y + 6;
        let track = Rectangle::new(Point::new(bar_x, bar_y), Size::new(bar_w, bar_h));
        let _ = track
            .into_styled(
                PrimitiveStyleBuilder::new()
                    .fill_color(GAUGE_TRACK)
                    .stroke_color(BORDER)
                    .stroke_width(1)
                    .build(),
            )
            .draw(target);

        let usable_h = bar_h.saturating_sub(4);
        let fill_h = (usable_h as f32 * frac) as u32;
        if fill_h > 0 {
            let fy = bar_y + 2 + (usable_h - fill_h) as i32;
            let _ = Rectangle::new(Point::new(bar_x + 2, fy), Size::new(bar_w - 4, fill_h))
                .into_styled(PrimitiveStyleBuilder::new().fill_color(fill_col).build())
                .draw(target);
        }

        let text_cx = bar_x + bar_w as i32 + ((inner.size.width as i32 - bar_w as i32 - 12) / 2);
        let mid_y = inner.top_left.y + (inner.size.height as i32) / 2 - 8;
        draw_text_aligned(
            target,
            &FONT_NUM,
            view.number.as_str(),
            Point::new(text_cx.max(cx), mid_y),
            VerticalPosition::Center,
            HorizontalAlignment::Center,
            val_col,
        );
        if !view.unit.is_empty() {
            draw_text_aligned(
                target,
                &FONT_UI,
                view.unit.as_str(),
                Point::new(text_cx.max(cx), mid_y + 22),
                VerticalPosition::Top,
                HorizontalAlignment::Center,
                ACCENT,
            );
        }
    }
}

fn draw_arc_dial_inner<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    inner: Rectangle,
    view: &TileViewData,
    val_col: Rgb565,
) {
    let frac = view.norm_fraction.unwrap_or(0.0).clamp(0.0, 1.0);
    let fill_col = if view.stale {
        AMBER
    } else if view.in_redline {
        GAUGE_REDLINE
    } else {
        ACCENT
    };

    let stroke_w: u32 = if inner.size.width >= 260 && inner.size.height >= 160 {
        10
    } else {
        7
    };
    let max_diam = inner
        .size
        .width
        .min(inner.size.height.saturating_sub(14))
        .saturating_sub(stroke_w + 6)
        .max(44);
    let r = (max_diam as f32) * 0.5;
    let cx = inner.top_left.x + (inner.size.width as i32) / 2;
    let cy = inner.top_left.y + (inner.size.height as i32) / 2 - 2;
    let center = Point::new(cx, cy);

    // 240-deg sweep starting at 150 deg (bottom-left) clockwise to 390 deg (bottom-right)
    let _ = Arc::with_center(center, max_diam, 150.0.deg(), 240.0.deg())
        .into_styled(
            PrimitiveStyleBuilder::new()
                .stroke_color(GAUGE_TRACK)
                .stroke_width(stroke_w)
                .stroke_alignment(StrokeAlignment::Center)
                .build(),
        )
        .draw(target);

    // Redline zone at top of sweep
    if view.redline_frac < 0.99 {
        let rl_start = 150.0 + 240.0 * view.redline_frac.clamp(0.0, 1.0);
        let rl_sweep = 240.0 * (1.0 - view.redline_frac.clamp(0.0, 1.0));
        if rl_sweep > 2.0 {
            let _ = Arc::with_center(center, max_diam, rl_start.deg(), rl_sweep.deg())
                .into_styled(
                    PrimitiveStyleBuilder::new()
                        .stroke_color(RED_FILL)
                        .stroke_width(stroke_w)
                        .stroke_alignment(StrokeAlignment::Center)
                        .build(),
                )
                .draw(target);
        }
    }

    // Active arc sweep
    let sweep_deg = 240.0 * frac;
    if sweep_deg >= 1.5 {
        let _ = Arc::with_center(center, max_diam, 150.0.deg(), sweep_deg.deg())
            .into_styled(
                PrimitiveStyleBuilder::new()
                    .stroke_color(fill_col)
                    .stroke_width(stroke_w)
                    .stroke_alignment(StrokeAlignment::Center)
                    .build(),
            )
            .draw(target);
    }

    // 5 minor radial tick marks inside track
    let tick_outer = r - (stroke_w as f32) * 0.5 - 1.0;
    let tick_inner = (tick_outer - 5.0).max(8.0);
    for i in 0..=4 {
        let ang_rad = (150.0 + (i as f32) * 60.0) * (PI / 180.0);
        let (sa, ca) = (ang_rad.sin(), ang_rad.cos());
        let p0 = Point::new(
            cx + (tick_inner * ca) as i32,
            cy + (tick_inner * sa) as i32,
        );
        let p1 = Point::new(
            cx + (tick_outer * ca) as i32,
            cy + (tick_outer * sa) as i32,
        );
        let _ = Line::new(p0, p1)
            .into_styled(
                PrimitiveStyleBuilder::new()
                    .stroke_color(BORDER_HERO)
                    .stroke_width(1)
                    .build(),
            )
            .draw(target);
    }

    // Outer tip indicator dot / short needle stub (keeps center clean for crisp numeric text)
    let val_rad = (150.0 + sweep_deg) * (PI / 180.0);
    let n0_r = (r - (stroke_w as f32) * 0.5 - 6.0).max(8.0);
    let n1_r = r + (stroke_w as f32) * 0.45;
    let p_in = Point::new(
        cx + (n0_r * val_rad.cos()) as i32,
        cy + (n0_r * val_rad.sin()) as i32,
    );
    let p_out = Point::new(
        cx + (n1_r * val_rad.cos()) as i32,
        cy + (n1_r * val_rad.sin()) as i32,
    );
    let _ = Line::new(p_in, p_out)
        .into_styled(
            PrimitiveStyleBuilder::new()
                .stroke_color(TEXT_PRI)
                .stroke_width(2)
                .build(),
        )
        .draw(target);

    // Numeric value + unit centered cleanly inside the dial cavity
    draw_text_aligned(
        target,
        &FONT_NUM,
        view.number.as_str(),
        Point::new(cx, cy + 4),
        VerticalPosition::Center,
        HorizontalAlignment::Center,
        val_col,
    );
    if !view.unit.is_empty() {
        draw_text_aligned(
            target,
            &FONT_LABEL,
            view.unit.as_str(),
            Point::new(cx, cy + (r as i32).min(inner.size.height as i32 / 2 - 4)),
            VerticalPosition::Bottom,
            HorizontalAlignment::Center,
            ACCENT,
        );
    }
}
