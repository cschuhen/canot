use embedded_graphics::{pixelcolor::Rgb565, prelude::*, primitives::Rectangle};
use u8g2_fonts::{
    fonts,
    types::{FontColor, HorizontalAlignment, VerticalPosition},
    FontRenderer,
};

// Marine dark RGB565 palette
pub const BG: Rgb565 = Rgb565::new(2, 5, 7);
pub const HEADER_BG: Rgb565 = Rgb565::new(3, 12, 16);
pub const CARD_BG: Rgb565 = Rgb565::new(4, 9, 12);
pub const CARD_HERO_BG: Rgb565 = Rgb565::new(5, 11, 16);
pub const BORDER: Rgb565 = Rgb565::new(10, 24, 24);
pub const BORDER_HERO: Rgb565 = Rgb565::new(0, 40, 24);
pub const BORDER_STALE: Rgb565 = Rgb565::new(22, 20, 6);
pub const ACCENT: Rgb565 = Rgb565::new(0, 50, 28);
pub const TEXT_PRI: Rgb565 = Rgb565::WHITE;
pub const TEXT_DIM: Rgb565 = Rgb565::new(16, 36, 20);
pub const AMBER: Rgb565 = Rgb565::new(31, 46, 6);
pub const RED_WARN: Rgb565 = Rgb565::new(26, 12, 6);
pub const RED_FILL: Rgb565 = Rgb565::new(18, 6, 4);
pub const GREEN_OK: Rgb565 = Rgb565::new(4, 52, 16);
pub const BTN_FILL: Rgb565 = Rgb565::new(4, 16, 20);
pub const BTN_ACTIVE: Rgb565 = Rgb565::new(0, 32, 22);
pub const BTN_ACTIVE_BORDER: Rgb565 = Rgb565::new(0, 52, 28);
pub const GAUGE_TRACK: Rgb565 = Rgb565::new(6, 14, 18);
pub const GAUGE_REDLINE: Rgb565 = Rgb565::new(28, 12, 6);

// Const U8g2 renderers compiled only for these five referenced fonts.
pub const FONT_LABEL: FontRenderer = FontRenderer::new::<fonts::u8g2_font_helvB12_tf>();
pub const FONT_UI: FontRenderer = FontRenderer::new::<fonts::u8g2_font_helvB14_tf>();
pub const FONT_TITLE: FontRenderer = FontRenderer::new::<fonts::u8g2_font_helvB18_tf>();
pub const FONT_NUM: FontRenderer = FontRenderer::new::<fonts::u8g2_font_logisoso24_tf>();
pub const FONT_HERO: FontRenderer = FontRenderer::new::<fonts::u8g2_font_logisoso38_tf>();

/// Draw aligned text using `FontColor::Transparent` (required for proportional U8g2 fonts).
pub fn draw_text_aligned<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    font: &FontRenderer,
    text: &str,
    pos: Point,
    vpos: VerticalPosition,
    halign: HorizontalAlignment,
    color: Rgb565,
) {
    let _ = font.render_aligned(text, pos, vpos, halign, FontColor::Transparent(color), target);
}

/// Draw centered multi-line or wrapped text inside `bounds` cleanly without overflow.
pub fn draw_wrapped_lines<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    font: &FontRenderer,
    text: &str,
    bounds: Rectangle,
    line_step: i32,
    halign: HorizontalAlignment,
    color: Rgb565,
) {
    let mut y = bounds.top_left.y;
    let x = match halign {
        HorizontalAlignment::Left => bounds.top_left.x,
        HorizontalAlignment::Center => bounds.top_left.x + (bounds.size.width as i32) / 2,
        HorizontalAlignment::Right => bounds.top_left.x + bounds.size.width as i32,
    };

    for raw_line in text.split('\n') {
        let mut line_buf: heapless::String<128> = heapless::String::new();
        for word in raw_line.split_whitespace() {
            let mut candidate = line_buf.clone();
            if !candidate.is_empty() {
                let _ = candidate.push(' ');
            }
            if candidate.push_str(word).is_err() {
                break;
            }
            let fits = font
                .get_rendered_dimensions(candidate.as_str(), Point::zero(), VerticalPosition::Top)
                .map_or(true, |dim| {
                    dim.bounding_box
                        .map_or(true, |b| b.size.width <= bounds.size.width)
                });
            if fits || line_buf.is_empty() {
                line_buf = candidate;
            } else {
                draw_text_aligned(
                    target,
                    font,
                    line_buf.as_str(),
                    Point::new(x, y),
                    VerticalPosition::Top,
                    halign,
                    color,
                );
                y += line_step;
                line_buf.clear();
                let _ = line_buf.push_str(word);
            }
        }
        if !line_buf.is_empty() {
            draw_text_aligned(
                target,
                font,
                line_buf.as_str(),
                Point::new(x, y),
                VerticalPosition::Top,
                halign,
                color,
            );
            y += line_step;
        }
    }
}
