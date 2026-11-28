use console_core::config::MAX_TILES_PER_PAGE;
use embedded_graphics::{pixelcolor::Rgb565, prelude::*};

/// Wraps a `DrawTarget<Color = Rgb565>` and counts pixels/bytes written per frame for PSRAM telemetry.
pub struct CountingDrawTarget<'a, D: DrawTarget<Color = Rgb565>> {
    inner: &'a mut D,
    pub pixels_written: u64,
}

impl<'a, D: DrawTarget<Color = Rgb565>> CountingDrawTarget<'a, D> {
    pub fn new(inner: &'a mut D) -> Self {
        Self {
            inner,
            pixels_written: 0,
        }
    }

    #[inline]
    pub fn bytes_written(&self) -> u64 {
        self.pixels_written.saturating_mul(2)
    }
}

impl<D: DrawTarget<Color = Rgb565> + OriginDimensions> OriginDimensions for CountingDrawTarget<'_, D> {
    fn size(&self) -> Size {
        self.inner.size()
    }
}

impl<D: DrawTarget<Color = Rgb565> + OriginDimensions> DrawTarget for CountingDrawTarget<'_, D> {
    type Color = Rgb565;
    type Error = D::Error;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        let inner = &mut self.inner;
        let mut count = 0u64;
        inner.draw_iter(pixels.into_iter().inspect(|_| {
            count += 1;
        }))?;
        self.pixels_written += count;
        Ok(())
    }

    fn fill_contiguous<I>(&mut self, area: &embedded_graphics::primitives::Rectangle, colors: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Self::Color>,
    {
        let area_px = (area.size.width as u64).saturating_mul(area.size.height as u64);
        self.pixels_written += area_px;
        self.inner.fill_contiguous(area, colors)
    }

    fn fill_solid(&mut self, area: &embedded_graphics::primitives::Rectangle, color: Self::Color) -> Result<(), Self::Error> {
        let area_px = (area.size.width as u64).saturating_mul(area.size.height as u64);
        self.pixels_written += area_px;
        self.inner.fill_solid(area, color)
    }

    fn clear(&mut self, color: Self::Color) -> Result<(), Self::Error> {
        // Defer pixel counting accurately when inner clear delegates or count display bounds cleanly later.
        self.inner.clear(color)
    }
}

#[inline]
pub fn fnv1a_bytes(seed: u32, data: &[u8]) -> u32 {
    let mut h = if seed == 0 { 0x811c_9dc5 } else { seed };
    for &b in data {
        h ^= b as u32;
        h = h.wrapping_mul(0x0100_0193);
    }
    if h == 0 { 1 } else { h }
}

/// Per-buffer dirty-hash state guaranteeing Buf A and Buf B stay bit-identical to `render_full`.
pub struct DoubleBufferDirty {
    pub buf_idx: usize,
    pub generation: u32,
    pub needs_full: [bool; 2],
    pub header_hash: [u32; 2],
    pub rx_hash: [u32; 2],
    pub tile_count: [usize; 2],
    pub tile_outline_hash: [[u32; MAX_TILES_PER_PAGE]; 2],
    pub tile_value_hash: [[u32; MAX_TILES_PER_PAGE]; 2],
    pub screen_hash: [u32; 2],
    pub sub_panel_hash: [u32; 2],
}

impl Default for DoubleBufferDirty {
    fn default() -> Self {
        Self::new()
    }
}

impl DoubleBufferDirty {
    pub const fn new() -> Self {
        Self {
            buf_idx: 0,
            generation: 0,
            needs_full: [true, true],
            header_hash: [0; 2],
            rx_hash: [0; 2],
            tile_count: [usize::MAX; 2],
            tile_outline_hash: [[0; MAX_TILES_PER_PAGE]; 2],
            tile_value_hash: [[0; MAX_TILES_PER_PAGE]; 2],
            screen_hash: [0; 2],
            sub_panel_hash: [0; 2],
        }
    }

    pub fn invalidate_both(&mut self) {
        self.generation = self.generation.wrapping_add(1);
        self.needs_full = [true, true];
        self.header_hash = [0; 2];
        self.rx_hash = [0; 2];
        self.tile_count = [usize::MAX; 2];
        self.tile_outline_hash = [[0; MAX_TILES_PER_PAGE]; 2];
        self.tile_value_hash = [[0; MAX_TILES_PER_PAGE]; 2];
        self.screen_hash = [0; 2];
        self.sub_panel_hash = [0; 2];
    }

    #[inline]
    pub fn begin_frame(&self) -> usize {
        self.buf_idx
    }

    #[inline]
    pub fn commit_frame(&mut self, wrote: bool) {
        if wrote {
            self.buf_idx ^= 1;
        }
    }
}
