//! ESP32-S3 internal SPI Flash storage backend (`sequential-storage` + `esp-storage`).
//!
//! Pure-Rust wear-leveled key-value storage over 256 KiB of internal 16 MiB SPI Flash
//! (`0x00FB_0000..0x00FF_0000`, strictly past the `factory` partition, or the top 256 KiB
//! if a smaller flash size is detected).
//! Files are stored atomically as 3 KiB chunks (`{path}#0..N`) committed by `{path}#meta`,
//! while pausing Core 1's `DMA_OUT_CH0` `out_eof` ISR across Flash transactions so Core 1
//! never contends with MSPI cache lockouts.

use alloc::{boxed::Box, format, string::String, vec::Vec};
use core::{
    future::Future,
    ops::Range,
    pin::pin,
    task::{Context, Poll, RawWaker, RawWakerVTable, Waker},
};

use console_core::{StorageBackend, StoreError};
use embedded_storage::nor_flash::{
    ErrorType, NorFlash as SyncNorFlash, ReadNorFlash as SyncReadNorFlash,
};
use embedded_storage_async::nor_flash::{
    MultiwriteNorFlash as AsyncMultiwriteNorFlash, NorFlash as AsyncNorFlash,
    ReadNorFlash as AsyncReadNorFlash,
};
use esp_hal::delay::Delay;
use esp_storage::{FlashStorage, FlashStorageError};
use sequential_storage::{
    cache::NoCache,
    map::{fetch_item, store_item},
};

const DEFAULT_PARTITION_OFFSET: u32 = 0x00FB_0000;
const VOLUME_BYTES: u32 = 64 * 4096; // 256 KiB = 64 x 4 KiB sectors
const CHUNK_BYTES: usize = 3072; // Fits cleanly in a single 4096 B sector with header + key

#[repr(align(4))]
struct AlignedScratch([u8; 3840]);

fn block_on_ready<F: Future>(fut: F) -> F::Output {
    const VTABLE: RawWakerVTable = RawWakerVTable::new(
        |_| RawWaker::new(core::ptr::null(), &VTABLE),
        |_| {},
        |_| {},
        |_| {},
    );
    let waker = unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) };
    let mut cx = Context::from_waker(&waker);
    let mut pinned = pin!(fut);
    loop {
        if let Poll::Ready(out) = pinned.as_mut().poll(&mut cx) {
            return out;
        }
    }
}

struct AsyncFlashAdapter<'a>(&'a mut FlashStorage);

impl ErrorType for AsyncFlashAdapter<'_> {
    type Error = FlashStorageError;
}

impl AsyncReadNorFlash for AsyncFlashAdapter<'_> {
    const READ_SIZE: usize = <FlashStorage as SyncReadNorFlash>::READ_SIZE;

    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        SyncReadNorFlash::read(self.0, offset, bytes)
    }

    fn capacity(&self) -> usize {
        SyncReadNorFlash::capacity(self.0)
    }
}

impl AsyncNorFlash for AsyncFlashAdapter<'_> {
    const WRITE_SIZE: usize = <FlashStorage as SyncNorFlash>::WRITE_SIZE;
    const ERASE_SIZE: usize = <FlashStorage as SyncNorFlash>::ERASE_SIZE;

    async fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        SyncNorFlash::erase(self.0, from, to)
    }

    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        SyncNorFlash::write(self.0, offset, bytes)
    }
}

impl AsyncMultiwriteNorFlash for AsyncFlashAdapter<'_> {}

/// Persistent pure-Rust `sequential-storage` backend over internal ESP32-S3 SPI Flash.
pub struct EspFlashStorage {
    flash: FlashStorage,
    flash_range: Range<u32>,
    core1_active: bool,
    scratch: Box<AlignedScratch>,
}

impl EspFlashStorage {
    pub fn new() -> Self {
        let flash = FlashStorage::new();
        let cap = SyncReadNorFlash::capacity(&flash);
        let base_offset = if cap >= (DEFAULT_PARTITION_OFFSET + VOLUME_BYTES) as usize {
            DEFAULT_PARTITION_OFFSET
        } else {
            (cap as u32).saturating_sub(VOLUME_BYTES)
        };
        let flash_range = base_offset..(base_offset + VOLUME_BYTES);
        log::info!(
            "flash: detected {} MiB SPI flash, sequential-storage range=0x{:08X}..0x{:08X} ({} KiB)",
            cap / (1024 * 1024),
            flash_range.start,
            flash_range.end,
            VOLUME_BYTES / 1024
        );
        Self {
            flash,
            flash_range,
            core1_active: false,
            scratch: Box::new(AlignedScratch([0u8; 3840])),
        }
    }

    /// Enable Core 1 DMA EOF masking once `ws_esp32_s3_touch_lcd_5::init` has started Core 1.
    pub fn set_core1_active(&mut self, active: bool) {
        self.core1_active = active;
    }

    fn with_core1_dma_paused<R>(&mut self, f: impl FnOnce(&mut FlashStorage, &mut [u8]) -> R) -> R {
        if !self.core1_active {
            return f(&mut self.flash, &mut self.scratch.0);
        }

        // Mask Core 1's GDMA EOF refill ISR and wait 2 ms (> 10x max ISR runtime)
        // so Core 1 finishes any active PSRAM copy and remains parked in `waiti 0`
        // while internal SPI flash MSPI cache is temporarily suspended.
        let dma = unsafe { &*esp_hal::peripherals::DMA::PTR };
        dma.ch(0)
            .out_int()
            .ena()
            .modify(|_, w| w.out_eof().clear_bit());
        Delay::new().delay_millis(2);

        let res = f(&mut self.flash, &mut self.scratch.0);

        dma.ch(0)
            .out_int()
            .ena()
            .modify(|_, w| w.out_eof().set_bit());
        res
    }
}

impl StorageBackend for EspFlashStorage {
    fn read_file(&mut self, path: &str, out: &mut [u8]) -> Result<usize, StoreError> {
        let range = self.flash_range.clone();
        let meta_key = format!("{}#meta", path.trim_start_matches('/'));

        let meta: Option<Vec<u8>> = self
            .with_core1_dma_paused(|flash, buf| {
                let mut adapter = AsyncFlashAdapter(flash);
                block_on_ready(fetch_item::<String, Vec<u8>, _>(
                    &mut adapter,
                    range.clone(),
                    &mut NoCache::new(),
                    buf,
                    &meta_key,
                ))
            })
            .map_err(|_| StoreError::Io)?;

        let Some(meta_bytes) = meta else {
            return Err(StoreError::NotFound);
        };
        if meta_bytes.len() < 5 {
            return Err(StoreError::Deserialize);
        }
        let total_len =
            u32::from_le_bytes([meta_bytes[0], meta_bytes[1], meta_bytes[2], meta_bytes[3]])
                as usize;
        let chunks = meta_bytes[4] as usize;
        if total_len > out.len() {
            return Err(StoreError::Io);
        }

        let mut offset = 0usize;
        let base_path = path.trim_start_matches('/');
        for idx in 0..chunks {
            let chunk_key = format!("{}#{}", base_path, idx);
            let part: Option<Vec<u8>> = self
                .with_core1_dma_paused(|flash, buf| {
                    let mut adapter = AsyncFlashAdapter(flash);
                    block_on_ready(fetch_item::<String, Vec<u8>, _>(
                        &mut adapter,
                        range.clone(),
                        &mut NoCache::new(),
                        buf,
                        &chunk_key,
                    ))
                })
                .map_err(|_| StoreError::Io)?;
            let Some(bytes) = part else {
                return Err(StoreError::NotFound);
            };
            let end = offset + bytes.len();
            if end > total_len {
                return Err(StoreError::Io);
            }
            out[offset..end].copy_from_slice(&bytes);
            offset = end;
        }

        if offset != total_len {
            return Err(StoreError::Io);
        }
        Ok(total_len)
    }

    fn write_file(&mut self, path: &str, data: &[u8]) -> Result<(), StoreError> {
        let range = self.flash_range.clone();
        let base_path = path.trim_start_matches('/');
        let chunks = data.chunks(CHUNK_BYTES).count().max(1);
        if chunks > u8::MAX as usize {
            return Err(StoreError::Io);
        }

        for (idx, chunk) in data.chunks(CHUNK_BYTES).enumerate() {
            let chunk_key = format!("{}#{}", base_path, idx);
            let val = chunk.to_vec();
            self.with_core1_dma_paused(|flash, buf| {
                let mut adapter = AsyncFlashAdapter(flash);
                block_on_ready(store_item::<String, Vec<u8>, _>(
                    &mut adapter,
                    range.clone(),
                    &mut NoCache::new(),
                    buf,
                    &chunk_key,
                    &val,
                ))
            })
            .map_err(|_| StoreError::Io)?;
        }

        // Write empty chunk 0 only when data is empty.
        if data.is_empty() {
            let chunk_key = format!("{}#0", base_path);
            let empty = Vec::new();
            self.with_core1_dma_paused(|flash, buf| {
                let mut adapter = AsyncFlashAdapter(flash);
                block_on_ready(store_item::<String, Vec<u8>, _>(
                    &mut adapter,
                    range.clone(),
                    &mut NoCache::new(),
                    buf,
                    &chunk_key,
                    &empty,
                ))
            })
            .map_err(|_| StoreError::Io)?;
        }

        let mut meta = Vec::with_capacity(5);
        meta.extend_from_slice(&(data.len() as u32).to_le_bytes());
        meta.push(chunks as u8);
        let meta_key = format!("{}#meta", base_path);

        self.with_core1_dma_paused(|flash, buf| {
            let mut adapter = AsyncFlashAdapter(flash);
            block_on_ready(store_item::<String, Vec<u8>, _>(
                &mut adapter,
                range,
                &mut NoCache::new(),
                buf,
                &meta_key,
                &meta,
            ))
        })
        .map_err(|_| StoreError::Io)
    }
}
