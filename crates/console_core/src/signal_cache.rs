use iso11783_data::decode::{SignalId, SignalReading, SignalValue};
use serde::{Deserialize, Serialize};

/// Maximum number of distinct `(signal, instance, source)` entries cached in RAM.
pub const MAX_CACHED_SIGNALS: usize = 128;

/// Identifies a specific CAN signal stream for a widget or derived calculator.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct SignalKey {
    pub signal: SignalId,
    pub instance: u16,
    /// Optional J1939/NMEA2000 source address filter (`None` matches most recent source).
    pub source_filter: Option<u8>,
}

impl SignalKey {
    #[inline]
    pub const fn new(signal: SignalId, instance: u16) -> Self {
        Self {
            signal,
            instance,
            source_filter: None,
        }
    }

    #[inline]
    pub const fn with_source(signal: SignalId, instance: u16, source: u8) -> Self {
        Self {
            signal,
            instance,
            source_filter: Some(source),
        }
    }
}

/// Latest cached value and timestamp for a signal stream.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CachedSignal {
    pub value: SignalValue,
    pub last_seen_ms: u64,
    pub source_addr: u8,
}

#[derive(Copy, Clone, Debug)]
struct CacheEntry {
    signal: SignalId,
    instance: u16,
    source_addr: u8,
    value: SignalValue,
    last_seen_ms: u64,
}

/// Fixed-capacity RAM cache of latest decoded SI values.
#[derive(Clone, Debug)]
pub struct SignalCache {
    entries: heapless::Vec<CacheEntry, MAX_CACHED_SIGNALS>,
}

impl Default for SignalCache {
    fn default() -> Self {
        Self::new()
    }
}

impl SignalCache {
    pub const fn new() -> Self {
        Self {
            entries: heapless::Vec::new(),
        }
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Insert or update a decoded reading from `source_addr` at `now_ms`.
    pub fn update(&mut self, reading: SignalReading, source_addr: u8, now_ms: u64) {
        if let Some(existing) = self.entries.iter_mut().find(|e| {
            e.signal == reading.signal
                && e.instance == reading.instance
                && e.source_addr == source_addr
        }) {
            existing.value = reading.value;
            existing.last_seen_ms = now_ms;
            return;
        }

        let entry = CacheEntry {
            signal: reading.signal,
            instance: reading.instance,
            source_addr,
            value: reading.value,
            last_seen_ms: now_ms,
        };
        if self.entries.push(entry).is_err() {
            // Evict the oldest entry when full so live traffic never stalls.
            if let Some((oldest_idx, _)) = self
                .entries
                .iter()
                .enumerate()
                .min_by_key(|(_, e)| e.last_seen_ms)
            {
                self.entries[oldest_idx] = entry;
            }
        }
    }

    /// Look up the latest matching entry for `key` regardless of age.
    pub fn get(&self, key: &SignalKey) -> Option<CachedSignal> {
        let mut best: Option<&CacheEntry> = None;
        for e in &self.entries {
            if e.signal != key.signal || e.instance != key.instance {
                continue;
            }
            if let Some(sa) = key.source_filter {
                if e.source_addr != sa {
                    continue;
                }
            }
            if best.map_or(true, |b| e.last_seen_ms >= b.last_seen_ms) {
                best = Some(e);
            }
        }
        best.map(|e| CachedSignal {
            value: e.value,
            last_seen_ms: e.last_seen_ms,
            source_addr: e.source_addr,
        })
    }

    /// Look up `key`, returning `None` if never seen or older than `stale_timeout_ms`.
    pub fn get_fresh(&self, key: &SignalKey, now_ms: u64, stale_timeout_ms: u64) -> Option<CachedSignal> {
        let c = self.get(key)?;
        if now_ms.saturating_sub(c.last_seen_ms) > stale_timeout_ms {
            None
        } else {
            Some(c)
        }
    }
}
