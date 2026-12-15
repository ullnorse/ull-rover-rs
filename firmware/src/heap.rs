//! The internal heap, which is the radio's.

use core::sync::atomic::{AtomicUsize, Ordering};

use esp_alloc::MemoryCapability;

static LOWEST: AtomicUsize = AtomicUsize::new(usize::MAX);

/// Free bytes now. Called often while a viewer watches, so that
/// [`lowest_internal`] is close to the truth.
pub fn free_internal() -> usize {
    let free = esp_alloc::HEAP.free_caps(MemoryCapability::Internal.into());
    LOWEST.fetch_min(free, Ordering::Relaxed);
    free
}

/// The least [`free_internal`] has returned since boot.
pub fn lowest_internal() -> usize {
    LOWEST.load(Ordering::Relaxed)
}
