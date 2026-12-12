//! Lock-free / wait-free `ArcSwap<T>` atomic `Arc<T>` pointer swap with
//! cache-line-isolated hazard slots and non-blocking Treiber retired reclamation.
//!
//! Designed specifically for asymmetric real-time dual-core Cortex-A7 (`CPU1`
//! `SCHED_FIFO` writer -> `CPU0` `SCHED_OTHER` readers):
//! - `load()` performs zero heap allocations and never blocks or acquires a mutex.
//! - `store()` never spins or blocks on preempted lower-priority readers: if an
//!    outgoing `Arc<T>` is observed in a reader hazard slot, it is pushed onto a
//!   lock-free atomic retired stack and reclaimed on a subsequent `store()` or `Drop`.

use std::cell::Cell;
use std::fmt;
use std::ptr;
use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicUsize, Ordering};
use std::sync::Arc;

const HAZARD_SLOTS: usize = 64;

static NEXT_SLOT_HINT: AtomicUsize = AtomicUsize::new(0);

thread_local! {
    static THREAD_SLOT_HINT: Cell<usize> = Cell::new(
        NEXT_SLOT_HINT.fetch_add(1, Ordering::Relaxed) & (HAZARD_SLOTS - 1)
    );
}

#[repr(align(64))]
struct HazardSlot<T> {
    in_use: AtomicBool,
    protected: AtomicPtr<T>,
}

impl<T> HazardSlot<T> {
    const fn new() -> Self {
        Self {
            in_use: AtomicBool::new(false),
            protected: AtomicPtr::new(ptr::null_mut()),
        }
    }
}

struct RetiredNode<T> {
    ptr: *mut T,
    next: *mut RetiredNode<T>,
}

/// Atomic wait-free `Arc<T>` container for zero-IPC cross-core snapshot sharing.
pub struct ArcSwap<T> {
    head: AtomicPtr<T>,
    hazards: [HazardSlot<T>; HAZARD_SLOTS],
    retired: AtomicPtr<RetiredNode<T>>,
}

// SAFETY: `ArcSwap<T>` transfers and shares `Arc<T>` across threads, requiring
// the exact same `T: Send + Sync` bounds as `Arc<T>` itself.
unsafe impl<T: Send + Sync> Send for ArcSwap<T> {}
unsafe impl<T: Send + Sync> Sync for ArcSwap<T> {}

impl<T> ArcSwap<T> {
    /// Create a new `ArcSwap` initialized with `init`.
    pub fn new(init: Arc<T>) -> Self {
        let raw = Arc::into_raw(init) as *mut T;
        Self {
            head: AtomicPtr::new(raw),
            hazards: [const { HazardSlot::new() }; HAZARD_SLOTS],
            retired: AtomicPtr::new(ptr::null_mut()),
        }
    }

    /// Create a new `ArcSwap` wrapping `val` in `Arc::new(val)`.
    pub fn from_pointee(val: T) -> Self {
        Self::new(Arc::new(val))
    }

    fn acquire_hazard_slot(&self) -> usize {
        let start = THREAD_SLOT_HINT.with(|c| c.get()) & (HAZARD_SLOTS - 1);
        loop {
            for offset in 0..HAZARD_SLOTS {
                let idx = (start + offset) & (HAZARD_SLOTS - 1);
                if self.hazards[idx]
                    .in_use
                    .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
                    .is_ok()
                {
                    if offset != 0 {
                        THREAD_SLOT_HINT.with(|c| c.set(idx));
                    }
                    return idx;
                }
            }
            std::hint::spin_loop();
        }
    }

    /// Load a cloned `Arc<T>` snapshot without locking or heap allocation.
    #[inline]
    pub fn load(&self) -> Arc<T> {
        let idx = self.acquire_hazard_slot();
        let slot = &self.hazards[idx];
        loop {
            let ptr = self.head.load(Ordering::Acquire);
            slot.protected.store(ptr, Ordering::SeqCst);
            let confirm = self.head.load(Ordering::SeqCst);
            if ptr == confirm {
                // SAFETY: `ptr` was observed in `self.head` after publishing `ptr` into
                // `slot.protected` with `SeqCst` ordering. Any concurrent `store()`/`swap()`
                // removing `ptr` afterwards will observe `slot.protected == ptr` (`SeqCst`)
                // and defer dropping `ptr`, so its reference count is guaranteed >= 1.
                let arc = unsafe {
                    Arc::increment_strong_count(ptr);
                    Arc::from_raw(ptr)
                };
                slot.protected.store(ptr::null_mut(), Ordering::Release);
                slot.in_use.store(false, Ordering::Release);
                return arc;
            }
        }
    }

    /// Atomically replace the stored `Arc<T>` with `new_val` without blocking on readers.
    #[inline]
    pub fn store(&self, new_val: Arc<T>) {
        let new_ptr = Arc::into_raw(new_val) as *mut T;
        let old_ptr = self.head.swap(new_ptr, Ordering::SeqCst);
        self.retire_or_drop(old_ptr);
    }

    /// Atomically swap the stored `Arc<T>` with `new_val` and return the previous `Arc<T>`.
    pub fn swap(&self, new_val: Arc<T>) -> Arc<T> {
        let new_ptr = Arc::into_raw(new_val) as *mut T;
        let old_ptr = self.head.swap(new_ptr, Ordering::SeqCst);
        // SAFETY: `old_ptr` was owned by `self.head` (strong_count >= 1) and has not
        // been retired or decremented yet. Incrementing strong_count gives the caller
        // an independent `Arc<T>`, while `retire_or_drop` safely releases `self.head`'s share.
        let prev_arc = unsafe {
            Arc::increment_strong_count(old_ptr);
            Arc::from_raw(old_ptr)
        };
        self.retire_or_drop(old_ptr);
        prev_arc
    }

    fn is_hazard_protected(&self, target: *mut T) -> bool {
        for slot in &self.hazards {
            if slot.in_use.load(Ordering::SeqCst)
                && slot.protected.load(Ordering::SeqCst) == target
            {
                return true;
            }
        }
        false
    }

    fn push_retired(&self, ptr: *mut T) {
        let node = Box::into_raw(Box::new(RetiredNode {
            ptr,
            next: ptr::null_mut(),
        }));
        loop {
            let cur = self.retired.load(Ordering::Relaxed);
            // SAFETY: `node` is exclusively owned before insertion into the Treiber stack.
            unsafe {
                (*node).next = cur;
            }
            if self
                .retired
                .compare_exchange_weak(cur, node, Ordering::Release, Ordering::Relaxed)
                .is_ok()
            {
                break;
            }
        }
    }

    fn drain_retired(&self) {
        let mut cur = self.retired.swap(ptr::null_mut(), Ordering::AcqRel);
        while !cur.is_null() {
            // SAFETY: `cur` was detached exclusively via atomic `swap` from `self.retired`.
            let node = unsafe { Box::from_raw(cur) };
            cur = node.next;
            if self.is_hazard_protected(node.ptr) {
                self.push_retired(node.ptr);
            } else {
                // SAFETY: `node.ptr` is no longer in `self.head` and is not in any hazard slot.
                unsafe {
                    drop(Arc::from_raw(node.ptr));
                }
            }
        }
    }

    fn retire_or_drop(&self, old_ptr: *mut T) {
        if self.is_hazard_protected(old_ptr) {
            self.push_retired(old_ptr);
        } else {
            // SAFETY: `old_ptr` was swapped out of `self.head` (`SeqCst`) and no hazard
            // slot protects it (`SeqCst`), so no reader can increment it afterward.
            unsafe {
                drop(Arc::from_raw(old_ptr));
            }
        }
        if !self.retired.load(Ordering::Acquire).is_null() {
            self.drain_retired();
        }
    }
}

impl<T: Default> Default for ArcSwap<T> {
    fn default() -> Self {
        Self::from_pointee(T::default())
    }
}

impl<T: fmt::Debug> fmt::Debug for ArcSwap<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let cur = self.load();
        f.debug_tuple("ArcSwap").field(&*cur).finish()
    }
}

impl<T> Drop for ArcSwap<T> {
    fn drop(&mut self) {
        let head_ptr = *self.head.get_mut();
        if !head_ptr.is_null() {
            // SAFETY: Exclusive `&mut self` on `Drop`; no concurrent readers exist.
            unsafe {
                drop(Arc::from_raw(head_ptr));
            }
        }
        let mut cur = *self.retired.get_mut();
        while !cur.is_null() {
            // SAFETY: Exclusive `&mut self` on `Drop`; drains all deferred nodes.
            unsafe {
                let node = Box::from_raw(cur);
                cur = node.next;
                drop(Arc::from_raw(node.ptr));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicUsize;
    use std::thread;

    struct DropTracked {
        val: u64,
        live_count: Arc<AtomicUsize>,
    }

    impl DropTracked {
        fn new(val: u64, live_count: &Arc<AtomicUsize>) -> Arc<Self> {
            live_count.fetch_add(1, Ordering::SeqCst);
            Arc::new(Self {
                val,
                live_count: Arc::clone(live_count),
            })
        }
    }

    impl Drop for DropTracked {
        fn drop(&mut self) {
            self.live_count.fetch_sub(1, Ordering::SeqCst);
        }
    }

    #[test]
    fn load_store_swap_and_exact_drop_accounting() {
        let live = Arc::new(AtomicUsize::new(0));
        {
            let sw = ArcSwap::new(DropTracked::new(10, &live));
            assert_eq!(sw.load().val, 10);
            assert_eq!(live.load(Ordering::SeqCst), 1);

            sw.store(DropTracked::new(20, &live));
            assert_eq!(sw.load().val, 20);
            assert_eq!(live.load(Ordering::SeqCst), 1);

            let prev = sw.swap(DropTracked::new(30, &live));
            assert_eq!(prev.val, 20);
            assert_eq!(sw.load().val, 30);
            assert_eq!(live.load(Ordering::SeqCst), 2);
            drop(prev);
            assert_eq!(live.load(Ordering::SeqCst), 1);
        }
        assert_eq!(live.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn multithreaded_concurrent_readers_and_writers_zero_leaks() {
        let live = Arc::new(AtomicUsize::new(0));
        let swap = Arc::new(ArcSwap::new(DropTracked::new(0, &live)));

        let mut handles = Vec::new();
        for w in 0..4u64 {
            let sw = Arc::clone(&swap);
            let lv = Arc::clone(&live);
            handles.push(thread::spawn(move || {
                for i in 1..=2_500u64 {
                    sw.store(DropTracked::new((w << 32) | i, &lv));
                }
            }));
        }
        for _ in 0..12 {
            let sw = Arc::clone(&swap);
            handles.push(thread::spawn(move || {
                let mut acc = 0u64;
                for _ in 0..10_000 {
                    let snap = sw.load();
                    acc = acc.wrapping_add(snap.val);
                }
                assert!(acc > 0);
            }));
        }

        for h in handles {
            h.join().unwrap();
        }
        // Trigger one final store so any deferred retired pointers drain immediately.
        swap.store(DropTracked::new(999_999, &live));
        assert_eq!(swap.load().val, 999_999);
        assert_eq!(live.load(Ordering::SeqCst), 1);
        drop(swap);
        assert_eq!(live.load(Ordering::SeqCst), 0);
    }
}
