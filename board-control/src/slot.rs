// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    ptr,
    sync::atomic::{AtomicPtr, Ordering},
};

pub(crate) struct Slot<T: Send>(AtomicPtr<T>);

impl<T: Send> Default for Slot<T> {
    fn default() -> Self {
        Self(AtomicPtr::new(ptr::null_mut()))
    }
}

impl<T: Send> Slot<T> {
    pub(crate) fn put(&self, value: T) -> bool {
        let raw = Box::into_raw(Box::new(value));
        // Publish the complete value in one exchange. There is no reserved
        // slot that another thread has to wait for the owner to fill.
        if self
            .0
            .compare_exchange(ptr::null_mut(), raw, Ordering::Release, Ordering::Relaxed)
            .is_err()
        {
            // SAFETY: the failed exchange did not publish this allocation.
            drop(unsafe { Box::from_raw(raw) });
            return false;
        }
        true
    }

    pub(crate) fn take(&self) -> Option<T> {
        if self.0.load(Ordering::Relaxed).is_null() {
            return None;
        }
        let raw = self.0.swap(ptr::null_mut(), Ordering::Acquire);
        if raw.is_null() {
            return None;
        }
        // SAFETY: only the swap that removed the published pointer owns it.
        Some(*unsafe { Box::from_raw(raw) })
    }
}

impl<T: Send> Drop for Slot<T> {
    fn drop(&mut self) {
        drop(self.take());
    }
}
