// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::io;
use std::os::fd::OwnedFd;
use std::time::Instant;

use crate::deadline;

pub fn invalid(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

pub(crate) fn deadline_timer(deadline: Instant) -> io::Result<Option<OwnedFd>> {
    // Read Linux time first so scheduling between the clocks can only move
    // the timer earlier. The caller rechecks its original Instant on wake.
    let at = deadline::monotonic()?;
    let remaining = deadline.saturating_duration_since(Instant::now());
    if remaining.is_zero() {
        return Ok(None);
    }
    deadline::timer(at + remaining).map(Some)
}
