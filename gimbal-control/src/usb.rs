// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Physical USB identity reported by Linux sysfs.

use std::ffi::OsStr;
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

fn property_error(path: &Path, error: io::Error) -> io::Error {
    io::Error::new(
        error.kind(),
        format!("Cannot read {}: {error}", path.display()),
    )
}

fn require_type(node: &Path, expected: &str) -> io::Result<()> {
    let subsystem = node.join("subsystem");
    let target = fs::read_link(&subsystem).map_err(|error| property_error(&subsystem, error))?;
    let event_path = node.join("uevent");
    let event =
        fs::read_to_string(&event_path).map_err(|error| property_error(&event_path, error))?;
    let kind = event.lines().find_map(|line| line.strip_prefix("DEVTYPE="));
    if target.file_name() != Some(OsStr::new("usb")) || kind != Some(expected) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("Expected {expected} at {}", node.display()),
        ));
    }
    Ok(())
}

pub(crate) fn interface_device(endpoint: &Path) -> io::Result<PathBuf> {
    let interface = fs::canonicalize(endpoint)?;
    require_type(&interface, "usb_interface")?;
    // Linux USB core sets a USB interface's parent to its owning USB device.
    let parent = interface
        .parent()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "USB interface has no parent"))?;
    require_type(parent, "usb_device")?;
    Ok(parent.to_path_buf())
}

pub(crate) fn matches_ids(device: &Path, vendor: u16, product: u16) -> io::Result<bool> {
    let read_id = |name| -> io::Result<u16> {
        let path = device.join(name);
        let text = fs::read_to_string(&path).map_err(|error| property_error(&path, error))?;
        u16::from_str_radix(text.trim(), 16).map_err(|err| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("Invalid {}: {err}", path.display()),
            )
        })
    };
    let actual_vendor = read_id("idVendor")?;
    Ok(actual_vendor == vendor && read_id("idProduct")? == product)
}
