// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::ffi::OsStr;
use std::fs;
use std::io;
use std::os::unix::fs::{FileTypeExt, MetadataExt};
use std::path::Path;

use crate::usb;
use onboard_hardware_sdk::gimbal::UsbIdentity;

pub(super) fn verify_endpoint(
    identity: &UsbIdentity,
    class: &Path,
    endpoint: &Path,
) -> io::Result<u64> {
    let node = fs::metadata(endpoint)?;
    if !node.file_type().is_char_device() {
        return Err(io::Error::other(
            "configured CDC endpoint is not a character device",
        ));
    }
    verify(identity, class, node.rdev())?;
    Ok(node.rdev())
}

fn verify(identity: &UsbIdentity, class: &Path, device_number: u64) -> io::Result<()> {
    if identity.serial.trim().is_empty() {
        return Err(io::Error::other("USB serial identity is empty"));
    }
    let mut matched = None;
    for entry in fs::read_dir(class)? {
        let tty = entry?.path();
        let interface = tty.join("device");
        match fs::read_link(interface.join("driver")) {
            Ok(driver) if driver.file_name() == Some(OsStr::new("cdc_acm")) => {}
            Err(e) if e.kind() != io::ErrorKind::NotFound => return Err(e),
            _ => continue,
        }
        let device = usb::interface_device(&interface)?;
        if !usb::matches_ids(&device, identity.vid, identity.pid)? {
            continue;
        }
        match fs::read_to_string(device.join("serial")) {
            Ok(value) if value.trim_end() == identity.serial => {}
            Err(e) if e.kind() != io::ErrorKind::NotFound => return Err(e),
            _ => continue,
        }
        let dev = fs::read_to_string(tty.join("dev"))?;
        let (major, minor) = dev
            .trim()
            .split_once(':')
            .ok_or_else(|| io::Error::other("invalid tty device number"))?;
        let num = libc::makedev(
            major.parse().map_err(io::Error::other)?,
            minor.parse().map_err(io::Error::other)?,
        );
        if matched.replace(num).is_some() {
            return Err(io::Error::other("ambiguous USB CDC identity"));
        }
    }
    if matched != Some(device_number) {
        return Err(io::Error::other(
            "USB identity does not match the configured CDC tty",
        ));
    }
    Ok(())
}
