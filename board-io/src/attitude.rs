// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use rustix::net::{
    AddressFamily, SocketAddrUnix, SocketFlags, SocketType, connect, socket_with,
    sockopt::socket_peercred,
};
use serde::Deserialize;
use std::{
    fs,
    io::{self, Read},
    num::NonZeroU64,
    os::unix::{fs::MetadataExt, net::UnixStream},
    path::Path,
    path::PathBuf,
    thread,
    time::{Duration, Instant},
};

const MAX_FRAME_BYTES: usize = 512;

/// Read-only consumer of the installed board attitude provider.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Source {
    socket: PathBuf,
    provider_uid: u32,
}

impl Source {
    pub fn socket(&self) -> &Path {
        &self.socket
    }

    /// Retry startup races until the original service deadline. Once connected,
    /// this reader follows the same stream until EOF or a framing error.
    pub fn connect(&self, deadline: Instant) -> io::Result<Reader> {
        if !self.socket.is_absolute() {
            return Err(crate::invalid("attitude provider socket must be absolute"));
        }
        let boot = fs::read_to_string("/proc/sys/kernel/random/boot_id")?;
        let time_namespace = fs::metadata("/proc/self/ns/time")?.ino();
        let address = SocketAddrUnix::new(&self.socket)?;
        let socket = loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "attitude provider startup deadline elapsed",
                ));
            }
            let socket = socket_with(
                AddressFamily::UNIX,
                SocketType::STREAM,
                SocketFlags::CLOEXEC | SocketFlags::NONBLOCK,
                None,
            )?;
            match connect(&socket, &address) {
                Ok(()) => break UnixStream::from(socket),
                Err(
                    rustix::io::Errno::NOENT
                    | rustix::io::Errno::CONNREFUSED
                    | rustix::io::Errno::AGAIN,
                ) => {
                    thread::sleep(remaining.min(Duration::from_millis(10)));
                }
                Err(error) => return Err(error.into()),
            }
        };
        if socket_peercred(&socket)?.uid.as_raw() != self.provider_uid {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                "attitude provider UID differs from the configured source",
            ));
        }
        if Instant::now() >= deadline {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "attitude provider startup deadline elapsed",
            ));
        }
        socket.set_nonblocking(false)?;
        Ok(Reader {
            socket,
            boot,
            time_namespace,
        })
    }
}

pub struct Reader {
    socket: UnixStream,
    boot: String,
    time_namespace: u64,
}

/// All values retain their original paired conversion interval and source epoch.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sample {
    version: u8,
    boot_id: String,
    time_namespace: u64,
    pub source_generation: NonZeroU64,
    pub first_observed_ns: u64,
    pub last_observed_ns: u64,
    pub orientation_wxyz: [f64; 4],
    pub angular_velocity_rad_per_s: [f64; 3],
    pub projected_gravity: [f64; 3],
}

impl Sample {
    fn in_time_domain(&self, boot: &str, namespace: u64) -> bool {
        self.version == 2
            && self.boot_id == boot
            && self.time_namespace == namespace
            && self.first_observed_ns > 0
            && self.first_observed_ns <= self.last_observed_ns
    }
}

impl Reader {
    /// A null, foreign-clock or reversed interval withdraws the previous record.
    /// A framing or transport error ends the subscription.
    pub fn read(&mut self) -> io::Result<Option<Sample>> {
        let mut size = [0; 4];
        self.socket.read_exact(&mut size)?;
        let size = u32::from_le_bytes(size) as usize;
        if size == 0 || size > MAX_FRAME_BYTES {
            return Err(io::ErrorKind::InvalidData.into());
        }
        let mut frame = [0; MAX_FRAME_BYTES];
        self.socket.read_exact(&mut frame[..size])?;
        let value: Option<Sample> = serde_json::from_slice(&frame[..size])?;
        Ok(value.filter(|sample| sample.in_time_domain(self.boot.trim(), self.time_namespace)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::net::UnixListener;

    #[test]
    fn delayed_listener_uses_the_original_startup_budget() -> io::Result<()> {
        let path = std::env::temp_dir().join(format!(
            "attitude-{}-{}.sock",
            std::process::id(),
            crate::monotonic()?.as_nanos()
        ));
        let source = Source {
            socket: path.clone(),
            // SAFETY: geteuid reads the current effective UID without arguments.
            provider_uid: unsafe { libc::geteuid() },
        };
        let result = source.connect(Instant::now() + Duration::from_millis(20));
        assert!(matches!(result, Err(error) if error.kind() == io::ErrorKind::TimedOut));

        thread::scope(|scope| {
            let server = scope.spawn(|| {
                thread::sleep(Duration::from_millis(25));
                UnixListener::bind(&path)
            });
            let reader = source.connect(Instant::now() + Duration::from_secs(2));
            let listener = server.join().expect("test listener");
            fs::remove_file(&path)?;
            listener?;
            reader?;
            Ok(())
        })
    }

    #[test]
    fn attitude_frames_must_match_the_local_time_domain() -> io::Result<()> {
        let frame = serde_json::json!({
            "version": 2,
            "boot_id": "boot",
            "time_namespace": 42,
            "source_generation": 1,
            "first_observed_ns": 100,
            "last_observed_ns": 110,
            "orientation_wxyz": [1.0, 0.0, 0.0, 0.0],
            "angular_velocity_rad_per_s": [0.0, 0.0, 0.0],
            "projected_gravity": [0.0, 0.0, -1.0]
        });
        for (boot, namespace, accepted) in [
            ("boot", 42, true),
            ("other", 42, false),
            ("boot", 43, false),
        ] {
            let sample: Sample = serde_json::from_value(frame.clone())?;
            assert_eq!(sample.in_time_domain(boot, namespace), accepted);
        }
        let mut wrong_version = frame.clone();
        wrong_version["version"] = 1.into();
        let sample: Sample = serde_json::from_value(wrong_version)?;
        assert!(!sample.in_time_domain("boot", 42));
        let mut no_generation = frame;
        no_generation["source_generation"] = 0.into();
        assert!(serde_json::from_value::<Sample>(no_generation).is_err());
        Ok(())
    }
}
