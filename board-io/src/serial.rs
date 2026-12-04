// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use crate::io::deadline_timer;
use std::{
    fs::{File, OpenOptions},
    io::{self, Read, Write},
    mem::MaybeUninit,
    os::{
        fd::{AsRawFd, FromRawFd, RawFd},
        unix::fs::{MetadataExt, OpenOptionsExt},
    },
    path::Path,
    time::Instant,
};

pub struct SerialInterrupt(File);

impl SerialInterrupt {
    pub fn new() -> io::Result<Self> {
        let fd = unsafe { libc::eventfd(0, libc::EFD_CLOEXEC | libc::EFD_NONBLOCK) };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        // eventfd returned a new descriptor owned by the session.
        Ok(Self(unsafe { File::from_raw_fd(fd) }))
    }

    pub fn close(&self) -> io::Result<()> {
        // The same kernel publication closes admission and wakes the owner.
        // No consumer drains the event for the generation's entire lifetime.
        let signal = 1u64.to_ne_bytes();
        let mut event = &self.0;
        loop {
            match event.write(&signal) {
                Ok(_) => return Ok(()),
                Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => return Ok(()),
                Err(error) => return Err(error),
            }
        }
    }

    pub fn check(&self) -> io::Result<()> {
        let mut descriptor = self.descriptor();
        loop {
            if unsafe { libc::poll(&mut descriptor, 1, 0) } >= 0 {
                return Self::check_ready(descriptor.revents);
            }
            let error = io::Error::last_os_error();
            if error.kind() != io::ErrorKind::Interrupted {
                return Err(error);
            }
        }
    }

    fn descriptor(&self) -> libc::pollfd {
        libc::pollfd {
            fd: self.0.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        }
    }

    fn check_ready(events: i16) -> io::Result<()> {
        if events & libc::POLLIN != 0 {
            return Err(io::Error::new(
                io::ErrorKind::Interrupted,
                "serial operation interrupted by revocation",
            ));
        }
        if events & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL) != 0 {
            return Err(io::Error::other("serial revocation descriptor failed"));
        }
        Ok(())
    }
}

pub struct Serial(File);

impl Serial {
    pub fn validate_baud(baud: u32) -> io::Result<()> {
        if baud == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "baud must be positive",
            ));
        }
        Ok(())
    }

    pub fn open(path: &Path, baud: u32) -> io::Result<Self> {
        Self::validate_baud(baud)?;
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NOCTTY | libc::O_NONBLOCK)
            .open(path)?;
        let fd = file.as_raw_fd();
        // flock serializes simultaneous opens by cooperating clients. TIOCEXCL
        // also denies future opens through other pathnames of the same tty.
        if unsafe { libc::flock(fd, libc::LOCK_EX | libc::LOCK_NB) } < 0
            || unsafe { libc::ioctl(fd, libc::TIOCEXCL) } < 0
        {
            return Err(io::Error::last_os_error());
        }
        let port = Self(file);
        let mut term = port.settings()?;
        term.c_iflag &= !(libc::IGNBRK
            | libc::BRKINT
            | libc::PARMRK
            | libc::ISTRIP
            | libc::INLCR
            | libc::IGNCR
            | libc::ICRNL
            | libc::IXON
            | libc::IXOFF
            | libc::IXANY);
        term.c_oflag &= !libc::OPOST;
        term.c_lflag &= !(libc::ECHO | libc::ECHONL | libc::ICANON | libc::ISIG | libc::IEXTEN);
        term.c_cc[libc::VMIN] = 1;
        term.c_cc[libc::VTIME] = 0;
        term.c_cflag &= !(libc::CRTSCTS
            | libc::CSTOPB
            | libc::PARENB
            | libc::CSIZE
            | libc::CBAUD
            | libc::CIBAUD);
        // The kernel termios2 UAPI takes numeric speeds with BOTHER in each
        // direction. libc's cfset*speed ABI need not accept kernel encodings.
        term.c_cflag |=
            libc::CLOCAL | libc::CREAD | libc::CS8 | libc::BOTHER | (libc::BOTHER << libc::IBSHIFT);
        term.c_ispeed = baud;
        term.c_ospeed = baud;
        if unsafe { libc::ioctl(fd, libc::TCSETS2, &term) } < 0 {
            return Err(io::Error::last_os_error());
        }
        let actual = port.settings()?;
        if [actual.c_ispeed, actual.c_ospeed] != [baud, baud] {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!(
                    "serial baud {baud} rejected by endpoint (RX {}, TX {})",
                    actual.c_ispeed, actual.c_ospeed
                ),
            ));
        }
        if unsafe { libc::tcflush(fd, libc::TCIFLUSH) } < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(port)
    }

    fn settings(&self) -> io::Result<libc::termios2> {
        let mut term = MaybeUninit::<libc::termios2>::uninit();
        if unsafe { libc::ioctl(self.0.as_raw_fd(), libc::TCGETS2, term.as_mut_ptr()) } < 0 {
            return Err(io::Error::last_os_error());
        }
        // TCGETS2 initialized the Linux kernel termios2 structure.
        Ok(unsafe { term.assume_init() })
    }

    pub fn device_number(&self) -> io::Result<u64> {
        Ok(self.0.metadata()?.rdev())
    }

    fn ready(
        fd: RawFd,
        events: i16,
        deadline: Instant,
        interrupt: Option<&SerialInterrupt>,
    ) -> io::Result<()> {
        let mut fds = [
            libc::pollfd {
                fd,
                events,
                revents: 0,
            },
            interrupt.map_or(
                libc::pollfd {
                    fd: -1,
                    events: 0,
                    revents: 0,
                },
                SerialInterrupt::descriptor,
            ),
            libc::pollfd {
                fd: -1,
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        let mut timer = None;
        loop {
            if Instant::now() >= deadline {
                return Err(io::ErrorKind::TimedOut.into());
            }
            let timeout = if timer.is_some() { -1 } else { 0 };
            // SAFETY: fds is a writable array of initialized descriptors.
            let n = unsafe { libc::poll(fds.as_mut_ptr(), fds.len() as _, timeout) };
            if n < 0 {
                let error = io::Error::last_os_error();
                if error.kind() == io::ErrorKind::Interrupted {
                    continue;
                }
                return Err(error);
            }
            SerialInterrupt::check_ready(fds[1].revents)?;
            if Instant::now() >= deadline {
                return Err(io::ErrorKind::TimedOut.into());
            }
            if fds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL) != 0 {
                return Err(io::Error::new(
                    io::ErrorKind::BrokenPipe,
                    "serial endpoint disconnected",
                ));
            }
            if fds[0].revents & events != 0 {
                return Ok(());
            }
            if fds[2].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL) != 0 {
                return Err(io::Error::other("serial deadline descriptor failed"));
            }
            let armed = deadline_timer(deadline)?.ok_or(io::ErrorKind::TimedOut)?;
            fds[2].fd = timer.insert(armed).as_raw_fd();
        }
    }

    pub fn wait_quiet_until(deadline: Instant) -> io::Result<()> {
        match Self::ready(-1, 0, deadline, None) {
            Err(error) if error.kind() == io::ErrorKind::TimedOut => Ok(()),
            result => result,
        }
    }

    pub fn write_all(&mut self, bytes: &[u8], deadline: Instant) -> io::Result<()> {
        self.write_counted(bytes, deadline)
            .map_err(|(_, error)| error)
    }

    pub fn write_counted(
        &mut self,
        bytes: &[u8],
        deadline: Instant,
    ) -> Result<(), (usize, io::Error)> {
        self.write_counted_with(bytes, deadline, None, |mut file, bytes, _| {
            file.write(bytes)
        })
    }

    pub fn write_interruptible(
        &mut self,
        bytes: &[u8],
        deadline: Instant,
        interrupt: &SerialInterrupt,
    ) -> Result<(), (usize, io::Error)> {
        self.write_counted_with(bytes, deadline, Some(interrupt), |mut file, bytes, _| {
            file.write(bytes)
        })
    }

    pub fn write_counted_with(
        &mut self,
        bytes: &[u8],
        deadline: Instant,
        interrupt: Option<&SerialInterrupt>,
        mut write: impl FnMut(&File, &[u8], bool) -> io::Result<usize>,
    ) -> Result<(), (usize, io::Error)> {
        let mut offset = 0;
        while offset < bytes.len() {
            Self::ready(self.0.as_raw_fd(), libc::POLLOUT, deadline, interrupt)
                .map_err(|e| (offset, e))?;
            if let Some(interrupt) = interrupt {
                interrupt.check().map_err(|e| (offset, e))?;
            }
            if Instant::now() >= deadline {
                return Err((offset, io::ErrorKind::TimedOut.into()));
            }
            match write(&self.0, &bytes[offset..], offset == 0) {
                Ok(0) => return Err((offset, io::ErrorKind::WriteZero.into())),
                Ok(n) => offset += n,
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::Interrupted | io::ErrorKind::WouldBlock
                    ) => {}
                Err(e) => return Err((offset, e)),
            }
        }
        Ok(())
    }

    pub fn try_read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self.0.read(buf) {
            Ok(0) => Err(io::ErrorKind::UnexpectedEof.into()),
            result => result,
        }
    }

    pub fn queued_input(&self) -> io::Result<usize> {
        Self::queued_input_on(&self.0)
    }

    pub fn queued_input_on(file: &File) -> io::Result<usize> {
        // A zero-time poll lets the tty line discipline make pending input
        // visible before measuring the readable queue.
        let mut descriptor = libc::pollfd {
            fd: file.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        if unsafe { libc::poll(&mut descriptor, 1, 0) } < 0 {
            return Err(io::Error::last_os_error());
        }
        let mut bytes: libc::c_int = 0;
        if unsafe { libc::ioctl(descriptor.fd, libc::FIONREAD, &mut bytes) } < 0 {
            return Err(io::Error::last_os_error());
        }
        if bytes == 0 && descriptor.revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL) != 0
        {
            return Err(io::Error::new(
                io::ErrorKind::BrokenPipe,
                "serial endpoint disconnected",
            ));
        }
        usize::try_from(bytes).map_err(io::Error::other)
    }

    pub fn read_some(&mut self, buf: &mut [u8], deadline: Instant) -> io::Result<usize> {
        self.read_until(buf, deadline, None)
    }

    pub fn read_interruptible(
        &mut self,
        buf: &mut [u8],
        deadline: Instant,
        interrupt: &SerialInterrupt,
    ) -> io::Result<usize> {
        self.read_until(buf, deadline, Some(interrupt))
    }

    fn read_until(
        &mut self,
        buf: &mut [u8],
        deadline: Instant,
        interrupt: Option<&SerialInterrupt>,
    ) -> io::Result<usize> {
        loop {
            Self::ready(self.0.as_raw_fd(), libc::POLLIN, deadline, interrupt)?;
            match self.try_read(buf) {
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::Interrupted | io::ErrorKind::WouldBlock
                    ) => {}
                result => return result,
            }
        }
    }
}

impl Drop for Serial {
    fn drop(&mut self) {
        // Release our exclusive flag while the cooperative lock is still held.
        unsafe {
            libc::ioctl(self.0.as_raw_fd(), libc::TIOCNXCL);
        }
    }
}
