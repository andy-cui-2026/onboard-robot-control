// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use super::*;
use std::ffi::CStr;
use std::fs::{self, File};
use std::io::{Read, Write};
use std::os::fd::{AsRawFd, FromRawFd};
use std::os::unix::fs::{MetadataExt, symlink};
use std::sync::mpsc;
use std::thread;

struct Fixture {
    root: PathBuf,
    backend: Gimbal,
    _slave: File,
}

impl Fixture {
    fn new() -> (Self, File) {
        Self::with_ack_wait(Duration::from_millis(25))
    }

    fn with_ack_wait(ack_wait: Duration) -> (Self, File) {
        Self::configured(ack_wait, NonZeroUsize::new(64).unwrap())
    }

    fn configured(ack_wait: Duration, receipt_capacity: NonZeroUsize) -> (Self, File) {
        let mut master = -1;
        let mut slave = -1;
        let mut name = [0 as libc::c_char; 128];
        // openpty creates two owned descriptors and writes a short /dev/pts/N path.
        assert_eq!(
            unsafe {
                libc::openpty(
                    &mut master,
                    &mut slave,
                    std::ptr::null_mut(),
                    std::ptr::null(),
                    std::ptr::null(),
                )
            },
            0
        );
        assert_eq!(
            unsafe { libc::ttyname_r(slave, name.as_mut_ptr(), name.len()) },
            0
        );
        let path = PathBuf::from(unsafe { CStr::from_ptr(name.as_ptr()) }.to_str().unwrap());
        let (master, slave) = unsafe { (File::from_raw_fd(master), File::from_raw_fd(slave)) };
        let root =
            std::env::temp_dir().join(format!("onboard-cdc-test-{}", new_generation().unwrap()));
        let class = root.join("tty/ttyACM0");
        let usb = root.join("usb-device");
        let interface = usb.join("cdc-interface");
        fs::create_dir_all(&class).unwrap();
        fs::create_dir_all(&interface).unwrap();
        symlink("/sys/bus/usb", usb.join("subsystem")).unwrap();
        fs::write(usb.join("uevent"), "DEVTYPE=usb_device\n").unwrap();
        symlink("/sys/bus/usb", interface.join("subsystem")).unwrap();
        fs::write(interface.join("uevent"), "DEVTYPE=usb_interface\n").unwrap();
        symlink("/sys/bus/usb/drivers/cdc_acm", interface.join("driver")).unwrap();
        symlink(interface, class.join("device")).unwrap();
        let num = slave.metadata().unwrap().rdev();
        fs::write(
            class.join("dev"),
            format!("{}:{}\n", libc::major(num), libc::minor(num)),
        )
        .unwrap();
        for (file, value) in [
            ("idVendor", "0483"),
            ("idProduct", "5740"),
            ("serial", "unit-a"),
        ] {
            fs::write(usb.join(file), value).unwrap();
        }
        let backend = Gimbal::new(GimbalConfig {
            endpoint: path,
            baud: 115200,
            usb: UsbIdentity {
                vid: 0x0483,
                pid: 0x5740,
                serial: "unit-a".into(),
            },
            firmware: "paired-rev".into(),
            watchdog_ms: 200,
            adoption_bound: Duration::from_millis(40),
            ack_wait,
            body: Some(BodyConfig {
                gimbal_to_base_wxyz: [1.0, 0.0, 0.0, 0.0],
                maximum_age_ms: 600,
                maximum_prediction_ms: 30,
                maximum_uncertainty_us: 25000,
                clock_refresh: Duration::from_millis(100),
                maximum_clock_drift_ppm: 12000,
            }),
            receipt_capacity,
        })
        .unwrap();
        (
            Self {
                root,
                backend,
                _slave: slave,
            },
            master,
        )
    }

    fn acquire(&mut self) -> io::Result<u64> {
        self.backend.acquire_at(
            &self.root.join("tty"),
            Instant::now() + Duration::from_secs(2),
        )
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.root);
    }
}

fn until(file: &mut File, delimiter: u8) -> Vec<u8> {
    let mut data = Vec::new();
    loop {
        let mut poll = libc::pollfd {
            fd: file.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        assert_eq!(
            unsafe { libc::poll(&mut poll, 1, 2000) },
            1,
            "timed out on simulated CDC device"
        );
        let mut byte = [0];
        file.read_exact(&mut byte).unwrap();
        data.push(byte[0]);
        assert!(data.len() <= 516);
        if byte[0] == delimiter {
            return data;
        }
    }
}

fn recv_frame(file: &mut File) -> Frame {
    let mut decoder = Decoder::default();
    until(file, 0)
        .into_iter()
        .find_map(|v| decoder.push(v))
        .unwrap()
}

fn send_hello(file: &mut File, firmware: &str) -> u64 {
    send_hello_caps(file, firmware, 127)
}

fn send_hello_caps(file: &mut File, firmware: &str, bits: u16) -> u64 {
    let line = String::from_utf8(until(file, b'\n')).unwrap();
    let fields: Vec<_> = line.split_whitespace().collect();
    assert_eq!(
        (fields[0], fields[1].len(), fields[2]),
        ("GIMBAL2", 16, "200")
    );
    let session = u64::from_str_radix(fields[1], 16).unwrap();
    let [lo, hi] = bits.to_le_bytes();
    let mut payload = vec![2, 0, lo, hi, 200, 0, 0, 0];
    payload.extend_from_slice(firmware.as_bytes());
    payload.resize(48, 0);
    let reply = Frame::encode(1, session, 1, &payload);
    file.write_all(&[4, 0]).unwrap();
    for part in reply.chunks(7) {
        file.write_all(part).unwrap();
    }
    session
}

fn respond_hello(file: &mut File, firmware: &str) -> u64 {
    let session = send_hello(file, firmware);
    status(file, session, 2, 0, [0; 4]);
    session
}

fn ack(file: &mut File, session: u64, seq: u32, request: u32, result: u8) {
    let mut payload = request.to_le_bytes().to_vec();
    payload.extend_from_slice(&[result, 0, 0, 0]);
    file.write_all(&Frame::encode(3, session, seq, &payload))
        .unwrap();
}

fn status_payload(request: u32, header: [u8; 4]) -> [u8; 268] {
    let mut payload = [0; 268];
    payload[..4].copy_from_slice(&header);
    payload[8..12].copy_from_slice(&request.to_le_bytes());
    payload[264..].copy_from_slice(&2.0f32.to_le_bytes());
    payload
}

fn status(file: &mut File, session: u64, seq: u32, request: u32, header: [u8; 4]) {
    file.write_all(&Frame::encode(
        6,
        session,
        seq,
        &status_payload(request, header),
    ))
    .unwrap();
}

#[test]
fn guarded_admission_keeps_denied_and_admitted_numbers_distinct() {
    struct CloseOnDrop<F: Fence>(F);

    impl<F: Fence> Drop for CloseOnDrop<F> {
        fn drop(&mut self) {
            self.0.close().unwrap();
        }
    }

    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        respond_hello(&mut master, "paired-rev");
        master
    });
    let generation = fixture.acquire().unwrap();
    let master = device.join().unwrap();
    let backend = &mut fixture.backend;
    let tx = Transaction {
        generation,
        request: 17,
    };
    let expired = Transaction { request: 18, ..tx };
    let denied = Transaction { request: 19, ..tx };
    let deadline = Instant::now() + Duration::from_secs(2);
    let rejected = backend.submit_guarded(denied, Command::Home, deadline, || {
        Err::<(), _>(io::ErrorKind::PermissionDenied.into())
    });
    assert_eq!(
        rejected.unwrap_err().kind(),
        io::ErrorKind::PermissionDenied
    );
    assert!(backend.query(denied).is_none());

    // The motion send window closes before the caller's absolute deadline.
    let short_deadline = Instant::now() + Duration::from_millis(280);
    let result = backend.submit_guarded(expired, Command::Home, short_deadline, || {
        thread::sleep(Duration::from_millis(50));
        Ok(())
    });
    assert_eq!(result.unwrap_err().kind(), io::ErrorKind::TimedOut);
    assert!(backend.query(expired).is_none());

    let fence = backend.fence(generation).unwrap();
    let receipt = backend
        .submit_guarded(tx, Command::Home, deadline, || {
            Ok(CloseOnDrop(fence.clone()))
        })
        .unwrap();
    assert_eq!(
        (receipt.transmission, receipt.adoption),
        (Transmission::NotSent, Adoption::NotAdopted)
    );
    assert_eq!(backend.query(tx), Some(&receipt));
    assert_eq!(
        backend
            .submit_guarded::<()>(tx, Command::Home, deadline, || panic!(
                "retry re-entered admission"
            ))
            .unwrap(),
        receipt
    );
    assert_eq!(
        backend
            .submit_guarded::<()>(denied, Command::Home, deadline, || panic!(
                "closed generation re-entered admission"
            ))
            .unwrap_err()
            .kind(),
        io::ErrorKind::PermissionDenied
    );
    assert!(backend.query(denied).is_none());
    let mut wire = libc::pollfd {
        fd: master.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    assert_eq!(unsafe { libc::poll(&mut wire, 1, 0) }, 0);
}

#[test]
fn fence_interrupts_ack_wait_and_owner_confirms_stop_on_original_session() {
    let (mut fixture, mut master) = Fixture::with_ack_wait(Duration::from_millis(450));
    let (seen, wait) = mpsc::channel();
    let (timing, closed) = mpsc::channel();
    let device = thread::spawn(move || {
        let session = respond_hello(&mut master, "paired-rev");
        let home = recv_frame(&mut master);
        assert_eq!((home.session, home.kind, home.payload[0]), (session, 2, 14));
        seen.send(()).unwrap();
        let stop = recv_frame(&mut master);
        let stop_received = Instant::now();
        assert_eq!((stop.session, stop.kind, stop.payload[0]), (session, 2, 1));
        assert!(stop.seq > home.seq);
        ack(&mut master, session, 3, stop.seq, 1);
        status(&mut master, session, 4, stop.seq, [0; 4]);
        (master, stop_received, home.seq, stop.seq)
    });
    let generation = fixture.acquire().unwrap();
    let fence = fixture.backend.fence(generation).unwrap();
    let withdrawing = thread::spawn(move || {
        wait.recv_timeout(Duration::from_secs(2)).unwrap();
        // Give the owner time to enter its unanswered serial poll.
        thread::sleep(Duration::from_millis(12));
        let requested = Instant::now();
        fence.close().unwrap();
        timing.send(requested).unwrap();
    });

    let tx = Transaction {
        generation,
        request: 31,
    };
    let deadline = Instant::now() + Duration::from_secs(2);
    let original = fixture
        .backend
        .submit_guarded(tx, Command::Home, deadline, || Ok(()))
        .unwrap();
    let returned = Instant::now();
    let requested = closed.recv_timeout(Duration::from_secs(2)).unwrap();
    let stop_by = requested + Duration::from_millis(100);
    assert_eq!(
        (original.transmission, original.adoption),
        (Transmission::Sent, Adoption::Unknown)
    );
    fixture.backend.revoke(generation, stop_by).unwrap();
    let confirmed = Instant::now();
    assert!(confirmed < stop_by);
    assert_eq!(fixture.backend.query(tx), Some(&original));
    assert_eq!(
        fixture.backend.submit(tx, Command::Home, deadline).unwrap(),
        original
    );
    withdrawing.join().unwrap();
    let (master, stop_received, home, stop) = device.join().unwrap();
    let mut wire = libc::pollfd {
        fd: master.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    assert_eq!(unsafe { libc::poll(&mut wire, 1, 0) }, 0);
    eprintln!(
        "HOME seq={home} Sent/Unknown, fence to receipt={:?}, STOP seq={stop} to wire={:?}, ACK+layout-2 confirmation={:?}, retry TX=0",
        returned.duration_since(requested),
        stop_received.duration_since(requested),
        confirmed.duration_since(requested)
    );
}

#[test]
fn fence_wakes_feedback_and_stays_with_its_generation() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        let failed = send_hello(&mut master, "wrong-rev");
        let first = respond_hello(&mut master, "paired-rev");
        assert_ne!(failed, first);
        let stop = recv_frame(&mut master);
        assert_eq!((stop.session, stop.kind, stop.payload[0]), (first, 2, 1));
        ack(&mut master, first, 3, stop.seq, 5);
        status(&mut master, first, 4, stop.seq, [0; 4]);
        let second = respond_hello(&mut master, "paired-rev");
        assert_ne!(first, second);
        let home = recv_frame(&mut master);
        assert_eq!((home.session, home.kind, home.payload[0]), (second, 2, 14));
        ack(&mut master, second, 3, home.seq, 1);
        master
    });

    assert!(fixture.acquire().is_err());
    assert!(fixture.backend.capabilities().is_none());
    assert!(fixture.backend.fence(1).is_err());
    let first = fixture.acquire().unwrap();
    let old_fence = fixture.backend.fence(first).unwrap();
    let fence = old_fence.clone();
    let closer = thread::spawn(move || {
        thread::sleep(Duration::from_millis(12));
        let start = Instant::now();
        fence.close().unwrap();
        start
    });
    let read_deadline = Instant::now() + Duration::from_secs(1);
    assert_eq!(
        fixture.backend.read(read_deadline).unwrap_err().kind(),
        io::ErrorKind::Interrupted
    );
    assert!(closer.join().unwrap().elapsed() < Duration::from_millis(150));
    fixture.backend.revoke(first, read_deadline).unwrap();
    let second = fixture.acquire().unwrap();
    assert!(fixture.backend.fence(first).is_err());
    old_fence.close().unwrap();
    let tx = Transaction {
        generation: second,
        request: 1,
    };
    let end = Instant::now() + Duration::from_secs(1);
    assert_eq!(
        fixture
            .backend
            .submit_guarded(tx, Command::Home, end, || Ok(()))
            .unwrap()
            .adoption,
        Adoption::Adopted
    );
    device.join().unwrap();
}

#[test]
fn rejects_ambiguous_identity_before_touching_tty() {
    let (mut fixture, master) = Fixture::new();
    let dir = fixture.root.join("tty");
    symlink(dir.join("ttyACM0"), dir.join("ttyACM1")).unwrap();
    assert!(
        fixture
            .acquire()
            .unwrap_err()
            .to_string()
            .contains("ambiguous")
    );
    let mut poll = libc::pollfd {
        fd: master.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    assert_eq!(unsafe { libc::poll(&mut poll, 1, 0) }, 0);
}

#[test]
fn rejects_incomplete_usb_parent_before_touching_tty() {
    let (mut fixture, master) = Fixture::new();
    let parent = fixture.root.join("usb-device");
    fs::remove_file(parent.join("subsystem")).unwrap();
    let error = fixture.acquire().unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::NotFound);
    assert!(error.to_string().contains("usb-device/subsystem"));
    let mut poll = libc::pollfd {
        fd: master.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    assert_eq!(unsafe { libc::poll(&mut poll, 1, 0) }, 0);
}

#[test]
fn rejects_unpaired_firmware_without_sending_commands() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        respond_hello(&mut master, "wrong-rev");
        master
    });
    assert!(fixture.acquire().is_err());
    assert!(fixture.backend.capabilities().is_none());
    let master = device.join().unwrap();
    let mut poll = libc::pollfd {
        fd: master.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    assert_eq!(unsafe { libc::poll(&mut poll, 1, 0) }, 0);
}

#[test]
fn binds_acks_to_original_session_and_request_across_reconnect() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        let first = respond_hello(&mut master, "paired-rev");
        let command = recv_frame(&mut master);
        assert_eq!(command.payload[0], 14);
        ack(&mut master, first.wrapping_add(1), 50, command.seq, 2);
        ack(&mut master, first, 3, command.seq + 1, 2);
        ack(&mut master, first, 4, command.seq, 1);
        // Keep the lease alive while waiting for status.
        let pulse = recv_frame(&mut master);
        assert_eq!(pulse.kind, 5);
        status(&mut master, first, 5, command.seq, [6, 3, 3, 0]);
        let stop = loop {
            let frame = recv_frame(&mut master);
            if frame.kind == 2 {
                break frame;
            }
            assert_eq!(frame.kind, 5);
        };
        assert_eq!(stop.payload[0], 1);
        ack(&mut master, first, 6, stop.seq, 1);
        status(&mut master, first, 7, stop.seq, [0; 4]);

        let second = respond_hello(&mut master, "paired-rev");
        assert_ne!(first, second);
        let command = recv_frame(&mut master);
        assert_eq!(command.payload[0], 13);
        ack(&mut master, first, 99, command.seq, 1);
        ack(&mut master, second, 3, command.seq, 7);
        let stop = recv_frame(&mut master);
        ack(&mut master, second, 4, stop.seq, 1);
        status(&mut master, second, 5, stop.seq, [0; 4]);
        master
    });
    let first = fixture.acquire().unwrap();
    let target = Instant::now() + Duration::from_secs(2);
    let tx = Transaction {
        generation: first,
        request: 11,
    };
    let original = fixture.backend.submit(tx, Command::Home, target).unwrap();
    assert_eq!(original.adoption, Adoption::Adopted);
    assert_eq!(
        fixture.backend.submit(tx, Command::Home, target).unwrap(),
        original
    );
    assert!(fixture.backend.submit(tx, Command::Stop, target).is_err());
    let sample = fixture.backend.read(target).unwrap();
    assert_eq!(sample.generation, first);
    assert!(sample.attitude.is_none());
    fixture.backend.revoke(first, target).unwrap();
    assert!(
        fixture
            .backend
            .submit(
                Transaction {
                    generation: first,
                    request: 12
                },
                Command::Stop,
                target
            )
            .is_err()
    );
    let second = fixture.acquire().unwrap();
    let missing = fixture
        .backend
        .submit(
            Transaction {
                generation: second,
                request: 11,
            },
            Command::Relative {
                yaw: 2.0,
                pitch: 3.0,
            },
            target,
        )
        .unwrap();
    assert_eq!(missing.adoption, Adoption::NotAdopted);
    fixture.backend.revoke(second, target).unwrap();
    assert_eq!(fixture.backend.query(tx), Some(&original));
    device.join().unwrap();
}

#[test]
fn reads_typed_attitude_only_from_valid_layout_two_feedback() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        respond_hello(&mut master, "paired-rev");
        master
    });
    let generation = fixture.acquire().unwrap();
    let mut master = device.join().unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    let mut valid = status_payload(17, [6, 3, 3, 0]);
    for (offset, value) in [220, 224, 228, 236]
        .into_iter()
        .zip([12.5f32, -3.25, 0.5, 1.0])
    {
        valid[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
    }

    let mut wrong_layout = valid;
    wrong_layout[264..].copy_from_slice(&1.0f32.to_le_bytes());
    let mut wrong_header = valid;
    wrong_header[1] = 4;
    for (seq, payload) in (3..).zip([&wrong_layout[..], &wrong_header[..], &valid[..267]]) {
        master
            .write_all(&Frame::encode(6, generation, seq, payload))
            .unwrap();
        assert_eq!(
            fixture.backend.read(deadline).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
    }

    let attitude = GimbalAttitude {
        yaw_deg: 12.5,
        pitch_deg: -3.25,
        pitch_reference: PitchReference::CalibrationAlignment,
        yaw_rate_deg_per_s: 0.5,
    };
    let cases = [
        (232, f32::NAN, Some(attitude)),
        (236, 0.0, None),
        (236, 2.0, None),
        (220, f32::NAN, None),
        (224, f32::INFINITY, None),
        (228, f32::NEG_INFINITY, None),
    ];
    for (seq, (offset, value, expected)) in (6..).zip(cases) {
        let mut payload = valid;
        payload[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        master
            .write_all(&Frame::encode(6, generation, seq, &payload))
            .unwrap();
        let sample = fixture.backend.read(deadline).unwrap();
        assert_eq!(
            (
                sample.generation,
                sample.frame_sequence,
                sample.last_request_sequence
            ),
            (generation, seq, 17)
        );
        assert_eq!(sample.attitude, expected);
    }
}

#[test]
fn late_ack_during_revocation_updates_only_the_original_receipt() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let command = recv_frame(&mut master);
        let stop = recv_frame(&mut master);
        assert_eq!(stop.payload[0], 1);
        ack(&mut master, id, 3, command.seq, 1);
        ack(&mut master, id, 4, stop.seq, 1);
        status(&mut master, id, 5, stop.seq, [0; 4]);
        master
    });
    let id = fixture.acquire().unwrap();
    let tx = Transaction {
        generation: id,
        request: 91,
    };
    let deadline = Instant::now() + Duration::from_secs(2);
    let sent = fixture.backend.submit(tx, Command::Stop, deadline).unwrap();
    assert_eq!(
        (sent.transmission, sent.adoption),
        (Transmission::Sent, Adoption::Unknown)
    );
    assert_eq!(
        fixture.backend.submit(tx, Command::Stop, deadline).unwrap(),
        sent
    );
    fixture.backend.revoke(id, deadline).unwrap();
    let settled = fixture.backend.query(tx).unwrap();
    assert_eq!(settled.adoption, Adoption::Adopted);
    device.join().unwrap();
}

#[test]
fn lost_transport_clears_writer_and_preserves_unknown_adoption() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        respond_hello(&mut master, "paired-rev");
        let packet = recv_frame(&mut master);
        assert_eq!(packet.payload[0], 12);
        // Close the master without an acknowledgement.
    });
    let id = fixture.acquire().unwrap();
    let tx = Transaction {
        generation: id,
        request: 8,
    };
    let deadline = Instant::now() + Duration::from_secs(2);
    let receipt = fixture
        .backend
        .submit(tx, Command::Calibrate, deadline)
        .unwrap();
    device.join().unwrap();
    assert_eq!(receipt.adoption, Adoption::Unknown);
    assert_eq!(receipt.transmission, Transmission::Sent);
    assert!(fixture.backend.read(deadline).is_err());
    assert!(fixture.backend.capabilities().is_none());
    assert_eq!(
        fixture
            .backend
            .submit(tx, Command::Calibrate, deadline)
            .unwrap(),
        receipt
    );
    assert!(
        fixture
            .backend
            .submit(
                Transaction {
                    generation: id,
                    request: 9
                },
                Command::Home,
                deadline
            )
            .is_err()
    );
}

#[test]
fn hello_without_stopped_layout_two_status_does_not_grant_a_writer() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        let generation = send_hello(&mut master, "paired-rev");
        status(&mut master, generation, 2, 0, [6, 3, 3, 0]);
        status(&mut master, generation, 3, 7, [0; 4]);
        master
    });
    let class = fixture.root.join("tty");
    let error = fixture
        .backend
        .acquire_at(&class, Instant::now() + Duration::from_millis(100))
        .unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::TimedOut);
    assert!(fixture.backend.capabilities().is_none());
    device.join().unwrap();
}

#[test]
fn revoke_keeps_admission_closed_until_the_matching_idle_status() {
    let (mut fixture, mut master) = Fixture::new();
    let (release, wait) = std::sync::mpsc::sync_channel(0);
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let stop = recv_frame(&mut master);
        assert_eq!(stop.payload[0], 1);
        ack(&mut master, id, 3, stop.seq, 1);
        status(&mut master, id, 4, stop.seq - 1, [0; 4]);
        for (seq, header) in [
            (5, [6, 0, 0, 0]),
            (6, [0, 1, 0, 0]),
            (7, [0, 0, 1, 0]),
            (8, [0, 0, 0, 1]),
        ] {
            status(&mut master, id, seq, stop.seq, header);
        }
        wait.recv_timeout(Duration::from_secs(2)).unwrap();
        status(&mut master, id, 9, stop.seq, [0; 4]);
        master
    });
    let id = fixture.acquire().unwrap();
    let first = fixture
        .backend
        .revoke(id, Instant::now() + Duration::from_millis(100));
    assert_eq!(first.unwrap_err().kind(), io::ErrorKind::TimedOut);
    let end = Instant::now() + Duration::from_secs(1);
    assert!(fixture.acquire().is_err());
    assert!(
        fixture
            .backend
            .submit(
                Transaction {
                    generation: id,
                    request: 1
                },
                Command::Home,
                end
            )
            .is_err()
    );
    release.send(()).unwrap();
    fixture.backend.revoke(id, end).unwrap();
    let master = device.join().unwrap();
    let mut poll = libc::pollfd {
        fd: master.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    assert_eq!(
        unsafe { libc::poll(&mut poll, 1, 0) },
        0,
        "cleanup retransmitted an acknowledged STOP"
    );
}

#[test]
fn unresolved_motion_blocks_a_new_motion_and_allows_stop() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let motion = recv_frame(&mut master);
        assert_eq!(motion.payload[0], 14);
        let stop = recv_frame(&mut master);
        assert_eq!(stop.payload[0], 1);
        ack(&mut master, id, 3, stop.seq, 1);
        let close = recv_frame(&mut master);
        ack(&mut master, id, 4, close.seq, 1);
        status(&mut master, id, 5, close.seq, [0; 4]);
        master
    });
    let id = fixture.acquire().unwrap();
    let tx = |request| Transaction {
        generation: id,
        request,
    };
    // 200 ms watchdog plus the 40 ms paired transport allowance cannot fit.
    assert_eq!(
        fixture
            .backend
            .submit(
                tx(8),
                Command::Calibrate,
                Instant::now() + Duration::from_millis(220)
            )
            .unwrap_err()
            .kind(),
        io::ErrorKind::TimedOut
    );
    let end = Instant::now() + Duration::from_secs(2);
    let motion = fixture.backend.submit(tx(1), Command::Home, end).unwrap();
    assert_eq!(motion.adoption, Adoption::Unknown);
    assert_eq!(
        fixture.backend.submit(tx(1), Command::Home, end).unwrap(),
        motion
    );
    assert_eq!(
        fixture
            .backend
            .submit(tx(2), Command::Calibrate, end)
            .unwrap_err()
            .kind(),
        io::ErrorKind::WouldBlock
    );
    assert_eq!(
        fixture
            .backend
            .submit(tx(3), Command::Stop, end)
            .unwrap()
            .adoption,
        Adoption::Adopted
    );
    fixture.backend.revoke(id, end).unwrap();
    assert_eq!(fixture.backend.query(tx(1)), Some(&motion));
    device.join().unwrap();
}

#[test]
fn congested_cdc_write_reports_zero_transmitted_bytes() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        respond_hello(&mut master, "paired-rev");
        master
    });
    let id = fixture.acquire().unwrap();
    let _master = device.join().unwrap();
    // Pause the PTY's output at the line discipline. Unlike filling a queue,
    // this cannot race the kernel moving bytes into the master's input buffer.
    assert_eq!(
        unsafe { libc::tcflow(fixture._slave.as_raw_fd(), libc::TCOOFF) },
        0
    );
    let tx = Transaction {
        generation: id,
        request: 1,
    };
    let end = Instant::now() + Duration::from_millis(100);
    let receipt = fixture.backend.submit(tx, Command::Stop, end).unwrap();
    assert_eq!(
        (receipt.transmission, receipt.adoption),
        (Transmission::NotSent, Adoption::NotAdopted)
    );
    assert_eq!(
        fixture.backend.submit(tx, Command::Stop, end).unwrap(),
        receipt
    );
}

#[test]
fn fence_wakes_congested_cdc_write_without_losing_the_session() {
    let (mut fixture, mut master) = Fixture::new();
    let (entered, wait) = mpsc::channel();
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let stop = recv_frame(&mut master);
        assert_eq!((stop.session, stop.kind, stop.payload[0]), (id, 2, 1));
        assert_eq!(
            stop.seq, 2,
            "the first admitted request must stay off the wire"
        );
        ack(&mut master, id, 3, stop.seq, 1);
        status(&mut master, id, 4, stop.seq, [0; 4]);
        master
    });
    let generation = fixture.acquire().unwrap();
    let fence = fixture.backend.fence(generation).unwrap();
    let fd = fixture._slave.as_raw_fd();
    assert_eq!(unsafe { libc::tcflow(fd, libc::TCOOFF) }, 0);
    let close = thread::spawn(move || {
        wait.recv_timeout(Duration::from_secs(2)).unwrap();
        thread::sleep(Duration::from_millis(12));
        let at = Instant::now();
        fence.close().unwrap();
        at
    });
    let tx = Transaction {
        generation,
        request: 41,
    };
    let deadline = Instant::now() + Duration::from_secs(2);
    let receipt = fixture
        .backend
        .submit_guarded(tx, Command::Home, deadline, || {
            entered.send(()).unwrap();
            Ok(())
        })
        .unwrap();
    let elapsed = close.join().unwrap().elapsed();
    assert!(elapsed < Duration::from_millis(150), "{elapsed:?}");
    assert_eq!(
        (receipt.transmission, receipt.adoption),
        (Transmission::NotSent, Adoption::NotAdopted)
    );
    assert!(receipt.evidence.contains("interrupted by revocation"));
    assert_eq!(unsafe { libc::tcflow(fd, libc::TCOON) }, 0);
    fixture
        .backend
        .revoke(generation, Instant::now() + Duration::from_millis(200))
        .unwrap();
    assert_eq!(fixture.backend.query(tx), Some(&receipt));
    device.join().unwrap();
}

#[test]
fn due_heartbeat_precedes_cached_feedback_and_renews_the_window() {
    let (mut fixture, mut master) = Fixture::new();
    let timing = fixture.backend.service_timing();
    assert_eq!(timing.service_window, Duration::from_millis(25));
    assert_eq!(timing.motion_start_margin, Duration::from_millis(240));
    assert_eq!(timing.renewal, None);
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let motion = recv_frame(&mut master);
        status(&mut master, id, 3, motion.seq, [6, 3, 3, 0]);
        ack(&mut master, id, 4, motion.seq, 1);
        let heartbeat = recv_frame(&mut master);
        assert_eq!((heartbeat.kind, heartbeat.session), (5, id));
        let stop = recv_frame(&mut master);
        assert_eq!(stop.kind, 2);
        ack(&mut master, id, 5, stop.seq, 1);
        status(&mut master, id, 6, stop.seq, [0; 4]);
        master
    });
    let generation = fixture.acquire().unwrap();
    let receipt = fixture
        .backend
        .submit(
            Transaction {
                generation,
                request: 1,
            },
            Command::Home,
            Instant::now() + Duration::from_millis(800),
        )
        .unwrap();
    assert_eq!(receipt.adoption, Adoption::Adopted);
    let first = fixture.backend.service_timing().renewal.unwrap();
    assert_eq!(first.send_before - first.due, Duration::from_millis(135));
    thread::sleep(first.due.saturating_duration_since(Instant::now()));
    let cached = fixture.backend.read(first.send_before).unwrap();
    assert_eq!(cached.frame_sequence, 3);
    assert!(fixture.backend.service_timing().renewal.unwrap().due > first.due);
    fixture
        .backend
        .revoke(generation, Instant::now() + Duration::from_secs(1))
        .unwrap();
    device.join().unwrap();
}

#[test]
fn long_motion_ack_wait_leaves_service_time_and_preserves_the_original() {
    let (mut fixture, mut master) = Fixture::with_ack_wait(Duration::from_millis(500));
    let (allow_ack, release) = mpsc::sync_channel(0);
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let motion = recv_frame(&mut master);
        status(&mut master, id, 3, motion.seq, [6, 3, 3, 0]);
        release.recv_timeout(Duration::from_secs(2)).unwrap();
        ack(&mut master, id, 4, motion.seq, 1);
        assert_eq!(recv_frame(&mut master).kind, 5);
        status(&mut master, id, 5, motion.seq, [6, 3, 3, 0]);
        let stop = recv_frame(&mut master);
        assert_eq!(stop.kind, 2);
        ack(&mut master, id, 6, stop.seq, 1);
        status(&mut master, id, 7, stop.seq, [0; 4]);
        master
    });
    let generation = fixture.acquire().unwrap();
    let tx = Transaction {
        generation,
        request: 1,
    };
    let deadline = Instant::now() + Duration::from_millis(360);
    let first_send_before = deadline - fixture.backend.service_timing().motion_start_margin;
    let receipt = fixture.backend.submit(tx, Command::Home, deadline).unwrap();
    assert_eq!(
        (receipt.transmission, receipt.adoption),
        (Transmission::Sent, Adoption::Unknown)
    );
    assert!(Instant::now() < first_send_before);
    assert_eq!(fixture.backend.service_timing().renewal, None);
    allow_ack.send(()).unwrap();
    fixture.backend.read(first_send_before).unwrap();
    let updated = fixture.backend.submit(tx, Command::Home, deadline).unwrap();
    assert_eq!(updated.adoption, Adoption::Adopted);
    fixture
        .backend
        .revoke(generation, Instant::now() + Duration::from_secs(1))
        .unwrap();
    device.join().unwrap();
}

#[test]
fn full_motion_capacity_preserves_explicit_stop_and_protection() {
    let (mut fixture, mut master) =
        Fixture::configured(Duration::from_millis(25), NonZeroUsize::new(2).unwrap());
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let motion = recv_frame(&mut master);
        assert_ne!(motion.payload[0], 1);
        ack(&mut master, id, 3, motion.seq, 1);
        let explicit_stop = recv_frame(&mut master);
        assert_eq!(explicit_stop.payload[0], 1);
        ack(&mut master, id, 4, explicit_stop.seq, 1);
        let protected_stop = recv_frame(&mut master);
        assert_eq!(protected_stop.payload[0], 1);
        ack(&mut master, id, 5, protected_stop.seq, 1);
        status(&mut master, id, 6, protected_stop.seq, [0; 4]);
        let next = respond_hello(&mut master, "paired-rev");
        assert_ne!(next, id);
        let cleanup = recv_frame(&mut master);
        assert_eq!(cleanup.payload[0], 1);
        ack(&mut master, next, 3, cleanup.seq, 1);
        status(&mut master, next, 4, cleanup.seq, [0; 4]);
        master
    });
    let generation = fixture.acquire().unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    let motion = Transaction {
        generation,
        request: 1,
    };
    let rejected = Transaction {
        generation,
        request: 2,
    };
    let stop = Transaction {
        generation,
        request: 3,
    };
    let receipt = fixture
        .backend
        .submit(motion, Command::Home, deadline)
        .unwrap();
    assert_eq!(receipt.adoption, Adoption::Adopted);
    let error = fixture
        .backend
        .submit_guarded(rejected, Command::Home, deadline, || -> io::Result<()> {
            panic!("full motion capacity must reject before the caller's admission")
        })
        .unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::StorageFull);
    assert!(fixture.backend.query(rejected).is_none());
    let stopped = fixture
        .backend
        .submit(stop, Command::Stop, deadline)
        .unwrap();
    assert_eq!(stopped.adoption, Adoption::Adopted);
    assert_eq!(
        fixture
            .backend
            .submit(stop, Command::Stop, deadline)
            .unwrap(),
        stopped
    );
    assert_eq!(
        fixture
            .backend
            .submit(rejected, Command::Stop, deadline)
            .unwrap_err()
            .kind(),
        io::ErrorKind::StorageFull
    );
    fixture.backend.revoke(generation, deadline).unwrap();
    let successor = fixture.acquire().unwrap();
    assert_eq!(fixture.backend.query(motion), Some(&receipt));
    assert_eq!(fixture.backend.query(stop), Some(&stopped));
    assert_eq!(
        fixture
            .backend
            .submit(stop, Command::Stop, deadline)
            .unwrap(),
        stopped
    );
    fixture.backend.revoke(successor, deadline).unwrap();
    let master = device.join().unwrap();
    let mut probe = libc::pollfd {
        fd: master.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    assert_eq!(unsafe { libc::poll(&mut probe, 1, 0) }, 0);
}

#[test]
fn failed_reserved_stop_withdraws_renewal_and_keeps_protection_available() {
    let (mut fixture, mut master) =
        Fixture::configured(Duration::from_millis(25), NonZeroUsize::new(2).unwrap());
    let (release, wait) = mpsc::sync_channel(0);
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let motion = recv_frame(&mut master);
        ack(&mut master, id, 3, motion.seq, 1);
        wait.recv_timeout(Duration::from_secs(2)).unwrap();
        status(&mut master, id, 4, motion.seq, [6, 3, 3, 0]);
        let cleanup = recv_frame(&mut master);
        assert_eq!((cleanup.kind, cleanup.payload[0]), (2, 1));
        assert_eq!(cleanup.seq, motion.seq + 2);
        ack(&mut master, id, 5, cleanup.seq, 1);
        status(&mut master, id, 6, cleanup.seq, [0; 4]);
        master
    });
    let generation = fixture.acquire().unwrap();
    let motion = Transaction {
        generation,
        request: 1,
    };
    let stop = Transaction {
        generation,
        request: 2,
    };
    let receipt = fixture
        .backend
        .submit(
            motion,
            Command::Home,
            Instant::now() + Duration::from_secs(2),
        )
        .unwrap();
    assert_eq!(receipt.adoption, Adoption::Adopted);
    assert!(fixture.backend.service_timing().renewal.is_some());
    let fd = fixture._slave.as_raw_fd();
    assert_eq!(unsafe { libc::tcflow(fd, libc::TCOOFF) }, 0);
    let stop_deadline = Instant::now() + Duration::from_millis(100);
    let failed = fixture
        .backend
        .submit(stop, Command::Stop, stop_deadline)
        .unwrap();
    assert_eq!(unsafe { libc::tcflow(fd, libc::TCOON) }, 0);
    assert_eq!(
        (failed.transmission, failed.adoption),
        (Transmission::NotSent, Adoption::NotAdopted)
    );
    assert_eq!(fixture.backend.service_timing().renewal, None);
    assert_eq!(
        fixture
            .backend
            .submit(stop, Command::Stop, stop_deadline)
            .unwrap(),
        failed
    );
    let deadline = Instant::now() + Duration::from_secs(1);
    assert_eq!(
        fixture
            .backend
            .submit(
                Transaction {
                    generation,
                    request: 3
                },
                Command::Stop,
                deadline
            )
            .unwrap_err()
            .kind(),
        io::ErrorKind::StorageFull
    );
    release.send(()).unwrap();
    assert_ne!(fixture.backend.read(deadline).unwrap().state, 0);
    fixture.backend.revoke(generation, deadline).unwrap();
    assert_eq!(fixture.backend.query(stop), Some(&failed));
    device.join().unwrap();
}

#[test]
fn no_heartbeat_is_sent_inside_the_final_delivery_margin() {
    let (mut fixture, mut master) = Fixture::new();
    let (release, wait) = std::sync::mpsc::sync_channel(0);
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let motion = recv_frame(&mut master);
        ack(&mut master, id, 3, motion.seq, 1);
        wait.recv_timeout(Duration::from_secs(2)).unwrap();
        status(&mut master, id, 4, motion.seq, [6, 3, 3, 0]);
        let stop = recv_frame(&mut master);
        assert_eq!(
            stop.kind, 2,
            "heartbeat renewed motion inside its delivery margin"
        );
        ack(&mut master, id, 5, stop.seq, 1);
        status(&mut master, id, 6, stop.seq, [0; 4]);
        master
    });
    let id = fixture.acquire().unwrap();
    let start = Instant::now();
    let expiry = start + Duration::from_millis(300);
    let receipt = fixture
        .backend
        .submit(
            Transaction {
                generation: id,
                request: 1,
            },
            Command::Home,
            expiry,
        )
        .unwrap();
    assert_eq!(receipt.adoption, Adoption::Adopted);
    // Last host transmission is bounded at t+60 ms (200 ms watchdog and
    // 40 ms transport), even though the nominal watchdog-only cutoff is t+100.
    thread::sleep((start + Duration::from_millis(70)).saturating_duration_since(Instant::now()));
    release.send(()).unwrap();
    let end = Instant::now() + Duration::from_secs(1);
    fixture.backend.read(end).unwrap();
    fixture.backend.revoke(id, end).unwrap();
    device.join().unwrap();
}

#[test]
fn zero_ack_wait_is_rejected_before_touching_the_tty() {
    let config = GimbalConfig {
        endpoint: PathBuf::from("/no-gimbal-endpoint"),
        body: None,
        baud: 115200,
        usb: UsbIdentity {
            vid: 0x0483,
            pid: 0x5740,
            serial: "unit-a".into(),
        },
        firmware: "paired-rev".into(),
        watchdog_ms: 200,
        adoption_bound: Duration::from_millis(40),
        ack_wait: Duration::ZERO,
        receipt_capacity: NonZeroUsize::new(2).unwrap(),
    };
    assert!(
        Gimbal::new(config)
            .err()
            .unwrap()
            .to_string()
            .contains("ack_wait")
    );
}

#[test]
fn configured_ack_wait_controls_collection_without_losing_the_original_ack() {
    for (ack_wait, expected) in [(10, Adoption::Unknown), (120, Adoption::Adopted)] {
        let (mut fixture, mut master) = Fixture::with_ack_wait(Duration::from_millis(ack_wait));
        let device = thread::spawn(move || {
            let id = respond_hello(&mut master, "paired-rev");
            let stop = recv_frame(&mut master);
            assert_eq!(stop.payload[0], 1);
            thread::sleep(Duration::from_millis(35));
            ack(&mut master, id, 3, stop.seq, 1);
            master
        });
        let tx = Transaction {
            generation: fixture.acquire().unwrap(),
            request: 1,
        };
        let deadline = Instant::now() + Duration::from_millis(400);
        let receipt = fixture.backend.submit(tx, Command::Stop, deadline).unwrap();
        assert_eq!(
            (receipt.transmission, receipt.adoption),
            (Transmission::Sent, expected)
        );
        let master = device.join().unwrap();
        let settled = fixture.backend.submit(tx, Command::Stop, deadline).unwrap();
        assert_eq!(settled.adoption, Adoption::Adopted);
        assert_eq!(fixture.backend.query(tx), Some(&settled));
        let mut probe = libc::pollfd {
            fd: master.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        assert_eq!(unsafe { libc::poll(&mut probe, 1, 0) }, 0);
    }
}

#[test]
fn late_stop_ack_is_available_to_query_and_retry_without_telemetry_or_retransmission() {
    use std::sync::mpsc::sync_channel;

    for query_first in [true, false] {
        let (mut fixture, mut master) = Fixture::new();
        let (release, after_submit) = sync_channel(0);
        let (sent, reply_ready) = sync_channel(0);
        let device = thread::spawn(move || {
            let id = respond_hello(&mut master, "paired-rev");
            let stop = recv_frame(&mut master);
            assert_eq!(stop.payload[0], 1);
            after_submit.recv_timeout(Duration::from_secs(2)).unwrap();
            ack(&mut master, id, 3, stop.seq, 1);
            sent.send(()).unwrap();
            master
        });
        let tx = Transaction {
            generation: fixture.acquire().unwrap(),
            request: 5,
        };
        let deadline = Instant::now() + Duration::from_secs(2);
        assert_eq!(
            fixture
                .backend
                .submit(tx, Command::Stop, deadline)
                .unwrap()
                .adoption,
            Adoption::Unknown
        );
        release.send(()).unwrap();
        reply_ready.recv_timeout(Duration::from_secs(2)).unwrap();
        if query_first {
            assert_eq!(
                fixture.backend.query(tx).unwrap().adoption,
                Adoption::Adopted
            );
        }
        let retry = fixture.backend.submit(tx, Command::Stop, deadline).unwrap();
        assert_eq!(retry.adoption, Adoption::Adopted);
        assert_eq!(fixture.backend.query(tx), Some(&retry));
        let master = device.join().unwrap();
        let mut pending = libc::pollfd {
            fd: master.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        assert_eq!(unsafe { libc::poll(&mut pending, 1, 0) }, 0);
    }
}

#[test]
fn uncertain_stop_ack_stays_on_the_receipt_and_blocks_new_motion() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let stop = recv_frame(&mut master);
        ack(&mut master, id, 3, stop.seq, 3);
        master
    });
    let tx = Transaction {
        generation: fixture.acquire().unwrap(),
        request: 5,
    };
    let deadline = Instant::now() + Duration::from_secs(2);
    let receipt = fixture.backend.submit(tx, Command::Stop, deadline).unwrap();
    assert_eq!(receipt.adoption, Adoption::Unknown);
    assert!(receipt.evidence.contains("V2 ACK request 1, result 3"));
    assert_eq!(fixture.backend.query(tx), Some(&receipt));
    assert_eq!(
        fixture.backend.submit(tx, Command::Stop, deadline).unwrap(),
        receipt
    );
    assert_eq!(
        fixture
            .backend
            .submit(Transaction { request: 6, ..tx }, Command::Home, deadline)
            .unwrap_err()
            .kind(),
        io::ErrorKind::WouldBlock
    );
    let master = device.join().unwrap();
    let mut pending = libc::pollfd {
        fd: master.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    assert_eq!(unsafe { libc::poll(&mut pending, 1, 0) }, 0);
}

#[test]
fn stopped_status_without_ack_keeps_receipt_unknown_and_admission_closed() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        let session = respond_hello(&mut master, "paired-rev");
        let original = recv_frame(&mut master);
        assert_eq!(original.payload[0], 1);
        status(&mut master, session, 3, original.seq, [0; 4]);
        let cleanup = recv_frame(&mut master);
        assert_eq!(cleanup.payload[0], 1);
        status(&mut master, session, 4, cleanup.seq, [0; 4]);
        master
    });
    let generation = fixture.acquire().unwrap();
    let tx = Transaction {
        generation,
        request: 5,
    };
    let deadline = Instant::now() + Duration::from_secs(1);
    let receipt = fixture.backend.submit(tx, Command::Stop, deadline).unwrap();
    assert_eq!(
        (receipt.transmission, receipt.adoption),
        (Transmission::Sent, Adoption::Unknown)
    );
    assert_eq!(
        fixture
            .backend
            .revoke(generation, Instant::now() + Duration::from_millis(120))
            .unwrap_err()
            .kind(),
        io::ErrorKind::TimedOut
    );
    assert_eq!(fixture.backend.query(tx), Some(&receipt));
    assert_eq!(
        fixture.acquire().unwrap_err().kind(),
        io::ErrorKind::AlreadyExists
    );
    assert_eq!(
        fixture
            .backend
            .submit(Transaction { request: 6, ..tx }, Command::Home, deadline)
            .unwrap_err()
            .kind(),
        io::ErrorKind::PermissionDenied
    );
    device.join().unwrap();
}

fn joint_report(file: &mut File, id: u64, seq: u32, targets: [f32; 3]) {
    let mut p = status_payload(0, [6, 3, 3, 0]).to_vec();
    p.resize(280, 0);
    for (i, value) in [
        (50, targets[0]),
        (51, targets[1]),
        (52, 20.0),
        (53, 21.0),
        (56, 1.0),
        (64, -4.5),
        (65, -1.5),
        (66, targets[2]),
    ] {
        p[12 + i * 4..16 + i * 4].copy_from_slice(&value.to_le_bytes());
    }
    file.write_all(&Frame::encode(6, id, seq, &p)).unwrap();
}

fn binding_status(
    file: &mut File,
    id: u64,
    seq: u32,
    reference: u32,
    stamp: u64,
    source: u64,
    state: u8,
) {
    let mut p = [0; 36];
    p[0] = 1;
    p[4..12].copy_from_slice(&source.to_le_bytes());
    p[12..20].copy_from_slice(&stamp.to_le_bytes());
    p[20..24].copy_from_slice(&reference.to_le_bytes());
    p[32] = state;
    file.write_all(&Frame::encode(24, id, seq, &p)).unwrap();
}

fn next_nonheartbeat(file: &mut File) -> Frame {
    loop {
        let frame = recv_frame(file);
        if frame.kind != 5 {
            return frame;
        }
    }
}

fn echo_clock(file: &mut File, id: u64, seq: u32, request: &Frame, matched: bool) {
    assert_eq!(
        (request.kind, request.session, request.payload.len()),
        (22, id, 12)
    );
    let mut p = request.payload.clone();
    if !matched {
        p[4] ^= 1;
    }
    let tick = (now_ns().unwrap() / 1_000_000) as u32;
    p.extend(tick.to_le_bytes());
    p.extend(tick.to_le_bytes());
    file.write_all(&Frame::encode(23, id, seq, &p)).unwrap();
}

fn peer_reference_request(file: &mut File, maximum_age_ms: u32) -> (u64, u32, u64) {
    let id = send_hello_caps(file, "paired-rev", 127 | 1024 | 2048);
    status(file, id, 2, 0, [0; 4]);
    let subscribe = recv_frame(file);
    assert_eq!((subscribe.kind, subscribe.payload.len()), (25, 0));
    let clock = recv_frame(file);
    echo_clock(file, id, 3, &clock, true);
    let first = next_nonheartbeat(file);
    assert_eq!((first.kind, first.payload.len()), (21, 56));
    let calibrate = next_nonheartbeat(file);
    assert_eq!((calibrate.kind, calibrate.payload[0]), (2, 12));
    ack(file, id, 4, calibrate.seq, 1);
    let second = next_nonheartbeat(file);
    assert_eq!((second.kind, second.payload.len()), (21, 56));
    assert_eq!(second.payload[4..12], 19u64.to_le_bytes());
    assert_eq!(&second.payload[28..32], &1.0f32.to_le_bytes());
    let stamp = u64::from_le_bytes(second.payload[12..20].try_into().unwrap());
    assert!(stamp > u64::from_le_bytes(first.payload[12..20].try_into().unwrap()));
    status(file, id, 5, calibrate.seq, [6, 3, 3, 0]);
    let reference = next_nonheartbeat(file);
    assert_eq!((reference.kind, reference.payload.len()), (20, 40));
    assert_eq!(reference.payload[4..12], 19u64.to_le_bytes());
    assert_eq!(u32le(&reference.payload[28..]), maximum_age_ms);
    (id, reference.seq, stamp)
}

fn peer_bind(file: &mut File) -> (u64, u32, u64) {
    let (id, reference, stamp) = peer_reference_request(file, 600);
    ack(file, id, 6, reference, 1);
    (id, reference, stamp)
}

fn fresh_body_sample() -> BodySample {
    BodySample {
        source_generation: 19,
        source_time_ns: now_ns().unwrap(),
        uncertainty_ns: 2000,
        orientation_wxyz: [1.0, 0.0, 0.0, 0.0],
        angular_velocity_rad_per_s: [0.0; 3],
    }
}

fn host_bind(fixture: &mut Fixture, generation: u64, end: Instant) -> Receipt {
    fixture
        .backend
        .publish_body_sample(generation, fresh_body_sample(), end)
        .unwrap();
    let tx = Transaction {
        generation,
        request: 1,
    };
    assert_eq!(
        fixture
            .backend
            .submit(tx, Command::Calibrate, end)
            .unwrap()
            .adoption,
        Adoption::Adopted
    );
    thread::sleep(Duration::from_millis(6));
    fixture
        .backend
        .publish_body_sample(generation, fresh_body_sample(), end)
        .unwrap();
    let hold = fixture.backend.read(end).unwrap();
    assert_eq!(
        (
            hold.state,
            hold.active_axis,
            hold.calibrated_mask,
            hold.fault
        ),
        (6, 3, 3, 0)
    );
    fixture
        .backend
        .submit(
            Transaction { request: 2, ..tx },
            Command::BindBody {
                source_generation: 19,
            },
            end,
        )
        .unwrap()
}

#[test]
fn body_edit_requires_the_sent_reference_and_post_echo_targets() {
    for (active, result) in [(true, 1), (true, 7), (false, 0)] {
        let (mut fixture, mut master) = Fixture::new();
        let device = thread::spawn(move || {
            let (id, reference, stamp) = peer_bind(&mut master);
            // One missing companion, one wrong reference, one wrong generation, then active.
            joint_report(&mut master, id, 7, [31.0, 32.0, 33.0]);
            joint_report(&mut master, id, 8, [31.0, 32.0, 33.0]);
            binding_status(&mut master, id, 9, reference + 1, stamp, 19, 2);
            joint_report(&mut master, id, 10, [31.0, 32.0, 33.0]);
            binding_status(&mut master, id, 11, reference, stamp, 20, 2);
            joint_report(&mut master, id, 12, [31.0, 32.0, 33.0]);
            binding_status(&mut master, id, 13, reference, stamp, 19, 2);
            let time = next_nonheartbeat(&mut master);
            echo_clock(&mut master, id, 14, &time, false);
            joint_report(&mut master, id, 15, [41.0, 42.0, 43.0]);
            binding_status(&mut master, id, 16, reference, stamp, 19, 2);
            echo_clock(&mut master, id, 17, &time, true);
            joint_report(&mut master, id, 18, [2.0, -3.0, 11.0]);
            binding_status(
                &mut master,
                id,
                19,
                reference,
                stamp,
                19,
                if active { 2 } else { 0 },
            );
            if active {
                let target = next_nonheartbeat(&mut master);
                assert_eq!(target.kind, 2);
                assert_eq!(
                    target.payload,
                    [
                        16, 3, 0, 0, 0, 64, 0, 0, 64, 192, 200, 0, 0, 0, 0, 0, 128, 64
                    ]
                );
                ack(&mut master, id, 20, target.seq, result);
            }
            let stop = next_nonheartbeat(&mut master);
            assert_eq!((stop.kind, stop.payload[0]), (2, 1));
            ack(&mut master, id, 21, stop.seq, 1);
            status(&mut master, id, 22, stop.seq, [0; 4]);
            master
        });
        let generation = fixture.acquire().unwrap();
        let end = Instant::now() + Duration::from_secs(2);
        let binding = host_bind(&mut fixture, generation, end);
        assert_eq!(binding.adoption, Adoption::Unknown);
        for seq in [7, 8, 10] {
            let base = fixture.backend.read(end).unwrap();
            assert_eq!(base.frame_sequence, seq);
            let attitude = base.attitude.unwrap();
            assert_eq!(attitude.yaw_deg, 20.0);
            assert_eq!(attitude.pitch_reference, PitchReference::CommandCenter);
            assert!(base.body_joints.is_none());
        }
        let observed = fixture.backend.read(end).unwrap().body_joints.unwrap();
        assert_eq!(
            (
                observed.roll_deg,
                observed.roll_rate_deg_per_s,
                observed.roll_target_deg
            ),
            (-4.5, -1.5, 33.0)
        );
        assert_eq!(
            fixture.backend.query(binding.transaction).unwrap().adoption,
            Adoption::Adopted
        );
        let tx = Transaction {
            generation,
            request: 3,
        };
        let edit = Command::BodyJoint {
            target: BodyJointTarget::Roll(4.0),
            max_report_age: Duration::from_secs(1),
        };
        let receipt = fixture.backend.submit(tx, edit, end).unwrap();
        assert_eq!(
            receipt.transmission,
            if active {
                Transmission::Sent
            } else {
                Transmission::NotSent
            }
        );
        assert_eq!(
            receipt.adoption,
            if result == 1 {
                Adoption::Adopted
            } else {
                Adoption::NotAdopted
            }
        );
        assert_eq!(fixture.backend.submit(tx, edit, end).unwrap(), receipt);
        fixture.backend.revoke(generation, end).unwrap();
        device.join().unwrap();
    }
}

#[test]
fn base_firmware_rejects_body_edits_before_admission() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        let id = respond_hello(&mut master, "paired-rev");
        let stop = recv_frame(&mut master);
        assert_eq!((stop.kind, stop.seq, stop.payload[0]), (2, 1, 1));
        ack(&mut master, id, 3, stop.seq, 1);
        status(&mut master, id, 4, stop.seq, [0; 4]);
        master
    });
    let generation = fixture.acquire().unwrap();
    let tx = Transaction {
        generation,
        request: 1,
    };
    let deadline = Instant::now() + Duration::from_secs(2);
    let error = fixture
        .backend
        .submit_guarded(
            tx,
            Command::BodyJoint {
                target: BodyJointTarget::Roll(0.0),
                max_report_age: Duration::from_millis(100),
            },
            deadline,
            || -> io::Result<()> { panic!("unnegotiated extension reached admission") },
        )
        .unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::Unsupported);
    assert!(fixture.backend.query(tx).is_none());
    fixture.backend.revoke(generation, deadline).unwrap();
    device.join().unwrap();
}

#[test]
fn closing_the_generation_while_waiting_for_targets_dispatches_only_protection() {
    let (mut fixture, mut master) = Fixture::new();
    let (handle, wake) = mpsc::channel::<GimbalFence>();
    let device = thread::spawn(move || {
        let (id, reference, stamp) = peer_bind(&mut master);
        joint_report(&mut master, id, 7, [1.0, 2.0, 3.0]);
        binding_status(&mut master, id, 8, reference, stamp, 19, 2);
        assert_eq!(next_nonheartbeat(&mut master).kind, 22);
        wake.recv_timeout(Duration::from_secs(2))
            .unwrap()
            .close()
            .unwrap();
        let stop = next_nonheartbeat(&mut master);
        assert_eq!((stop.kind, stop.payload[0]), (2, 1));
        ack(&mut master, id, 9, stop.seq, 1);
        status(&mut master, id, 10, stop.seq, [0; 4]);
        master
    });
    let generation = fixture.acquire().unwrap();
    handle
        .send(fixture.backend.fence(generation).unwrap())
        .unwrap();
    let tx = Transaction {
        generation,
        request: 5,
    };
    let end = Instant::now() + Duration::from_secs(2);
    host_bind(&mut fixture, generation, end);
    assert!(fixture.backend.read(end).unwrap().body_joints.is_some());
    let command = Command::BodyJoint {
        target: BodyJointTarget::Yaw(7.0),
        max_report_age: Duration::from_secs(1),
    };
    let receipt = fixture.backend.submit(tx, command, end).unwrap();
    assert_eq!(
        (receipt.transmission, receipt.adoption),
        (Transmission::NotSent, Adoption::NotAdopted)
    );
    fixture.backend.revoke(generation, end).unwrap();
    assert_eq!(fixture.backend.submit(tx, command, end).unwrap(), receipt);
    device.join().unwrap();
}

#[test]
fn binding_ack_during_protection_preserves_the_original_adoption_evidence() {
    for (code, adoption) in [(1, Adoption::Unknown), (7, Adoption::NotAdopted)] {
        let (mut fixture, mut master) = Fixture::new();
        let device = thread::spawn(move || {
            let (id, reference, _) = peer_reference_request(&mut master, 600);
            let stop = next_nonheartbeat(&mut master);
            assert_eq!((stop.kind, stop.payload[0]), (2, 1));
            ack(&mut master, id, 6, reference, code);
            ack(&mut master, id, 7, stop.seq, 1);
            status(&mut master, id, 8, stop.seq, [0; 4]);
            master
        });
        let generation = fixture.acquire().unwrap();
        let end = Instant::now() + Duration::from_secs(2);
        let binding = host_bind(&mut fixture, generation, end);
        assert_eq!(
            (binding.transmission, binding.adoption),
            (Transmission::Sent, Adoption::Unknown)
        );
        fixture.backend.revoke(generation, end).unwrap();
        let settled = fixture.backend.query(binding.transaction).unwrap().clone();
        assert_eq!(settled.adoption, adoption);
        assert!(settled.evidence.contains(&format!("result {code}")));
        assert_eq!(
            fixture
                .backend
                .submit(
                    binding.transaction,
                    Command::BindBody {
                        source_generation: 19,
                    },
                    end,
                )
                .unwrap(),
            settled
        );
        device.join().unwrap();
    }
}

#[test]
fn disconnect_during_body_companion_wait_preserves_pending_receipts() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        let (id, reference, stamp) = peer_bind(&mut master);
        joint_report(&mut master, id, 7, [1.0, 2.0, 3.0]);
        binding_status(&mut master, id, 8, reference, stamp, 19, 2);
        let home = next_nonheartbeat(&mut master);
        assert_eq!((home.kind, home.payload[0]), (2, 14));
        joint_report(&mut master, id, 9, [1.0, 2.0, 3.0]);
        master
    });
    let generation = fixture.acquire().unwrap();
    let end = Instant::now() + Duration::from_secs(2);
    let binding = host_bind(&mut fixture, generation, end);
    fixture.backend.read(end).unwrap().body_joints.unwrap();
    let tx = Transaction {
        generation,
        request: 3,
    };
    // Keep the PTY open through submit's bounded ACK wait, then disconnect
    // with the status already decoded and its companion still absent.
    let receipt = fixture.backend.submit(tx, Command::Home, end).unwrap();
    assert_eq!(receipt.transmission, Transmission::Sent);
    assert_eq!(receipt.adoption, Adoption::Unknown);
    let mut master = device.join().unwrap();
    joint_report(&mut master, generation, 10, [1.0, 2.0, 3.0]);
    let session = fixture.backend.session.as_mut().unwrap();
    assert!(
        session
            .receive_if(&mut ReadLimit::Until(end), |_| false)
            .unwrap()
            .is_none()
    );
    assert_eq!(session.frames.front().unwrap().1.seq, 10);
    let request = *session
        .outstanding
        .iter()
        .find_map(|(seq, &pending)| (pending == tx).then_some(seq))
        .unwrap();
    drop(master);

    fixture.backend.collect_ack(request, ReadLimit::Until(end));
    assert!(fixture.backend.capabilities().is_none());
    assert_eq!(fixture.backend.query(tx), Some(&receipt));
    assert_eq!(
        fixture.backend.query(binding.transaction).unwrap().adoption,
        Adoption::Adopted
    );
}

#[test]
fn binding_expiry_bounds_renewal_and_dispatch_despite_fresh_uploads() {
    let (mut fixture, mut master) = Fixture::new();
    let device = thread::spawn(move || {
        let (id, reference, stamp) = peer_bind(&mut master);
        joint_report(&mut master, id, 7, [1.0, 2.0, 3.0]);
        binding_status(&mut master, id, 8, reference, stamp, 19, 2);
        let clock = next_nonheartbeat(&mut master);
        echo_clock(&mut master, id, 9, &clock, true);
        let sample = next_nonheartbeat(&mut master);
        assert_eq!(sample.kind, 21);
        assert!(u64::from_le_bytes(sample.payload[12..20].try_into().unwrap()) > stamp);
        let stop = next_nonheartbeat(&mut master);
        assert_eq!((stop.kind, stop.payload[0]), (2, 1));
        ack(&mut master, id, 10, stop.seq, 1);
        status(&mut master, id, 11, stop.seq, [0; 4]);
        master
    });
    let generation = fixture.acquire().unwrap();
    let end = Instant::now() + Duration::from_secs(2);
    let binding = host_bind(&mut fixture, generation, end);
    let joints = fixture.backend.read(end).unwrap().body_joints.unwrap();
    assert_eq!(
        fixture.backend.query(binding.transaction).unwrap().adoption,
        Adoption::Adopted
    );
    let refresh_at = Instant::now() + Duration::from_millis(120);
    while Instant::now() < refresh_at {
        assert_eq!(
            fixture.backend.read(refresh_at).unwrap_err().kind(),
            io::ErrorKind::TimedOut
        );
    }
    fixture
        .backend
        .publish_body_sample(generation, fresh_body_sample(), end)
        .unwrap();
    let send_by = joints.source_valid_until - fixture.backend.config.adoption_bound;
    assert!(
        fixture
            .backend
            .service_timing()
            .renewal
            .unwrap()
            .send_before
            <= send_by
    );

    let guard_start = send_by - Duration::from_millis(20);
    assert_eq!(
        fixture.backend.read(guard_start).unwrap_err().kind(),
        io::ErrorKind::TimedOut
    );
    let tx = Transaction {
        generation,
        request: 3,
    };
    let mut acquired = false;
    let error = fixture
        .backend
        .submit_guarded(
            tx,
            Command::Relative {
                yaw: 1.0,
                pitch: 2.0,
            },
            end,
            || {
                acquired = true;
                thread::sleep(
                    (send_by + Duration::from_millis(4)).saturating_duration_since(Instant::now()),
                );
                Ok(())
            },
        )
        .unwrap_err();
    assert!(acquired);
    assert_eq!(error.kind(), io::ErrorKind::TimedOut);
    assert!(fixture.backend.query(tx).is_none());

    let past_old_sample = joints.source_valid_until + Duration::from_millis(30);
    let error = fixture.backend.read(past_old_sample).unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::InvalidData);
    assert!(error.to_string().contains("protection required"));
    fixture.backend.revoke(generation, end).unwrap();
    device.join().unwrap();
}

#[test]
fn initial_binding_can_settle_across_multiple_freshness_windows() {
    let (mut fixture, mut master) = Fixture::with_ack_wait(Duration::from_millis(8));
    fixture.backend.config.adoption_bound = Duration::from_millis(3);
    fixture.backend.config.body.as_mut().unwrap().maximum_age_ms = 30;
    let device = thread::spawn(move || {
        let (id, reference, _) = peer_reference_request(&mut master, 30);
        let settle = Instant::now() + Duration::from_millis(100);
        ack(&mut master, id, 6, reference, 1);
        let mut sequence = 7;
        loop {
            let packet = next_nonheartbeat(&mut master);
            if packet.kind == 22 {
                echo_clock(&mut master, id, sequence, &packet, true);
                sequence += 1;
                continue;
            }
            assert_eq!(packet.kind, 21);
            if Instant::now() >= settle {
                let stamp = u64::from_le_bytes(packet.payload[12..20].try_into().unwrap());
                joint_report(&mut master, id, sequence, [1.0, 2.0, 3.0]);
                binding_status(&mut master, id, sequence + 1, reference, stamp, 19, 2);
                break;
            }
        }
        let stop = next_nonheartbeat(&mut master);
        assert_eq!((stop.kind, stop.payload[0]), (2, 1));
        ack(&mut master, id, sequence + 2, stop.seq, 1);
        status(&mut master, id, sequence + 3, stop.seq, [0; 4]);
        master
    });
    let generation = fixture.acquire().unwrap();
    let end = Instant::now() + Duration::from_secs(2);
    let receipt = host_bind(&mut fixture, generation, end);
    assert_eq!(receipt.adoption, Adoption::Unknown);
    loop {
        assert!(Instant::now() < end, "the device never settled");
        let next_read = Instant::now() + Duration::from_millis(8);
        match fixture.backend.read(next_read) {
            Ok(report) if report.body_joints.is_some() => break,
            Ok(_) => continue,
            Err(err) if err.kind() == io::ErrorKind::TimedOut => {}
            Err(err) => panic!("binding ended before the peer settled: {err}"),
        }
        fixture
            .backend
            .publish_body_sample(
                generation,
                fresh_body_sample(),
                Instant::now() + Duration::from_millis(15),
            )
            .unwrap();
    }
    assert_eq!(
        fixture.backend.query(receipt.transaction).unwrap().adoption,
        Adoption::Adopted
    );
    fixture.backend.revoke(generation, end).unwrap();
    device.join().unwrap();
}

#[test]
fn standalone_firmware_codec_matches_the_body_joint_target_and_active_status() {
    const SESSION: u64 = 0x0123456789abcdef;
    // Produced with the gimbal-firmware a6e1efc60d9d codec.
    let target = [
        0x04, 0x02, 0x02, 0x12, 0x0a, 0xef, 0xcd, 0xab, 0x89, 0x67, 0x45, 0x23, 0x01, 0x2a, 0x01,
        0x01, 0x03, 0x10, 0x03, 0x01, 0x01, 0x02, 0x40, 0x01, 0x04, 0x40, 0xc0, 0xc8, 0x01, 0x01,
        0x01, 0x01, 0x07, 0x80, 0x40, 0x20, 0x01, 0x99, 0x83, 0x00,
    ];
    let active = [
        0x04, 0x02, 0x18, 0x24, 0x0a, 0xef, 0xcd, 0xab, 0x89, 0x67, 0x45, 0x23, 0x01, 0x2b, 0x01,
        0x01, 0x02, 0x01, 0x01, 0x01, 0x02, 0x13, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x05,
        0xe4, 0x0b, 0x54, 0x02, 0x01, 0x01, 0x02, 0x25, 0x01, 0x01, 0x03, 0xd2, 0x04, 0x01, 0x03,
        0xc2, 0x01, 0x01, 0x02, 0x02, 0x01, 0x01, 0x05, 0x35, 0x1d, 0xdd, 0x69, 0x00,
    ];
    let feedback = BodyJointFeedback {
        yaw_target_deg: 2.0,
        pitch_target_deg: -3.0,
        roll_target_deg: 9.0,
        roll_deg: 1.0,
        roll_rate_deg_per_s: 0.0,
        source_valid_until: Instant::now(),
    };
    let command = Command::BodyJoint {
        target: BodyJointTarget::Roll(4.0),
        max_report_age: Duration::from_millis(30),
    };
    let payload = command_payload(command, 200, Some(feedback)).unwrap();
    assert_eq!(Frame::encode(2, SESSION, 42, &payload), target);
    let mut decoder = Decoder::default();
    let frame = active
        .into_iter()
        .find_map(|byte| decoder.push(byte))
        .unwrap();
    assert_eq!((frame.kind, frame.session, frame.seq), (24, SESSION, 43));
    assert_eq!(
        u64::from_le_bytes(frame.payload[4..12].try_into().unwrap()),
        19
    );
    assert_eq!(
        u64::from_le_bytes(frame.payload[12..20].try_into().unwrap()),
        10_000_000_000
    );
    assert_eq!(u32le(&frame.payload[20..]), 37);
    assert_eq!(u32le(&frame.payload[28..]), 450);
    assert_eq!(frame.payload[32..], [2, 0, 0, 0]);
}
