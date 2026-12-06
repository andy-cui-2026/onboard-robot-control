// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_board_control::hd1910::{
    BusConfig, Calibration, Fleet, FleetConfig, Hd1910, Motor, MotorLimits, ReadGroup, WriteProfile,
};
use onboard_hardware_sdk::joint::{
    FleetCommand, FleetControl, FleetReceipt, FleetRevocation, Goal,
};
use onboard_hardware_sdk::{Adoption, CommandBackend, HardwareBackend, Transaction, Transmission};
use std::collections::BTreeMap;
use std::ffi::CStr;
use std::fs::{self, File};
use std::io::{self, Read, Write};
use std::num::NonZeroUsize;
use std::os::fd::FromRawFd;
use std::os::unix::fs::symlink;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const ID: u8 = 17;
const SECOND: u8 = 22;

fn deadline() -> Instant {
    Instant::now() + Duration::from_secs(2)
}

fn config(path: &Path) -> BusConfig {
    BusConfig {
        endpoint: path.to_owned(),
        baud: 1_000_000,
        transfer_timeout: Duration::from_millis(20),
        write_profile: None,
        read_groups: [(ID, "elbow"), (SECOND, "wrist")]
            .into_iter()
            .map(|(id, joint)| Motor {
                id,
                joint: joint.into(),
                calibration: Some(Calibration {
                    raw_zero: 2048,
                    direction: -1,
                    min_rad: -2.0,
                    max_rad: 2.0,
                }),
                control_limits_rad: None,
                write_limits: None,
            })
            .map(unicast)
            .collect(),
    }
}

fn fleet_config(bus: BusConfig) -> io::Result<FleetConfig> {
    FleetConfig::new(
        vec![bus],
        Duration::from_millis(5),
        NonZeroUsize::new(32).unwrap(),
    )
}

fn write_profile() -> WriteProfile {
    WriteProfile {
        adoption_bound: Duration::from_millis(2),
        revoke_readback_bound: Duration::from_millis(8),
    }
}

fn positions(angle: f64) -> FleetCommand {
    FleetCommand::Positions(vec![Goal {
        id: ID,
        position_rad: angle,
    }])
}

fn unicast(motor: Motor) -> ReadGroup {
    ReadGroup {
        motors: vec![motor],
        reply_bound: Duration::from_millis(20),
    }
}

#[test]
fn validates_write_limits_on_the_motor_before_binding() {
    for (writable, max_current, reason) in [
        (true, None, "required on a writable bus"),
        (true, Some(2048), "exceed the register range"),
        (false, Some(350), "require a bus write_profile"),
    ] {
        let mut bus = config(Path::new("/no-hd1910-endpoint"));
        bus.write_profile = writable.then(write_profile);
        bus.read_groups[0].motors[0].write_limits = max_current.map(|value| MotorLimits {
            max_current_counts: value,
            max_speed_counts: 100,
        });
        let err = fleet_config(bus).unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::InvalidInput);
        assert!(
            err.to_string()
                .contains("buses[0].read_groups[0].motors[0].write_limits")
        );
        assert!(err.to_string().contains(reason), "{err}");
    }
}

fn transaction(generation: u64, request: u64) -> Transaction {
    Transaction {
        generation,
        request,
    }
}

struct ReadbackGate {
    address: u8,
    waiting: Option<SyncSender<()>>,
    release: Receiver<bool>,
    done: SyncSender<()>,
}

#[derive(Debug, Eq, PartialEq)]
struct RegisterWrite(u8, u8, Vec<u8>);

#[derive(Default)]
struct TorqueOffFixture {
    started: AtomicBool,
    healthy_read: AtomicBool,
    reply_delay: Option<Duration>,
}

/// A register-file device at the serial boundary. Supports read and sync write.
fn simulate(
    mut master: File,
    count: Arc<AtomicUsize>,
    mut gate: Option<ReadbackGate>,
    alarms: (u8, u8),
    (position_mode, phase): (u8, u8),
    torque_off: Option<Arc<TorqueOffFixture>>,
    ids: Vec<u8>,
) -> Vec<RegisterWrite> {
    let mut regs = [0u8; 80];
    regs[0..6].copy_from_slice(&[3, 46, 0, 10, 0, ID]);
    regs[8] = 1; // Return status for reads.
    regs[9..11].copy_from_slice(&300u16.to_le_bytes());
    regs[11..13].copy_from_slice(&3900u16.to_le_bytes());
    regs[18] = phase;
    regs[30] = 1;
    regs[33] = position_mode;
    regs[42..44].copy_from_slice(&2050u16.to_le_bytes());
    regs[44..46].copy_from_slice(&300u16.to_le_bytes());
    regs[46..48].copy_from_slice(&50u16.to_le_bytes());
    regs[56..58].copy_from_slice(&2048u16.to_le_bytes());
    regs[58..60].copy_from_slice(&0x8002u16.to_le_bytes());
    regs[62..64].copy_from_slice(&[112, 33]);
    regs[69..71].copy_from_slice(&0x800au16.to_le_bytes());
    let mut registers: BTreeMap<_, _> = ids
        .into_iter()
        .map(|id| {
            let mut bank = regs;
            bank[5] = id;
            (id, bank)
        })
        .collect();
    let mut writes = Vec::new();
    loop {
        let mut header = [0; 4];
        if let Err(error) = master.read_exact(&mut header) {
            if error.raw_os_error() == Some(libc::EIO)
                || error.kind() == io::ErrorKind::UnexpectedEof
            {
                return writes;
            }
            panic!("reading PTY header: {error}");
        }
        assert_eq!(header[..2], [255, 255]);
        let mut body = vec![0; usize::from(header[3])];
        master.read_exact(&mut body).unwrap();
        assert_eq!(
            header[2..]
                .iter()
                .chain(&body)
                .copied()
                .fold(0u8, u8::wrapping_add),
            255
        );
        let frame_index = count.fetch_add(1, Ordering::SeqCst);
        match (header[2], body[0]) {
            (id, 2) => {
                assert_eq!(body.len(), 4);
                let addr = usize::from(body[1]);
                let size = usize::from(body[2]);
                if let Some(torque_off) = &torque_off
                    && torque_off.started.load(Ordering::SeqCst)
                {
                    assert_eq!((addr, size), (40, 1));
                    assert!(
                        registers.values().all(|regs| regs[40] == 0),
                        "readback arrived before torque-off"
                    );
                    if id == ID {
                        let Some(delay) = torque_off.reply_delay else {
                            continue;
                        };
                        thread::sleep(delay);
                    } else {
                        torque_off.healthy_read.store(true, Ordering::SeqCst);
                    }
                }
                let regs = &registers[&id];
                let alarm = if frame_index == 0 {
                    alarms.0
                } else if addr == 56 {
                    alarms.1
                } else {
                    0
                };
                let mut response = vec![255, 255, id, body[2] + 2, alarm];
                response.extend_from_slice(&regs[addr..addr + size]);
                response.push(!response[2..].iter().copied().fold(0u8, u8::wrapping_add));
                if id == ID
                    && gate.as_ref().is_some_and(|g| {
                        writes.last().is_some_and(|w: &RegisterWrite| {
                            w.0 == ID
                                && usize::from(w.1) == addr
                                && w.1 == g.address
                                && (g.address != 40 || w.2 == [0])
                        })
                    })
                    && let Some(gate) = gate.take()
                {
                    if let Some(waiting) = gate.waiting {
                        waiting.send(()).unwrap();
                    }
                    if gate.release.recv_timeout(Duration::from_secs(3)).unwrap() {
                        master.write_all(&response).unwrap();
                    }
                    gate.done.send(()).unwrap();
                } else {
                    master.write_all(&response).unwrap();
                }
            }
            (254, 0x83) => {
                let addr = usize::from(body[1]);
                let size = usize::from(body[2]);
                let targets = &body[3..body.len() - 1];
                assert!(!targets.is_empty() && targets.len().is_multiple_of(size + 1));
                for entry in targets.chunks_exact(size + 1) {
                    let (id, value) = (entry[0], &entry[1..]);
                    let regs = registers
                        .get_mut(&id)
                        .expect("unexpected sync write target");
                    match (addr, size) {
                        (40, 1) => assert!(matches!(value, [0] | [1])),
                        (42, 2) => {}
                        other => panic!("unexpected register write: {other:?}"),
                    }
                    regs[addr..addr + size].copy_from_slice(value);
                    writes.push(RegisterWrite(id, body[1], value.to_vec()));
                }
            }
            other => panic!("unexpected wire instruction: {other:?}"),
        }
    }
}

struct Rig<B = Fleet> {
    bus: B,
    path: PathBuf,
    frames: Arc<AtomicUsize>,
    device: thread::JoinHandle<Vec<RegisterWrite>>,
}

impl Rig {
    fn open() -> Self {
        Self::open_fixture(None, 0, 0, None, |_| {})
    }

    fn open_fixture(
        gate: Option<ReadbackGate>,
        initial_alarm: u8,
        feedback_alarm: u8,
        torque_off: Option<Arc<TorqueOffFixture>>,
        configure: impl FnOnce(&mut BusConfig),
    ) -> Self {
        Self::open_configured(
            gate,
            (initial_alarm, feedback_alarm),
            torque_off,
            configure,
            (4, 52),
        )
    }

    fn open_configured(
        gate: Option<ReadbackGate>,
        alarms: (u8, u8),
        torque_off: Option<Arc<TorqueOffFixture>>,
        configure: impl FnOnce(&mut BusConfig),
        mode_and_phase: (u8, u8),
    ) -> Self {
        Self::bind(
            gate,
            alarms,
            torque_off,
            mode_and_phase,
            |mut config| {
                config.write_profile = Some(write_profile());
                configure(&mut config);
                for group in &mut config.read_groups {
                    for motor in &mut group.motors {
                        motor.write_limits = Some(MotorLimits {
                            max_current_counts: 350,
                            max_speed_counts: 100,
                        });
                    }
                }
                config
            },
            |config| Fleet::open(fleet_config(config).unwrap(), deadline()).unwrap(),
        )
    }

    fn hold(&mut self, tx: Transaction, end: Instant) -> FleetReceipt {
        if self.bus.query(tx).is_none() {
            self.bus.read_cycle(tx, &[], end).unwrap();
        }
        self.bus
            .submit(tx, FleetCommand::HoldAndEnable, end)
            .unwrap()
    }
}

impl Rig<Hd1910> {
    fn read_only(alarms: (u8, u8)) -> Self {
        Self::bind(
            None,
            alarms,
            None,
            (4, 52),
            |config| config,
            |config| Hd1910::open(config, deadline()).unwrap(),
        )
    }
}

impl<B> Rig<B> {
    fn bind(
        gate: Option<ReadbackGate>,
        alarms: (u8, u8),
        torque_off: Option<Arc<TorqueOffFixture>>,
        mode_and_phase: (u8, u8),
        configure: impl FnOnce(BusConfig) -> BusConfig,
        open: impl FnOnce(BusConfig) -> B,
    ) -> Self {
        let (mut master, mut slave) = (-1, -1);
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
        let mut name = [0 as libc::c_char; 128];
        assert_eq!(
            unsafe { libc::ttyname_r(slave, name.as_mut_ptr(), name.len()) },
            0
        );
        let path = PathBuf::from(unsafe { CStr::from_ptr(name.as_ptr()) }.to_str().unwrap());
        // openpty transfers ownership of these two descriptors on success.
        let (master, slave) = unsafe { (File::from_raw_fd(master), File::from_raw_fd(slave)) };
        let frames = Arc::new(AtomicUsize::new(0));
        let count = Arc::clone(&frames);
        let config = configure(config(&path));
        let device_ids = config
            .read_groups
            .iter()
            .flat_map(|group| group.motors.iter().map(|motor| motor.id))
            .collect();
        let device = thread::spawn(move || {
            simulate(
                master,
                count,
                gate,
                alarms,
                mode_and_phase,
                torque_off,
                device_ids,
            )
        });
        let bus = open(config);
        drop(slave);
        Self {
            bus,
            path,
            frames,
            device,
        }
    }

    fn finish(self) -> Vec<RegisterWrite> {
        drop(self.bus);
        self.device.join().unwrap()
    }
}

#[test]
fn unqualified_mode_or_phase_readback_denies_acquisition_without_writes() {
    for (readback, reason) in [
        ((3, 52), "position_mode 3, required 4"),
        ((4, 51), "phase 51, required 52"),
    ] {
        let mut rig = Rig::open_configured(None, (0, 0), None, |_| {}, readback);
        let mismatch = rig.bus.acquire(deadline()).unwrap_err();
        assert_eq!(mismatch.kind(), io::ErrorKind::PermissionDenied);
        assert!(mismatch.to_string().contains(reason), "{mismatch}");
        assert!(rig.finish().is_empty());
    }
}

#[test]
fn joint_writer_limits_preload_position_and_revocation_to_the_selected_joint() {
    let mut rig = Rig::open();
    let frames = rig.frames.load(Ordering::SeqCst);
    assert_eq!(
        rig.bus.acquire_joint(66, deadline()).unwrap_err().kind(),
        io::ErrorKind::InvalidInput
    );
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    let generation = rig.bus.acquire_joint(SECOND, deadline()).unwrap();
    assert_eq!(
        rig.bus.acquire_joint(ID, deadline()).unwrap_err().kind(),
        io::ErrorKind::PermissionDenied
    );
    assert!(rig.bus.acquire(deadline()).is_err());

    let held = rig.hold(transaction(generation, 1), deadline());
    assert_eq!(held.axes.len(), 1);
    assert_eq!(
        (held.axes[0].id, held.axes[0].adoption),
        (SECOND, Adoption::Adopted)
    );
    let observed = rig.bus.read(deadline()).unwrap();
    assert!(observed.complete());
    assert!(!observed.samples[0].1.as_ref().unwrap().torque_enabled);
    assert!(observed.samples[1].1.as_ref().unwrap().torque_enabled);

    let tx = transaction(generation, 2);
    let end = deadline();
    let feedback = rig.bus.read_cycle(tx, &[], end).unwrap();
    assert_eq!(
        feedback.samples[0].1.as_ref().unwrap_err().kind,
        onboard_hardware_sdk::joint::FaultKind::NotSampled
    );
    assert_eq!(
        feedback.samples[1].1.as_ref().unwrap().position_rad,
        Some(0.0)
    );
    let before = rig.frames.load(Ordering::SeqCst);
    assert_eq!(
        rig.bus.submit(tx, positions(0.2), end).unwrap_err().kind(),
        io::ErrorKind::InvalidInput
    );
    assert!(rig.bus.query(tx).is_none());
    assert_eq!(rig.frames.load(Ordering::SeqCst), before);

    let command = FleetCommand::Positions(vec![Goal {
        id: SECOND,
        position_rad: 0.2,
    }]);
    let receipt = rig.bus.submit(tx, command.clone(), end).unwrap();
    assert_eq!(receipt.axes.len(), 1);
    assert_eq!(
        (receipt.axes[0].id, receipt.axes[0].adoption),
        (SECOND, Adoption::Adopted)
    );
    let revocation = rig.bus.revocation();
    revocation.revoke(generation, deadline()).unwrap();
    let after = rig.frames.load(Ordering::SeqCst);
    assert_eq!(rig.bus.query(tx), Some(&receipt));
    assert_eq!(rig.bus.submit(tx, command, end).unwrap(), receipt);
    revocation.revoke(generation, Instant::now()).unwrap();
    assert_eq!(rig.frames.load(Ordering::SeqCst), after);

    assert_eq!(
        rig.finish(),
        [
            RegisterWrite(SECOND, 42, 2048u16.to_le_bytes().into()),
            RegisterWrite(SECOND, 40, vec![1]),
            RegisterWrite(SECOND, 42, 1918u16.to_le_bytes().into()),
            RegisterWrite(SECOND, 40, vec![0]),
        ]
    );
}

#[test]
fn whole_fleet_protection_can_extend_a_confirmed_joint_revocation() {
    let mut rig = Rig::open();
    let generation = rig.bus.acquire_joint(SECOND, deadline()).unwrap();
    let revocation = rig.bus.revocation();
    revocation.revoke(generation, deadline()).unwrap();
    let frames = rig.frames.load(Ordering::SeqCst);
    assert_eq!(
        revocation
            .revoke_all(generation, Instant::now())
            .unwrap_err()
            .kind(),
        io::ErrorKind::TimedOut
    );
    assert_eq!(
        rig.bus.acquire_joint(ID, deadline()).unwrap_err().kind(),
        io::ErrorKind::PermissionDenied
    );
    revocation.revoke(generation, Instant::now()).unwrap();
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    revocation.revoke_all(generation, deadline()).unwrap();
    let frames = rig.frames.load(Ordering::SeqCst);
    revocation.revoke_all(generation, Instant::now()).unwrap();
    revocation.revoke(generation, Instant::now()).unwrap();
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);

    let next = rig.bus.acquire_joint(ID, deadline()).unwrap();
    let frames = rig.frames.load(Ordering::SeqCst);
    assert_eq!(
        revocation
            .revoke_all(generation, deadline())
            .unwrap_err()
            .kind(),
        io::ErrorKind::PermissionDenied
    );
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    revocation.revoke(next, deadline()).unwrap();
    assert_eq!(
        rig.finish(),
        [
            RegisterWrite(SECOND, 40, vec![0]),
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(SECOND, 40, vec![0]),
            RegisterWrite(ID, 40, vec![0]),
        ]
    );
}

#[test]
fn contended_whole_fleet_protection_keeps_the_fence_after_scoped_confirmation() {
    let (waiting, arrived) = sync_channel(0);
    let (release, reply) = sync_channel(0);
    let (done, finished) = sync_channel(0);
    let mut rig = Rig::open_fixture(
        Some(ReadbackGate {
            address: 40,
            waiting: Some(waiting),
            release: reply,
            done,
        }),
        0,
        0,
        None,
        |config| {
            config.transfer_timeout = Duration::from_millis(200);
            config.write_profile.as_mut().unwrap().revoke_readback_bound =
                Duration::from_millis(200);
        },
    );
    let generation = rig.bus.acquire_joint(ID, deadline()).unwrap();
    let revocation = rig.bus.revocation();
    thread::scope(|scope| {
        let scoped = scope.spawn(|| revocation.revoke(generation, deadline()));
        arrived.recv_timeout(Duration::from_secs(1)).unwrap();
        let full = revocation.revoke_all(generation, deadline());
        release.send(true).unwrap();
        finished.recv_timeout(Duration::from_secs(1)).unwrap();
        assert_eq!(full.unwrap_err().kind(), io::ErrorKind::WouldBlock);
        scoped.join().unwrap().unwrap();
    });
    let frames = rig.frames.load(Ordering::SeqCst);
    assert_eq!(
        rig.bus
            .acquire_joint(SECOND, deadline())
            .unwrap_err()
            .kind(),
        io::ErrorKind::PermissionDenied
    );
    revocation.revoke(generation, Instant::now()).unwrap();
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    revocation.revoke_all(generation, deadline()).unwrap();
    let next = rig.bus.acquire_joint(SECOND, deadline()).unwrap();
    assert_ne!(next, generation);
    assert_eq!(
        rig.finish(),
        [
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(SECOND, 40, vec![0]),
        ]
    );
}

#[test]
fn unconfirmed_whole_fleet_protection_preserves_confirmed_joint_replay() {
    let torque_off = Arc::new(TorqueOffFixture::default());
    let mut rig = Rig::open_fixture(None, 0, 0, Some(Arc::clone(&torque_off)), |_| {});
    let generation = rig.bus.acquire_joint(SECOND, deadline()).unwrap();
    torque_off.started.store(true, Ordering::SeqCst);
    let revocation = rig.bus.revocation();
    revocation.revoke(generation, deadline()).unwrap();
    assert!(revocation.revoke_all(generation, deadline()).is_err());
    let frames = rig.frames.load(Ordering::SeqCst);
    revocation.revoke(generation, Instant::now()).unwrap();
    assert!(rig.bus.acquire_joint(ID, deadline()).is_err());
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    assert_eq!(
        rig.finish(),
        [
            RegisterWrite(SECOND, 40, vec![0]),
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(SECOND, 40, vec![0]),
        ]
    );
}

#[test]
fn single_axis_fleet_tracks_original_transactions_and_skips_unchanged_goals() {
    let mut rig = Rig::open_fixture(None, 0, 0, None, |config| {
        config.read_groups.truncate(1);
        config.read_groups[0].motors[0]
            .calibration
            .as_mut()
            .unwrap()
            .min_rad = -0.5;
    });
    let batch = rig.bus.read(deadline()).unwrap();
    let elbow = &batch.binding.joints[0];
    assert_eq!((elbow.id, elbow.name.as_str()), (ID, "elbow"));
    assert_eq!(elbow.position_limits_rad, Some([-0.5, 2.0]));
    let generation = rig.bus.acquire(deadline()).unwrap();
    assert!(rig.bus.acquire(deadline()).is_err());
    let alias = std::env::temp_dir().join(format!("onboard-hd1910-{generation:016x}"));
    symlink(&rig.path, &alias).unwrap();
    let second = Hd1910::open(config(&alias), deadline());
    fs::remove_file(alias).unwrap();
    assert!(
        second.is_err(),
        "a second open through the tty alias succeeded"
    );

    let hold = transaction(generation, 1);
    let expiry = deadline();
    let enabled = rig.hold(hold, expiry);
    assert_eq!(
        (enabled.axes[0].transmission, enabled.axes[0].adoption),
        (Transmission::Sent, Adoption::Adopted)
    );
    let frames = rig.frames.load(Ordering::SeqCst);
    assert_eq!(rig.hold(hold, expiry), enabled);
    assert!(rig.bus.submit(hold, positions(0.0), expiry).is_err());
    assert!(
        rig.bus
            .submit(
                hold,
                FleetCommand::HoldAndEnable,
                expiry + Duration::from_secs(1)
            )
            .is_err()
    );
    let expired = transaction(generation, 2);
    assert_eq!(
        rig.bus
            .read_cycle(expired, &[], Instant::now())
            .unwrap_err()
            .kind(),
        io::ErrorKind::TimedOut
    );
    assert!(
        rig.bus
            .submit(expired, positions(0.4), Instant::now())
            .is_err()
    );
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);

    let unchanged = transaction(generation, 3);
    let end = deadline();
    let observation = rig.bus.read_cycle(unchanged, &[], end).unwrap();
    let frames = rig.frames.load(Ordering::SeqCst);
    let satisfied = rig.bus.submit(unchanged, positions(0.0), end).unwrap();
    let axis = &satisfied.axes[0];
    assert_eq!(
        (axis.id, axis.transmission, axis.adoption),
        (ID, Transmission::NotSent, Adoption::AlreadySatisfied)
    );
    assert!(axis.observed_at >= observation.started_at);
    assert!(axis.observed_at <= observation.finished_at);
    assert_eq!(rig.bus.query(unchanged), Some(&satisfied));
    assert_eq!(
        rig.bus.submit(unchanged, positions(0.0), end).unwrap(),
        satisfied
    );
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);

    let move_tx = transaction(generation, 4);
    let end = deadline();
    assert!(rig.bus.read_cycle(move_tx, &[], end).unwrap().complete());
    let position = rig
        .bus
        .submit(move_tx, positions(std::f64::consts::FRAC_PI_2), end)
        .unwrap();
    assert_eq!(
        (position.axes[0].transmission, position.axes[0].adoption),
        (Transmission::Sent, Adoption::Adopted)
    );
    let invalid_tx = transaction(generation, 5);
    let end = deadline();
    assert!(rig.bus.read_cycle(invalid_tx, &[], end).unwrap().complete());
    let frames = rig.frames.load(Ordering::SeqCst);
    let outside = rig.bus.submit(invalid_tx, positions(-1.0), end).unwrap();
    let axis = &outside.axes[0];
    assert_eq!(
        (axis.transmission, axis.adoption),
        (Transmission::NotSent, Adoption::NotAdopted)
    );
    assert!(axis.evidence.contains("calibrated or EEPROM bounds"));
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);

    rig.bus.revoke(generation, deadline()).unwrap();
    assert!(
        rig.bus
            .submit(
                transaction(generation, 6),
                FleetCommand::HoldAndEnable,
                deadline()
            )
            .is_err()
    );
    let next = rig.bus.acquire(deadline()).unwrap();
    assert_ne!(generation, next);
    assert_eq!(rig.hold(hold, expiry), enabled);
    assert_eq!(rig.bus.query(move_tx), Some(&position));
    assert_eq!(rig.bus.query(unchanged), Some(&satisfied));
    assert!(rig.bus.query(transaction(next, 4)).is_none());
    assert!(rig.bus.revoke(generation, deadline()).is_err());
    rig.bus.revoke(next, deadline()).unwrap();
    assert_eq!(
        rig.finish(),
        [
            RegisterWrite(ID, 42, 2048u16.to_le_bytes().to_vec()),
            RegisterWrite(ID, 40, vec![1]),
            RegisterWrite(ID, 42, 1024u16.to_le_bytes().to_vec()),
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(ID, 40, vec![0]),
        ]
    );
}

#[test]
fn guarded_submission_orders_withdrawal_against_acceptance() {
    let (waiting, arrived) = sync_channel(0);
    let (release, reply) = sync_channel(0);
    let (done, finished) = sync_channel(0);
    let mut rig = Rig::open_fixture(
        Some(ReadbackGate {
            address: 42,
            waiting: Some(waiting),
            release: reply,
            done,
        }),
        0,
        0,
        None,
        |config| {
            config.transfer_timeout = Duration::from_millis(200);
            config.read_groups.truncate(1);
            config.read_groups[0].reply_bound = Duration::from_millis(200);
        },
    );
    let generation = rig.bus.acquire(deadline()).unwrap();
    let tx = transaction(generation, 1);
    let command = FleetCommand::HoldAndEnable;
    let end = deadline();
    rig.bus.read_cycle(tx, &[], end).unwrap();
    let frames = rig.frames.load(Ordering::SeqCst);
    let active = Mutex::new(false);
    let qualify = || {
        let state = active.lock().unwrap();
        if *state {
            Ok(state)
        } else {
            Err(io::ErrorKind::PermissionDenied.into())
        }
    };
    let rejected = rig
        .bus
        .submit_guarded(tx, command.clone(), end, qualify)
        .unwrap_err();
    assert_eq!(rejected.kind(), io::ErrorKind::PermissionDenied);
    assert!(rig.bus.query(tx).is_none());
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);

    rig.bus.discard_cycle(tx);
    let cutoff = Instant::now() + Duration::from_millis(100);
    rig.bus.read_cycle(tx, &[], cutoff).unwrap();
    let frames = rig.frames.load(Ordering::SeqCst);
    let rejected = rig
        .bus
        .submit_guarded(tx, command.clone(), cutoff, || {
            thread::sleep(cutoff.saturating_duration_since(Instant::now()));
            Ok(())
        })
        .unwrap_err();
    assert_eq!(rejected.kind(), io::ErrorKind::TimedOut);
    assert!(rig.bus.query(tx).is_none());
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);

    rig.bus.discard_cycle(tx);
    let end = deadline();
    rig.bus.read_cycle(tx, &[], end).unwrap();
    *active.lock().unwrap() = true;
    let accepted = thread::scope(|scope| {
        let bus = &mut rig.bus;
        let original =
            scope.spawn(|| bus.submit_guarded(tx, FleetCommand::HoldAndEnable, end, qualify));
        arrived.recv_timeout(Duration::from_secs(1)).unwrap();
        let withdrew = active.try_lock().map(|mut state| *state = false);
        release.send(true).unwrap();
        finished.recv_timeout(Duration::from_secs(1)).unwrap();
        assert!(withdrew.is_ok(), "qualification was held during serial I/O");
        original.join().unwrap().unwrap()
    });
    assert_eq!(accepted.axes[0].adoption, Adoption::Adopted);
    let frames = rig.frames.load(Ordering::SeqCst);
    assert_eq!(rig.bus.query(tx), Some(&accepted));
    assert_eq!(
        rig.bus
            .submit_guarded::<()>(tx, command, end, || panic!(
                "original retry requested a guard"
            ))
            .unwrap(),
        accepted
    );
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    let protection = rig.bus.revocation();
    let next = transaction(generation, 2);
    let next_end = deadline();
    rig.bus.read_cycle(next, &[], next_end).unwrap();
    let frames = rig.frames.load(Ordering::SeqCst);
    let rejected = rig
        .bus
        .submit_guarded(next, FleetCommand::HoldAndEnable, next_end, || {
            assert_eq!(
                protection
                    .revoke(generation, Instant::now())
                    .unwrap_err()
                    .kind(),
                io::ErrorKind::TimedOut
            );
            Ok(())
        })
        .unwrap_err();
    assert_eq!(rejected.kind(), io::ErrorKind::PermissionDenied);
    assert!(rig.bus.query(next).is_none());
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    let expired = rig
        .bus
        .submit_guarded::<()>(next, FleetCommand::HoldAndEnable, Instant::now(), || {
            panic!("expired transaction requested a guard")
        })
        .unwrap_err();
    assert_eq!(expired.kind(), io::ErrorKind::TimedOut);
    rig.bus.revoke(generation, deadline()).unwrap();
    assert_eq!(
        rig.finish(),
        [
            RegisterWrite(ID, 42, 2048u16.to_le_bytes().to_vec()),
            RegisterWrite(ID, 40, vec![1]),
            RegisterWrite(ID, 40, vec![0]),
        ]
    );
}

#[test]
fn discarded_cycle_releases_only_the_matching_unaccepted_original() {
    let mut rig = Rig::open();
    let generation = rig.bus.acquire(deadline()).unwrap();
    let rejected = transaction(generation, 1);
    let next = transaction(generation, 2);
    let end = deadline();
    assert_eq!(
        rig.bus
            .submit(rejected, FleetCommand::HoldAndEnable, end)
            .unwrap_err()
            .kind(),
        io::ErrorKind::PermissionDenied
    );
    let original = rig.bus.read_cycle(rejected, &[], end).unwrap();
    let frames = rig.frames.load(Ordering::SeqCst);
    rig.bus.discard_cycle(next);
    rig.bus
        .discard_cycle(transaction(generation ^ 1, rejected.request));
    assert!(Arc::ptr_eq(
        &original,
        &rig.bus.read_cycle(rejected, &[], end).unwrap()
    ));
    assert_eq!(
        rig.bus.read_cycle(next, &[], end).unwrap_err().kind(),
        io::ErrorKind::WouldBlock
    );
    let error = rig
        .bus
        .submit_guarded::<()>(rejected, FleetCommand::HoldAndEnable, end, || {
            Err(io::ErrorKind::PermissionDenied.into())
        })
        .unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::PermissionDenied);
    rig.bus.discard_cycle(rejected);
    assert!(rig.bus.query(rejected).is_none());
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    let prepared = rig.bus.read_cycle(next, &[], end).unwrap();
    rig.bus.discard_cycle(rejected);
    assert!(Arc::ptr_eq(
        &prepared,
        &rig.bus.read_cycle(next, &[], end).unwrap()
    ));
    let receipt = rig
        .bus
        .submit(next, FleetCommand::HoldAndEnable, end)
        .unwrap();
    assert!(
        receipt
            .axes
            .iter()
            .all(|axis| axis.adoption == Adoption::Adopted)
    );
    let frames = rig.frames.load(Ordering::SeqCst);
    rig.bus.discard_cycle(next);
    assert_eq!(rig.bus.query(next), Some(&receipt));
    assert_eq!(
        rig.bus
            .submit(next, FleetCommand::HoldAndEnable, end)
            .unwrap(),
        receipt
    );
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    rig.bus.revoke(generation, deadline()).unwrap();
    rig.finish();
}

#[test]
fn unresolved_preload_never_enables_torque_and_preserves_the_original_receipt() {
    for late in [false, true] {
        let (release, wait) = sync_channel(0);
        let (done, finished) = sync_channel(0);
        let mut rig = Rig::open_fixture(
            Some(ReadbackGate {
                address: 42,
                waiting: None,
                release: wait,
                done,
            }),
            0,
            0,
            None,
            |config| config.read_groups.reverse(),
        );
        let generation = rig.bus.acquire(deadline()).unwrap();
        let hold = transaction(generation, 1);
        let end = deadline();
        let receipt = rig.hold(hold, end);
        assert_eq!(receipt.axes.len(), 2);
        for (axis, id) in receipt.axes.iter().zip([SECOND, ID]) {
            assert_eq!(
                (axis.id, axis.transmission, axis.adoption),
                (id, Transmission::Sent, Adoption::Unknown)
            );
        }
        assert!(receipt.axes[0].evidence.contains("torque enable withheld"));
        release.send(late).unwrap();
        finished.recv_timeout(Duration::from_secs(2)).unwrap();
        let before = rig.frames.load(Ordering::SeqCst);
        assert_eq!(rig.hold(hold, end), receipt);
        assert!(
            rig.bus
                .submit(
                    transaction(generation, 2),
                    FleetCommand::HoldAndEnable,
                    deadline()
                )
                .is_err()
        );
        assert_eq!(rig.bus.query(hold), Some(&receipt));
        assert_eq!(rig.frames.load(Ordering::SeqCst), before);

        let result = rig.bus.revoke(generation, deadline());
        let mut writes = vec![
            RegisterWrite(SECOND, 42, 2048u16.to_le_bytes().to_vec()),
            RegisterWrite(ID, 42, 2048u16.to_le_bytes().to_vec()),
        ];
        if late {
            assert!(
                result
                    .unwrap_err()
                    .to_string()
                    .contains("input outside the qualified reply window")
            );
            assert!(rig.bus.revoke(generation, deadline()).is_err());
        } else {
            result.unwrap();
            writes.extend([
                RegisterWrite(SECOND, 40, vec![0]),
                RegisterWrite(ID, 40, vec![0]),
            ]);
        }
        assert!(rig.bus.acquire(deadline()).is_err());
        assert_eq!(rig.bus.query(hold), Some(&receipt));
        assert_eq!(rig.finish(), writes);
    }
}

#[test]
fn revoked_generation_retries_cleanup_but_cannot_start_another_command() {
    let mut rig = Rig::open();
    let generation = rig.bus.acquire(deadline()).unwrap();
    let tx = transaction(generation, 8);
    let end = deadline();
    let enabled = rig.hold(tx, end);
    assert!(
        enabled
            .axes
            .iter()
            .all(|axis| axis.adoption == Adoption::Adopted)
    );
    assert!(rig.bus.revoke(generation, Instant::now()).is_err());
    assert_eq!(
        rig.bus
            .read_cycle(transaction(generation, 9), &[], deadline())
            .unwrap_err()
            .kind(),
        io::ErrorKind::PermissionDenied
    );
    assert!(rig.bus.acquire(deadline()).is_err());
    rig.bus.revoke(generation, deadline()).unwrap();
    let frames = rig.frames.load(Ordering::SeqCst);
    rig.bus
        .revocation()
        .revoke(generation, Instant::now())
        .unwrap();
    rig.bus.revoke(generation, deadline()).unwrap();
    assert_eq!(rig.hold(tx, end), enabled);
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    let feedback = rig.bus.read(deadline()).unwrap();
    assert!(feedback.complete());
    assert!(
        feedback
            .samples
            .iter()
            .all(|(_, sample)| !sample.as_ref().unwrap().torque_enabled)
    );
    let next = rig.bus.acquire(deadline()).unwrap();
    assert_ne!(next, generation);
    let frames = rig.frames.load(Ordering::SeqCst);
    assert_eq!(
        rig.bus
            .revocation()
            .revoke(generation, deadline())
            .unwrap_err()
            .kind(),
        io::ErrorKind::PermissionDenied
    );
    assert_eq!(rig.frames.load(Ordering::SeqCst), frames);
    rig.bus.revoke(next, deadline()).unwrap();
    assert_eq!(
        rig.finish(),
        [
            RegisterWrite(ID, 42, 2048u16.to_le_bytes().to_vec()),
            RegisterWrite(SECOND, 42, 2048u16.to_le_bytes().to_vec()),
            RegisterWrite(ID, 40, vec![1]),
            RegisterWrite(SECOND, 40, vec![1]),
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(SECOND, 40, vec![0]),
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(SECOND, 40, vec![0]),
        ]
    );
}

#[test]
fn single_axis_revocation_dispatches_before_readback_within_its_budget() {
    for (budget, reply_delay, dispatched) in [
        (Duration::from_millis(20), None, true),
        (
            Duration::from_millis(20),
            Some(Duration::from_millis(3)),
            true,
        ),
        (Duration::ZERO, None, false),
        (Duration::from_millis(1), None, false),
    ] {
        let torque_off = Arc::new(TorqueOffFixture {
            reply_delay,
            ..TorqueOffFixture::default()
        });
        let mut rig = Rig::open_fixture(None, 0, 0, Some(Arc::clone(&torque_off)), |config| {
            config.read_groups.truncate(1);
        });
        let generation = rig.bus.acquire(deadline()).unwrap();
        let tx = transaction(generation, 1);
        let end = deadline();
        let hold = rig.hold(tx, end);
        assert_eq!(hold.axes[0].adoption, Adoption::Adopted);
        let frames = Arc::clone(&rig.frames);
        let before = frames.load(Ordering::SeqCst);
        torque_off.started.store(true, Ordering::SeqCst);
        let result = rig.bus.revoke(generation, Instant::now() + budget);
        assert_eq!(result.is_ok(), reply_delay.is_some(), "{result:?}");
        if dispatched && reply_delay.is_none() {
            assert!(
                result
                    .unwrap_err()
                    .to_string()
                    .contains(&format!("ID {ID}: torque-off unconfirmed"))
            );
        }
        assert_eq!(rig.bus.query(tx), Some(&hold));
        assert_eq!(rig.hold(tx, end), hold);
        let mut writes = vec![
            RegisterWrite(ID, 42, 2048u16.to_le_bytes().to_vec()),
            RegisterWrite(ID, 40, vec![1]),
        ];
        if dispatched {
            writes.push(RegisterWrite(ID, 40, vec![0]));
        }
        assert_eq!(rig.finish(), writes);
        assert_eq!(
            frames.load(Ordering::SeqCst) - before,
            if dispatched { 2 } else { 0 }
        );
    }
}

#[test]
fn queued_late_zero_torque_reply_blocks_a_subsequent_handoff() {
    let (release, wait) = sync_channel(0);
    let (done, finished) = sync_channel(0);
    let mut rig = Rig::open_fixture(
        Some(ReadbackGate {
            address: 40,
            waiting: None,
            release: wait,
            done,
        }),
        0,
        0,
        None,
        |config| config.read_groups.truncate(1),
    );
    let generation = rig.bus.acquire(deadline()).unwrap();
    let tx = transaction(generation, 1);
    let end = deadline();
    let hold = rig.hold(tx, end);
    assert_eq!(hold.axes[0].adoption, Adoption::Adopted);
    let result = rig.bus.revoke(generation, deadline()).unwrap_err();
    assert!(result.to_string().contains("torque-off unconfirmed"));
    release.send(true).unwrap();
    finished.recv_timeout(Duration::from_secs(2)).unwrap();
    let error = rig.bus.revoke(generation, deadline()).unwrap_err();
    assert!(
        error
            .to_string()
            .contains("input outside the qualified reply window")
    );
    assert!(rig.bus.acquire(deadline()).is_err());
    assert_eq!(rig.bus.query(tx), Some(&hold));
    assert_eq!(rig.hold(tx, end), hold);
    assert_eq!(
        rig.finish(),
        [
            RegisterWrite(ID, 42, 2048u16.to_le_bytes().to_vec()),
            RegisterWrite(ID, 40, vec![1]),
            RegisterWrite(ID, 40, vec![0]),
        ]
    );
}

#[test]
fn fleet_replacement_uses_new_binding_after_original_protection() {
    let mut rig = Rig::open();
    let original = rig.bus.read(deadline()).unwrap();
    assert!(original.complete());
    assert!(std::ptr::eq(
        rig.bus.capabilities(),
        original.binding.as_ref()
    ));
    let generation = rig.bus.acquire(deadline()).unwrap();
    let tx = transaction(generation, 1);
    let end = deadline();
    let receipt = rig.hold(tx, end);
    assert!(
        receipt
            .axes
            .iter()
            .all(|axis| axis.adoption == Adoption::Adopted)
    );
    let protection = rig.bus.revocation();
    assert_eq!(
        protection
            .revoke(generation, Instant::now())
            .unwrap_err()
            .kind(),
        io::ErrorKind::TimedOut
    );
    let count = rig.frames.load(Ordering::SeqCst);
    assert_eq!(
        Fleet::open(fleet_config(config(&rig.path)).unwrap(), deadline())
            .err()
            .unwrap()
            .kind(),
        io::ErrorKind::ResourceBusy
    );
    assert_eq!(rig.bus.query(tx), Some(&receipt));
    assert_eq!(rig.hold(tx, end), receipt);
    assert_eq!(
        rig.bus.acquire(deadline()).unwrap_err().kind(),
        io::ErrorKind::PermissionDenied
    );
    assert_eq!(rig.frames.load(Ordering::SeqCst), count);
    protection.revoke(generation, deadline()).unwrap();
    assert!(rig.bus.read(deadline()).unwrap().complete());
    assert_eq!(rig.bus.query(tx), Some(&receipt));
    assert_eq!(
        rig.finish(),
        [
            RegisterWrite(ID, 42, 2048u16.to_le_bytes().to_vec()),
            RegisterWrite(SECOND, 42, 2048u16.to_le_bytes().to_vec()),
            RegisterWrite(ID, 40, vec![1]),
            RegisterWrite(SECOND, 40, vec![1]),
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(SECOND, 40, vec![0]),
        ]
    );

    let mut replacement = Rig::open();
    let binding = replacement.bus.read(deadline()).unwrap().binding;
    assert!(!Arc::ptr_eq(&original.binding, &binding));
    assert!(binding.joints.iter().all(|joint| joint.identified));
    let successor = replacement.bus.acquire(deadline()).unwrap();
    assert_ne!(generation, successor);
    let count = replacement.frames.load(Ordering::SeqCst);
    assert_eq!(replacement.bus.query(tx), None);
    assert_eq!(
        replacement
            .bus
            .submit(tx, FleetCommand::HoldAndEnable, deadline())
            .unwrap_err()
            .kind(),
        io::ErrorKind::PermissionDenied
    );
    assert_eq!(replacement.frames.load(Ordering::SeqCst), count);
    replacement.bus.revoke(successor, deadline()).unwrap();
    assert_eq!(
        replacement.finish(),
        [
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(SECOND, 40, vec![0]),
        ]
    );
}

#[test]
fn feedback_decodes_signed_magnitude_in_the_bound_joint_frame() {
    let mut rig = Rig::read_only((0, 0));
    let mut write_config = config(&rig.path);
    write_config.write_profile = Some(write_profile());
    let error = Hd1910::open(write_config, deadline()).err().unwrap();
    assert_eq!(error.kind(), io::ErrorKind::InvalidInput);
    assert!(
        error
            .to_string()
            .contains("write_profile requires Fleet::open")
    );

    let batch = rig.bus.read_diagnostics(deadline());
    assert!(batch.complete());
    assert!(std::ptr::eq(rig.bus.capabilities(), batch.binding.as_ref()));
    for ((joint, identity), bound) in rig.bus.discovery().identities().zip(&batch.binding.joints) {
        assert!(std::ptr::eq(joint, bound));
        assert!(identity.is_ok());
    }
    assert!(!batch.synchronized);
    let sample = batch.samples[0].1.as_ref().unwrap();
    assert_eq!(sample.position_counts, 2048);
    assert_eq!(sample.joint.position_rad, Some(0.0));
    assert!((sample.joint.velocity_rad_per_s.unwrap() - 0.1533097214951819).abs() < 1e-6);
    assert!((sample.phase_current_a + 0.065).abs() < 1e-8);
    assert!((sample.supply_voltage_v - 11.2).abs() < 1e-8);
    assert_eq!(sample.temperature_c, 33);
    assert!(
        sample
            .joint
            .fresh_at(sample.joint.last_observed_at, Duration::from_secs(1))
    );
    assert!(!sample.joint.fresh_at(
        sample.joint.last_observed_at + Duration::from_secs(2),
        Duration::from_secs(1)
    ));
    assert!(rig.finish().is_empty());
}

#[test]
fn discovery_alarm_is_historical_and_admission_uses_fresh_reply_status() {
    let mut rig = Rig::read_only((8, 0));
    let observation = rig.bus.read_diagnostics(deadline());
    let (joint, discovery) = rig.bus.discovery().identities().next().unwrap();
    assert_eq!(joint.id, ID);
    let discovery = discovery.as_ref().unwrap();
    let feedback = observation.samples[0].1.as_ref().unwrap();
    assert_eq!(discovery.status, 8);
    assert!(discovery.observed_at <= feedback.joint.first_observed_at);
    assert_eq!(
        (feedback.torque_reply_status, feedback.feedback_reply_status),
        (0, 0)
    );
    assert!(rig.finish().is_empty());
    let mut rig = Rig::open_fixture(None, 8, 0, None, |_| {});
    for _ in 0..2 {
        let generation = rig.bus.acquire(deadline()).unwrap();
        rig.bus.revoke(generation, deadline()).unwrap();
    }
    assert_eq!(
        rig.finish(),
        [
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(SECOND, 40, vec![0]),
            RegisterWrite(ID, 40, vec![0]),
            RegisterWrite(SECOND, 40, vec![0]),
        ]
    );

    let mut rig = Rig::read_only((0, 8));
    let observation = rig.bus.read_diagnostics(deadline());
    assert_eq!(
        observation.samples[0]
            .1
            .as_ref()
            .unwrap()
            .feedback_reply_status,
        8
    );
    assert!(rig.finish().is_empty());
    let mut rig = Rig::open_fixture(None, 0, 8, None, |_| {});
    assert_eq!(
        rig.bus.acquire(deadline()).unwrap_err().kind(),
        io::ErrorKind::PermissionDenied
    );
    assert!(rig.finish().is_empty());
}

#[test]
fn silent_axis_cannot_delay_fleet_torque_off_or_starve_healthy_readback() {
    for reversed in [false, true] {
        let revoke = Arc::new(TorqueOffFixture::default());
        let mut rig = Rig::open_fixture(None, 0, 0, Some(Arc::clone(&revoke)), |config| {
            if reversed {
                config.read_groups.reverse();
            }
        });
        let generation = rig.bus.acquire(deadline()).unwrap();
        let enabled = rig.hold(transaction(generation, 1), deadline());
        assert!(
            enabled
                .axes
                .iter()
                .all(|axis| axis.adoption == Adoption::Adopted)
        );
        revoke.started.store(true, Ordering::SeqCst);
        let failure = rig
            .bus
            .revoke(generation, Instant::now() + Duration::from_millis(20))
            .unwrap_err()
            .to_string();
        assert!(
            failure.contains(&format!("ID {ID}: torque-off unconfirmed:")),
            "{failure}"
        );
        assert!(!failure.contains(&format!("ID {SECOND}:")), "{failure}");
        assert!(revoke.healthy_read.load(Ordering::SeqCst));
        assert!(rig.bus.acquire(deadline()).is_err());
        let (first, second) = if reversed { (SECOND, ID) } else { (ID, SECOND) };
        assert!(rig.finish().ends_with(&[
            RegisterWrite(first, 40, vec![0]),
            RegisterWrite(second, 40, vec![0]),
        ]));
    }
}

#[test]
fn revoke_confirms_a_delayed_reply_at_either_end_of_a_23_joint_fleet() {
    for delayed_last in [false, true] {
        let revoke = Arc::new(TorqueOffFixture {
            reply_delay: Some(Duration::from_millis(3)),
            ..TorqueOffFixture::default()
        });
        let mut rig = Rig::open_fixture(None, 0, 0, Some(Arc::clone(&revoke)), |config| {
            let template = config.read_groups[0].motors[0].clone();
            let mut ids: Vec<_> = (1..=23).filter(|&id| id != ID).collect();
            ids.insert(if delayed_last { ids.len() } else { 0 }, ID);
            config.read_groups = ids
                .into_iter()
                .map(|id| Motor {
                    id,
                    joint: format!("joint-{id}"),
                    ..template.clone()
                })
                .map(unicast)
                .collect();
        });
        let generation = rig.bus.acquire(deadline()).unwrap();
        let enabled = rig.hold(transaction(generation, 1), deadline());
        assert_eq!(enabled.axes.len(), 23);
        assert!(
            enabled
                .axes
                .iter()
                .all(|axis| axis.adoption == Adoption::Adopted)
        );
        revoke.started.store(true, Ordering::SeqCst);
        rig.bus
            .revoke(generation, Instant::now() + Duration::from_millis(20))
            .unwrap();
        revoke.started.store(false, Ordering::SeqCst);
        assert_ne!(rig.bus.acquire(deadline()).unwrap(), generation);
        let writes = rig.finish();
        let stop_ids: Vec<_> = writes
            .iter()
            .filter(|write| write.1 == 40 && write.2 == [0])
            .map(|write| write.0)
            .collect();
        assert_eq!(stop_ids.len(), 23);
        assert_eq!(stop_ids[if delayed_last { 22 } else { 0 }], ID);
    }
}
