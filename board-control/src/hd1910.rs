// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Feetech HD1910, model 10, firmware 3.46, little-endian.
mod control;
mod fleet;
pub use control::SingleAxisSettings;
pub use fleet::{Fleet, FleetConfig, Revocation};
use onboard_hardware_sdk::joint::{self, Fault, FaultKind, Joint};
use onboard_hardware_sdk::{HardwareBackend, Transmission};
use onboard_robot_control_board_io::invalid;
use onboard_robot_control_board_io::serial::Serial;
use std::sync::Arc;
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{self, Write},
    ops::{Range, RangeInclusive},
    path::PathBuf,
    time::{Duration, Instant},
};

#[derive(Clone, Debug)]
pub struct Calibration {
    pub raw_zero: u16,
    pub direction: i8,
    pub min_rad: f64,
    pub max_rad: f64,
}

impl Calibration {
    /// Domain of a single-turn observation decoder, independent of motion limits.
    pub fn from_single_turn_encoder(raw_zero: u16, direction: i8) -> Self {
        let encoder = Encoder {
            raw_zero,
            direction,
        };
        let first = radians(&encoder, 0);
        let last = radians(&encoder, 4095);
        Self {
            raw_zero,
            direction,
            min_rad: first.min(last),
            max_rad: first.max(last),
        }
    }

    /// Qualify the declared command range without assuming any EEPROM limits.
    fn validate_control_limits(&self, [minimum, maximum]: [f64; 2]) -> io::Result<()> {
        let calibrated = self.min_rad..=self.max_rad;
        if minimum > maximum || !calibrated.contains(&minimum) || !calibrated.contains(&maximum) {
            return Err(invalid(
                "control_limits_rad is not contained in calibrated_limits_rad",
            ));
        }

        let encoder = Encoder::from(self);
        let raw_limits = 0..=4095;
        let control = minimum..=maximum;
        for (boundary, rad) in [("lower", minimum), ("upper", maximum)] {
            let Some(raw) = encoder.position_counts(calibrated.clone(), raw_limits.clone(), rad)
            else {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    format!(
                        "control_limits_rad {boundary} endpoint encodes outside calibrated_limits_rad or the single-turn count range"
                    ),
                ));
            };
            if encoder
                .controlled_counts(raw, &raw_limits, &control)
                .is_none()
            {
                return Err(invalid(
                    "control_limits_rad contains no single-turn encoder count",
                ));
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug)]
pub struct Motor {
    pub id: u8,
    pub joint: String,
    pub calibration: Option<Calibration>,
    /// The managed command and feedback range, in calibrated joint coordinates.
    pub control_limits_rad: Option<[f64; 2]>,
    /// Required on a writable bus and absent on a read-only bus.
    pub write_limits: Option<MotorLimits>,
}

/// Upper bounds for the installed mode-4 current and speed registers.
/// Counts use 6.5 mA and 0.732 RPM respectively.
#[derive(Clone, Debug)]
pub struct MotorLimits {
    pub max_current_counts: u16,
    pub max_speed_counts: u16,
}

#[derive(Clone, Debug)]
pub struct WriteProfile {
    /// Measured upper bound from local write admission to device adoption.
    pub adoption_bound: Duration,
    /// Qualified round-trip bound for a single torque-off verification read.
    pub revoke_readback_bound: Duration,
}

impl WriteProfile {
    fn validate(
        &self,
        baud: u32,
        transfer_timeout: Duration,
        motor_count: usize,
    ) -> io::Result<()> {
        let bad = |detail: String| io::Error::new(io::ErrorKind::InvalidInput, detail);
        let readback_floor = wire_duration(baud, 8 + 7);
        if self.revoke_readback_bound < readback_floor
            || self.revoke_readback_bound > transfer_timeout
        {
            return Err(bad(format!(
                "write_profile.revoke_readback_bound must be at least {readback_floor:?} (8N1) and within transfer_timeout"
            )));
        }
        let longest_write = [1, 2]
            .into_iter()
            .map(|width| 8 + (width + 1) * motor_count.min(sync_write_capacity(width)))
            .max()
            .unwrap();
        let adoption_floor = wire_duration(baud, longest_write);
        if self.adoption_bound < adoption_floor {
            return Err(bad(format!(
                "write_profile.adoption_bound is below the 8N1 wire minimum {adoption_floor:?} for the longest write frame"
            )));
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Identity {
    pub model: u8,
    pub firmware: (u8, u8),
    pub status: u8,
    pub observed_at: Instant,
}

struct MotorBinding {
    identity: Result<Identity, Fault>,
    encoder: Option<Encoder>,
    control_limits_rad: Option<[f64; 2]>,
    write_limits: Option<MotorLimits>,
}

struct Encoder {
    raw_zero: u16,
    direction: i8,
}

impl From<&Calibration> for Encoder {
    fn from(calibration: &Calibration) -> Self {
        Self {
            raw_zero: calibration.raw_zero,
            direction: calibration.direction,
        }
    }
}

impl Encoder {
    fn controlled_counts(
        &self,
        raw: u16,
        raw_limits: &RangeInclusive<u16>,
        control: &RangeInclusive<f64>,
    ) -> Option<u16> {
        let measured = radians(self, i32::from(raw));
        let step = if measured < *control.start() {
            self.direction
        } else if measured > *control.end() {
            -self.direction
        } else {
            return Some(raw);
        };
        // Only the next count inward can be the closest allowed count.
        let inward = raw.checked_add_signed(i16::from(step))?;
        (raw_limits.contains(&inward) && control.contains(&radians(self, i32::from(inward))))
            .then_some(inward)
    }

    fn position_counts(
        &self,
        calibrated: RangeInclusive<f64>,
        raw_limits: RangeInclusive<u16>,
        rad: f64,
    ) -> Option<u16> {
        let raw = (f64::from(self.raw_zero)
            + f64::from(self.direction) * rad * 4096.0 / std::f64::consts::TAU)
            .round();
        if !calibrated.contains(&rad)
            || !(f64::from(*raw_limits.start())..=f64::from(*raw_limits.end())).contains(&raw)
            || !calibrated.contains(&radians(self, raw as i32))
        {
            return None;
        }
        Some(raw as u16)
    }
}

pub struct BusBinding {
    pub endpoint: PathBuf,
    pub device_number: u64,
    pub baud: u32,
    pub transfer_timeout: Duration,
    joint_binding: Arc<joint::Binding>,
    joint_range: Range<usize>,
    motors: Vec<MotorBinding>,
    read_groups: Vec<(Range<usize>, Duration)>,
}

impl BusBinding {
    /// Pair each joint with its original identification outcome in assembly order.
    pub fn identities(&self) -> impl Iterator<Item = (&Joint, &Result<Identity, Fault>)> {
        self.joints()
            .iter()
            .zip(self.motors.iter().map(|motor| &motor.identity))
    }

    fn joints(&self) -> &[Joint] {
        &self.joint_binding.joints[self.joint_range.clone()]
    }
}

const TORQUE_REGISTER: u8 = 40;
const TORQUE_WIDTH: usize = 1;
const GOAL_REGISTER: u8 = 42;
const FEEDBACK_REGISTER: u8 = 56;
const FEEDBACK_WIDTH: usize = 15;

fn sync_write_capacity(width: usize) -> usize {
    // The length byte includes the instruction, register, width and checksum.
    (usize::from(u8::MAX) - 4) / (width + 1)
}

fn wire_duration(baud: u32, bytes: usize) -> Duration {
    Duration::from_nanos((bytes as u64 * 10_000_000_000).div_ceil(u64::from(baud)))
}

fn group_read_wire_time(baud: u32, members: usize, width: usize) -> Duration {
    // The single member path uses an addressed read without an ID list.
    let request = 8 + if members > 1 { members } else { 0 };
    wire_duration(baud, request + members * (6 + width))
}

/// Optimistic bounds for one bus in an audited position cycle. Groups are serial on a bus.
#[derive(Default)]
pub struct AuditedReadTiming {
    pub wire: Duration,
    pub sampling: Duration,
    /// Verification reserve for a command changing targets in every included group.
    pub write_replies: Duration,
}

impl AuditedReadTiming {
    pub fn include_group(&mut self, baud: u32, members: usize, reply_bound: Duration) {
        debug_assert!(baud > 0 && members > 0);
        self.write_replies = self.write_replies.saturating_add(reply_bound);
        reserve_group_reads(
            &mut self.wire,
            &mut self.sampling,
            baud,
            members,
            reply_bound,
            [
                control::MODE_SETTINGS_WIDTH,
                FEEDBACK_WIDTH,
                control::MAX_FLEET_READ_WIDTH,
            ],
        );
    }
}

fn reserve_group_reads<const N: usize>(
    wire: &mut Duration,
    sampling: &mut Duration,
    baud: u32,
    members: usize,
    reply_bound: Duration,
    widths: [usize; N],
) {
    for width in widths {
        if members > 1 {
            // A group read must reserve its window to send. A successful reply may end early.
            *sampling = (*sampling).max(wire.saturating_add(reply_bound));
        }
        *wire = wire.saturating_add(group_read_wire_time(baud, members, width));
    }
    *sampling = (*sampling).max(*wire);
}

#[cfg(test)]
mod timing_tests {
    use super::*;

    #[test]
    fn audited_group_cost_reserves_a_reply_window_after_the_prior_wire_time() {
        let mut timing = AuditedReadTiming::default();
        timing.include_group(1_000_000, 12, Duration::from_millis(12));
        assert_eq!(timing.wire, Duration::from_millis(9));
        assert_eq!(timing.sampling, Duration::from_micros(17_800));
        assert_eq!(timing.write_replies, Duration::from_millis(12));

        timing.include_group(1_000_000, 5, Duration::from_millis(3));
        assert_eq!(timing.wire, Duration::from_micros(12_890));
        assert_eq!(timing.sampling, Duration::from_micros(17_800));
        assert_eq!(timing.write_replies, Duration::from_millis(15));
    }

    #[test]
    fn unicast_uses_its_smaller_request_and_can_clip_the_last_reply_window() {
        let mut timing = AuditedReadTiming::default();
        timing.include_group(1_000_000, 1, Duration::from_millis(12));
        assert_eq!(timing.wire, Duration::from_micros(940));
        assert_eq!(timing.sampling, timing.wire);
        assert_eq!(timing.write_replies, Duration::from_millis(12));
    }
}

type Registers<const N: usize> = ([u8; N], u8, Instant);

fn status_frame(bytes: &[u8], width: Option<usize>) -> io::Result<Option<&[u8]>> {
    if bytes.len() < 4 {
        return Ok(None);
    }
    let id = bytes[2];
    let len = usize::from(bytes[3]);
    if id > 253 || len < 2 || width.is_some_and(|width| len != width + 2) {
        return Err(invalid("incorrect status payload length"));
    }
    let end = len + 4;
    if bytes.len() < end {
        return Ok(None);
    }
    let frame = &bytes[..end];
    if frame[2..].iter().copied().fold(0u8, u8::wrapping_add) != 255 {
        return Err(invalid("invalid HD1910 status checksum"));
    }
    Ok(Some(frame))
}

fn next_reply<const N: usize>(
    pending: &mut Vec<u8>,
    expected: impl Fn(u8) -> bool,
) -> Option<(u8, io::Result<Option<Registers<N>>>)> {
    let Some(start) = pending.windows(2).position(|w| w == [255, 255]) else {
        let trailing = pending.last() == Some(&255);
        pending.clear();
        if trailing {
            pending.push(255);
        }
        return None;
    };
    pending.drain(..start);
    if pending.len() < 4 {
        return None;
    }
    let id = pending[2];
    let matched = expected(id);
    let frame = match status_frame(pending, matched.then_some(N)) {
        Ok(frame) => frame?,
        Err(error) => {
            pending.drain(..1);
            return Some((id, Err(error)));
        }
    };
    let reply = matched.then(|| {
        (
            frame[5..frame.len() - 1].try_into().unwrap(),
            frame[4],
            Instant::now(),
        )
    });
    let end = frame.len();
    pending.drain(..end);
    Some((id, Ok(reply)))
}

fn reply_fault(error: io::Error) -> Fault {
    let kind = match error.kind() {
        io::ErrorKind::TimedOut => FaultKind::Missing,
        io::ErrorKind::InvalidData => FaultKind::Protocol,
        _ => FaultKind::Transport,
    };
    Fault {
        kind,
        detail: error.to_string(),
    }
}

fn control_error(fault: Fault) -> io::Error {
    let kind = match fault.kind {
        FaultKind::Missing | FaultKind::NotSampled => io::ErrorKind::TimedOut,
        FaultKind::Protocol => io::ErrorKind::InvalidData,
        _ => io::ErrorKind::Other,
    };
    io::Error::new(kind, fault.detail)
}

#[derive(Debug)]
pub struct Feedback {
    pub joint: joint::Feedback,
    /// Registers 56 through 70 in wire order. Device status includes register 65.
    pub registers: [u8; 15],
    pub torque_reply_status: u8,
    pub feedback_reply_status: u8,
    pub position_counts: i32,
    pub phase_current_a: f64,
    pub supply_voltage_v: f64,
    pub temperature_c: u8,
}

fn valid_calibration(cal: &Calibration) -> bool {
    cal.raw_zero <= 4095
        && matches!(cal.direction, -1 | 1)
        && cal.min_rad.is_finite()
        && cal.max_rad.is_finite()
        && cal.min_rad < cal.max_rad
}

fn radians(cal: &Encoder, raw: i32) -> f64 {
    f64::from(cal.direction) * f64::from(raw - i32::from(cal.raw_zero)) * std::f64::consts::TAU
        / 4096.0
}

#[derive(Debug)]
pub struct BusConfig {
    pub endpoint: PathBuf,
    pub baud: u32,
    pub transfer_timeout: Duration,
    pub read_groups: Vec<ReadGroup>,
    /// Paired write qualification. None opens the endpoint for observation.
    pub write_profile: Option<WriteProfile>,
}

#[derive(Debug)]
pub struct ReadGroup {
    pub motors: Vec<Motor>,
    /// Qualified request and reply bound for this ordered group.
    pub reply_bound: Duration,
}

fn validate_buses(buses: &[BusConfig]) -> io::Result<()> {
    let bad = |detail: String| io::Error::new(io::ErrorKind::InvalidInput, detail);
    if buses.is_empty() {
        return Err(bad("HD1910 buses must not be empty".into()));
    }
    let mut ids = BTreeMap::new();
    let mut names = BTreeSet::new();
    let mut endpoints = BTreeSet::new();
    for (i, bus) in buses.iter().enumerate() {
        if bus.endpoint.as_os_str().is_empty() || !endpoints.insert(&bus.endpoint) {
            return Err(bad(format!(
                "HD1910 buses[{i}].endpoint is empty or duplicated"
            )));
        }
        Serial::validate_baud(bus.baud)
            .map_err(|error| bad(format!("HD1910 buses[{i}].baud: {error}")))?;
        if bus.transfer_timeout.is_zero()
            || Instant::now().checked_add(bus.transfer_timeout).is_none()
        {
            return Err(bad(format!(
                "HD1910 buses[{i}].transfer_timeout must be positive and fit the monotonic clock"
            )));
        }
        if bus.read_groups.is_empty() {
            return Err(bad(format!(
                "HD1910 buses[{i}].read_groups must not be empty"
            )));
        }
        let writable = bus.write_profile.is_some();
        let mut motor_count = 0;
        for (j, group) in bus.read_groups.iter().enumerate() {
            let group_path = format!("buses[{i}].read_groups[{j}]");
            // The length byte counts the instruction, address, width and checksum.
            if !(1..=usize::from(u8::MAX) - 4).contains(&group.motors.len()) {
                return Err(bad(format!(
                    "HD1910 {group_path}.motors is empty or exceeds the protocol frame"
                )));
            }
            if group.reply_bound.is_zero() || group.reply_bound > bus.transfer_timeout {
                return Err(bad(format!(
                    "HD1910 {group_path}.reply_bound must be positive and within transfer_timeout"
                )));
            }
            let members = group.motors.len();
            motor_count += members;
            let width = if writable {
                control::MAX_FLEET_READ_WIDTH
            } else {
                FEEDBACK_WIDTH
            };
            let wire_floor = group_read_wire_time(bus.baud, members, width);
            if group.reply_bound < wire_floor {
                return Err(bad(format!(
                    "HD1910 {group_path}.reply_bound {:?} is below the 8N1 wire minimum {wire_floor:?} for the feedback block",
                    group.reply_bound
                )));
            }
            for (k, motor) in group.motors.iter().enumerate() {
                let path = format!("{group_path}.motors[{k}]");
                if motor.id > 253 {
                    return Err(bad(format!("HD1910 {path}.id is reserved")));
                }
                if let Some(previous) = ids.insert(motor.id, path.clone()) {
                    return Err(bad(format!(
                        "duplicate HD1910 ID {} at {previous}.id and {path}.id",
                        motor.id
                    )));
                }
                if motor.joint.trim().is_empty() || !names.insert(&motor.joint) {
                    return Err(bad(format!("HD1910 {path}.joint is empty or duplicated")));
                }
                if motor
                    .calibration
                    .as_ref()
                    .is_some_and(|cal| !valid_calibration(cal))
                {
                    return Err(bad(format!("HD1910 {path}.calibration is invalid")));
                }
                if writable && motor.calibration.is_none() {
                    return Err(bad(format!(
                        "HD1910 {path}.calibration is required on a writable bus"
                    )));
                }
                if let Some(limits) = motor.control_limits_rad {
                    let calibration = motor.calibration.as_ref().ok_or_else(|| {
                        bad(format!(
                            "HD1910 {path}.control_limits_rad requires calibration"
                        ))
                    })?;
                    calibration
                        .validate_control_limits(limits)
                        .map_err(|error| bad(format!("HD1910 joint {}: {error}", motor.joint)))?;
                }
                match (writable, &motor.write_limits) {
                    (true, None) => {
                        return Err(bad(format!(
                            "HD1910 {path}.write_limits are required on a writable bus"
                        )));
                    }
                    (false, Some(_)) => {
                        return Err(bad(format!(
                            "HD1910 {path}.write_limits require a bus write_profile"
                        )));
                    }
                    (true, Some(limits))
                        if !(1..=2047).contains(&limits.max_current_counts)
                            || !(1..=32767).contains(&limits.max_speed_counts) =>
                    {
                        return Err(bad(format!(
                            "HD1910 {path}.write_limits exceed the register range"
                        )));
                    }
                    _ => {}
                }
            }
        }
        if let Some(profile) = &bus.write_profile {
            profile
                .validate(bus.baud, bus.transfer_timeout, motor_count)
                .map_err(|error| bad(format!("HD1910 buses[{i}].{error}")))?;
        }
    }
    Ok(())
}

fn signed(lo: u8, hi: u8) -> i32 {
    let raw = u16::from_le_bytes([lo, hi]);
    let magnitude = i32::from(raw & 0x7fff);
    if raw & 0x8000 == 0 {
        magnitude
    } else {
        -magnitude
    }
}

struct ReceiveWindow {
    until: Instant,
    tail: Option<ReceiveTail>,
}

struct ReceiveTail {
    width: usize,
    remaining: Vec<u8>,
    bytes: Vec<u8>,
}

/// A read-only HD1910 endpoint for feedback and device diagnostics.
/// Use [Fleet] to control an assembly, including a single bus.
pub struct Hd1910 {
    port: Serial,
    binding: BusBinding,
    write_profile: Option<WriteProfile>,
    // Protocol 1 responses do not echo the register or a transaction number.
    // A lost response invalidates further exchanges with that ID on this binding.
    ambiguous: BTreeMap<u8, usize>,
    association_fault: Option<Fault>,
    receive_window: Option<ReceiveWindow>,
    truncated_output: bool,
    frame_gate: Option<fleet::FrameGate>,
}

fn packet(id: u8, instruction: u8, parameters: &[u8]) -> Vec<u8> {
    let mut out = vec![0xff, 0xff, id, (parameters.len() + 2) as u8, instruction];
    out.extend_from_slice(parameters);
    out.push(!out[2..].iter().copied().fold(0u8, u8::wrapping_add));
    out
}

impl Hd1910 {
    pub fn open(config: BusConfig, deadline: Instant) -> io::Result<Self> {
        if config.write_profile.is_some() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "HD1910 write_profile requires Fleet::open",
            ));
        }
        validate_buses(std::slice::from_ref(&config))?;
        Self::open_validated(config, deadline)
    }

    fn open_validated(config: BusConfig, deadline: Instant) -> io::Result<Self> {
        if Instant::now() >= deadline {
            return Err(io::ErrorKind::TimedOut.into());
        }
        let port = Serial::open(&config.endpoint, config.baud)?;
        let mut bus = Self {
            binding: BusBinding {
                endpoint: config.endpoint,
                device_number: port.device_number()?,
                baud: config.baud,
                transfer_timeout: config.transfer_timeout,
                joint_binding: Arc::new(joint::Binding { joints: vec![] }),
                joint_range: 0..0,
                motors: vec![],
                read_groups: vec![],
            },
            write_profile: None,
            port,
            ambiguous: BTreeMap::new(),
            association_fault: None,
            receive_window: None,
            truncated_output: false,
            frame_gate: None,
        };
        for group in config.read_groups {
            let start = bus.binding.motors.len();
            for motor in group.motors {
                let identity = bus.identify(motor.id, deadline);
                let position_limits_rad =
                    motor.calibration.as_ref().map(|c| [c.min_rad, c.max_rad]);
                let encoder = motor.calibration.as_ref().map(Encoder::from);
                Arc::make_mut(&mut bus.binding.joint_binding)
                    .joints
                    .push(Joint {
                        id: motor.id,
                        name: motor.joint,
                        position_limits_rad,
                        identified: identity.is_ok(),
                    });
                bus.binding.motors.push(MotorBinding {
                    identity,
                    encoder,
                    control_limits_rad: motor.control_limits_rad,
                    write_limits: motor.write_limits,
                });
            }
            bus.binding
                .read_groups
                .push((start..bus.binding.motors.len(), group.reply_bound));
        }
        bus.binding.joint_range.end = bus.binding.motors.len();
        if config.write_profile.is_some()
            && bus.binding.joints().iter().any(|joint| !joint.identified)
        {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                "HD1910 write_profile requires every configured device to be identified",
            ));
        }
        bus.write_profile = config.write_profile;
        Ok(bus)
    }

    /// Endpoint metadata and original identification replies for the configured fleet.
    pub fn discovery(&self) -> &BusBinding {
        &self.binding
    }

    fn identify(&mut self, id: u8, deadline: Instant) -> Result<Identity, Fault> {
        Self::decode_identity(id, self.registers::<6>(id, 0, deadline)?)
    }

    fn decode_identity(
        id: u8,
        (bytes, status, observed_at): Registers<6>,
    ) -> Result<Identity, Fault> {
        if bytes[..4] != [3, 46, 0, 10] || bytes[5] != id {
            return Err(Fault {
                kind: FaultKind::Binding,
                detail: format!("unexpected identity for ID {id}: {bytes:02x?}"),
            });
        }
        Ok(Identity {
            model: bytes[3],
            firmware: (bytes[0], bytes[1]),
            status,
            observed_at,
        })
    }

    fn send_frame(
        &mut self,
        frame: &[u8],
        end: Instant,
        transmission: &mut Transmission,
    ) -> io::Result<()> {
        if let Some(fault) = &self.association_fault {
            return Err(control_error(fault.clone()));
        }
        if self.truncated_output {
            return Err(invalid(
                "partial outgoing frame; isolate and rebind a quiescent bus",
            ));
        }
        if Instant::now() >= end {
            return Err(io::ErrorKind::TimedOut.into());
        }
        let frame_gate = self.frame_gate.clone();
        if let Some(gate) = &frame_gate {
            gate.admit()?;
        }
        if let Some(window) = &self.receive_window
            && window.until > Instant::now()
            && (frame_gate.is_some() || window.until >= end)
        {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "HD1910 reply window has not closed",
            ));
        }
        self.finish_receive_tail()?;
        if let Some(window) = &self.receive_window {
            Serial::wait_quiet_until(window.until)?;
        }
        let mut unowned_input = false;
        let result = self
            .port
            .write_counted_with(frame, end, None, |mut file, bytes, first| {
                // Check after write readiness. Input may arrive while the tty
                // is blocked, and must not be assigned to this new frame.
                if first && Serial::queued_input_on(file)? != 0 {
                    unowned_input = true;
                    return Err(invalid("input outside the qualified reply window"));
                }
                if Instant::now() >= end {
                    return Err(io::ErrorKind::TimedOut.into());
                }
                if let Some(gate) = &frame_gate {
                    // Protection runs after an admitted syscall on this bus.
                    gate.admit()?;
                }
                file.write(bytes)
            });
        if unowned_input {
            return Err(
                self.quarantine_receive(invalid("input outside the qualified reply window"))
            );
        }
        match result {
            Ok(()) => {
                self.receive_window = None;
                *transmission = Transmission::Sent;
                Ok(())
            }
            Err((count, error)) => {
                if count != 0 {
                    self.truncated_output = true;
                    *transmission = Transmission::PartialOrUnknown;
                }
                Err(error)
            }
        }
    }

    fn transfer_deadline(&self, deadline: Instant) -> Instant {
        Instant::now()
            .checked_add(self.binding.transfer_timeout)
            .map_or(deadline, |limit| deadline.min(limit))
    }

    fn quarantine_receive(&mut self, error: io::Error) -> io::Error {
        let kind = error.kind();
        let detail =
            format!("HD1910 bus quarantined after reply window: {error}; rebind a quiescent bus");
        self.association_fault = Some(reply_fault(io::Error::new(kind, detail.clone())));
        io::Error::new(kind, detail)
    }

    fn quarantine_unowned_reply(&mut self, id: u8) -> io::Error {
        self.quarantine_receive(invalid(&format!("unrequested ID {id} in HD1910 reply")))
    }

    fn finish_receive_tail(&mut self) -> io::Result<()> {
        let Some(window) = &mut self.receive_window else {
            return Ok(());
        };
        let until = window.until;
        let Some(ReceiveTail {
            width,
            mut remaining,
            mut bytes,
        }) = window.tail.take()
        else {
            return Ok(());
        };
        let result =
            (|| {
                let mut chunk = [0; 128];
                loop {
                    while !bytes.is_empty() {
                        if ![255, 255].starts_with(&bytes[..bytes.len().min(2)]) {
                            return Err(invalid("unframed data while completing the prior reply"));
                        }
                        let Some(frame) = status_frame(&bytes, Some(width))? else {
                            break;
                        };
                        let slot = remaining.iter().position(|&id| id == frame[2]).ok_or_else(
                            || {
                                invalid(
                                    "unexpected or duplicate ID while completing the prior reply",
                                )
                            },
                        )?;
                        remaining.swap_remove(slot);
                        let length = frame.len();
                        bytes.drain(..length);
                    }
                    let count = match self.port.read_some(&mut chunk, until) {
                        Ok(count) if Instant::now() < until => count,
                        Ok(_) => return Err(invalid("input outside the qualified reply window")),
                        Err(error) if error.kind() == io::ErrorKind::TimedOut => break,
                        Err(error) => return Err(error),
                    };
                    bytes.extend_from_slice(&chunk[..count]);
                }
                if !bytes.is_empty() {
                    return Err(invalid(
                        "incomplete frame at the end of the qualified reply window",
                    ));
                }
                Ok(())
            })();
        result.map_err(|error| self.quarantine_receive(error))
    }

    fn registers<const N: usize>(
        &mut self,
        id: u8,
        address: u8,
        deadline: Instant,
    ) -> Result<Registers<N>, Fault> {
        self.registers_scoped(id, address, self.binding.transfer_timeout, deadline, false)
    }

    fn registers_scoped<const N: usize>(
        &mut self,
        id: u8,
        address: u8,
        bound: Duration,
        deadline: Instant,
        protection: bool,
    ) -> Result<Registers<N>, Fault> {
        if let Some(error) = &self.association_fault {
            return Err(error.clone());
        }
        if self
            .ambiguous
            .get(&id)
            .is_some_and(|&width| !protection || width == N)
        {
            return Err(reply_fault(invalid(
                "response association lost; rebind a quiescent bus",
            )));
        }
        let reply_end = self.request(
            &packet(id, 2, &[address, N as u8]),
            address,
            bound,
            deadline,
        )?;
        let qualified_end = self.receive_window.as_ref().unwrap().until;
        let clipped = qualified_end > reply_end;
        let mut bytes = Vec::new();
        let received = self.reply::<N>(id, reply_end, &mut bytes);
        if let Some(fault) = &self.association_fault {
            return Err(fault.clone());
        }
        let received_late = received.as_ref().is_ok_and(|reply| reply.2 >= reply_end);
        if received
            .as_ref()
            .is_ok_and(|reply| reply.2 >= qualified_end)
        {
            self.ambiguous.insert(id, N);
            return Err(reply_fault(self.quarantine_receive(invalid(
                "input outside the qualified reply window",
            ))));
        }
        if received.is_ok() && !bytes.is_empty() {
            self.ambiguous.insert(id, N);
            return Err(reply_fault(self.quarantine_receive(invalid(
                "unattributed data after the HD1910 unicast reply",
            ))));
        }
        let result = received
            .and_then(|reply| {
                if received_late {
                    Err(io::ErrorKind::TimedOut.into())
                } else {
                    Ok(reply)
                }
            })
            .map_err(|error| {
                self.ambiguous.insert(id, N);
                reply_fault(error)
            });
        if result.is_ok() {
            self.receive_window = None;
        } else if clipped
            && result
                .as_ref()
                .is_err_and(|fault| fault.kind != FaultKind::Transport)
        {
            self.receive_window.as_mut().unwrap().tail = Some(ReceiveTail {
                width: N,
                remaining: if received_late { Vec::new() } else { vec![id] },
                bytes,
            });
        } else if !bytes.is_empty() && self.frame_gate.is_some() {
            return Err(reply_fault(self.quarantine_receive(invalid(
                "incomplete frame at the end of the HD1910 unicast window",
            ))));
        }
        result
    }

    fn request(
        &mut self,
        frame: &[u8],
        address: u8,
        bound: Duration,
        deadline: Instant,
    ) -> Result<Instant, Fault> {
        let mut transmission = Transmission::NotSent;
        let send_end = deadline.min(Instant::now() + bound);
        self.send_frame(frame, send_end, &mut transmission)
            .map_err(|error| {
                self.association_fault.clone().unwrap_or_else(|| Fault {
                    kind: if transmission == Transmission::NotSent
                        && error.kind() == io::ErrorKind::TimedOut
                    {
                        FaultKind::NotSampled
                    } else {
                        FaultKind::Transport
                    },
                    detail: format!("register {address} request {transmission:?}: {error}"),
                })
            })?;
        // Anchor the qualified receive window after handing this frame to the
        // tty. Preserve its end even when the caller has less time to listen.
        let quiet = Instant::now() + bound;
        self.receive_window = Some(ReceiveWindow {
            until: quiet,
            tail: None,
        });
        Ok(deadline.min(quiet))
    }

    fn reply<const N: usize>(
        &mut self,
        id: u8,
        deadline: Instant,
        pending: &mut Vec<u8>,
    ) -> io::Result<Registers<N>> {
        let mut chunk = [0; 64];
        let mut damaged = None;
        loop {
            let n = match self.port.read_some(&mut chunk, deadline) {
                Err(e) if e.kind() == io::ErrorKind::TimedOut => return Err(damaged.unwrap_or(e)),
                result => result?,
            };
            pending.extend_from_slice(&chunk[..n]);
            while let Some((frame_id, reply)) = next_reply::<N>(pending, |value| value == id) {
                match reply {
                    Ok(Some(reply)) => return Ok(reply),
                    Ok(None) => return Err(self.quarantine_unowned_reply(frame_id)),
                    Err(error) if frame_id == id => damaged = Some(error),
                    Err(_) => {}
                }
            }
        }
    }

    fn group_registers<const N: usize>(
        &mut self,
        ids: &[u8],
        address: u8,
        bound: Duration,
        deadline: Instant,
    ) -> Vec<Result<Registers<N>, Fault>> {
        if let Some(error) = &self.association_fault {
            return vec![Err(error.clone()); ids.len()];
        }
        if let &[id] = ids {
            return vec![self.registers_scoped(id, address, bound, deadline, false)];
        }
        if deadline.saturating_duration_since(Instant::now()) < bound {
            return vec![
                Err(Fault {
                    kind: FaultKind::NotSampled,
                    detail: format!(
                        "register {address} group request has insufficient reply budget"
                    ),
                });
                ids.len()
            ];
        }
        if ids.iter().any(|id| self.ambiguous.contains_key(id)) {
            // A healthy member gets its own qualified window. The original
            // cycle deadline still bounds the whole fallback scan.
            return ids
                .iter()
                .map(|&id| self.registers_scoped(id, address, bound, deadline, false))
                .collect();
        }
        let mut parameters = Vec::with_capacity(ids.len() + 2);
        parameters.extend([address, N as u8]);
        parameters.extend(ids);
        let deadline = match self.request(&packet(254, 0x82, &parameters), address, bound, deadline)
        {
            Ok(deadline) => deadline,
            Err(error) => return vec![Err(error); ids.len()],
        };
        let qualified_end = self.receive_window.as_ref().unwrap().until;
        let mut replies = vec![None; ids.len()];
        let mut successful = 0;
        let mut pending = Vec::new();
        let mut chunk = [0; 128];
        let mut unexpected = None;
        let failure = loop {
            let n = match self.port.read_some(&mut chunk, deadline) {
                Ok(n) => n,
                Err(error) => break reply_fault(error),
            };
            pending.extend_from_slice(&chunk[..n]);
            while let Some((id, reply)) = next_reply::<N>(&mut pending, |id| ids.contains(&id)) {
                let Some(slot) = ids.iter().position(|expected| *expected == id) else {
                    if reply.is_ok() {
                        let error = self.quarantine_unowned_reply(id);
                        return vec![Err(reply_fault(error)); ids.len()];
                    }
                    continue;
                };
                match reply {
                    Ok(Some(value)) if value.2 >= qualified_end => {
                        unexpected = Some(reply_fault(invalid(
                            "input outside the qualified reply window",
                        )));
                    }
                    Ok(Some(value)) if replies[slot].is_none() => {
                        successful += usize::from(value.2 < deadline);
                        replies[slot] = Some(Ok(value));
                    }
                    Ok(Some(_)) => {
                        if let Some(Ok(previous)) = &replies[slot] {
                            successful -= usize::from(previous.2 < deadline);
                            replies[slot] =
                                Some(Err(reply_fault(invalid("duplicate HD1910 group reply"))));
                        }
                    }
                    Err(error) if replies[slot].is_none() => {
                        replies[slot] = Some(Err(reply_fault(error)))
                    }
                    _ => {}
                }
            }
            if successful == ids.len() {
                if unexpected.is_none() && pending.is_empty() {
                    self.receive_window = None;
                    return replies.into_iter().map(Option::unwrap).collect();
                }
                // A damaged exchange must drain to its qualified response bound
                // before an ordinary exchange can start on this endpoint.
                unexpected = Some(reply_fault(invalid(
                    "unattributed data in HD1910 group reply",
                )));
            }
        };
        let clipped = qualified_end > deadline;
        if !clipped && !pending.is_empty() {
            unexpected = Some(reply_fault(invalid(
                "incomplete frame at the end of the HD1910 group window",
            )));
        }
        if unexpected.is_some() || failure.kind == FaultKind::Transport {
            let mut error = unexpected.unwrap_or(failure);
            error.detail = format!(
                "HD1910 bus quarantined after group exchange: {}; rebind a quiescent bus",
                error.detail
            );
            self.association_fault = Some(error.clone());
            return vec![Err(error); ids.len()];
        }
        if clipped {
            self.receive_window.as_mut().unwrap().tail = Some(ReceiveTail {
                width: N,
                remaining: ids
                    .iter()
                    .zip(&replies)
                    .filter_map(|(&id, reply)| (!matches!(reply, Some(Ok(_)))).then_some(id))
                    .collect(),
                bytes: pending,
            });
        }
        ids.iter()
            .zip(replies)
            .map(|(&id, reply)| {
                let result = match reply {
                    Some(Ok(value)) if value.2 >= deadline => Err(failure.clone()),
                    Some(result) => result,
                    None => Err(failure.clone()),
                };
                if result.is_err() {
                    self.ambiguous.insert(id, N);
                }
                result
            })
            .collect()
    }

    fn identification(&self, index: usize) -> Result<(), Fault> {
        self.binding.motors[index]
            .identity
            .as_ref()
            .map(|_| ())
            .map_err(Clone::clone)
    }

    fn read_group_feedback(
        &mut self,
        indices: impl Iterator<Item = usize>,
        ids: &[u8],
        torque: Vec<Result<Registers<1>, Fault>>,
        bound: Duration,
        deadline: Instant,
    ) -> impl Iterator<Item = (u8, Result<Feedback, Fault>)> {
        let dynamic = torque.iter().any(Result::is_ok).then(|| {
            self.group_registers::<FEEDBACK_WIDTH>(ids, FEEDBACK_REGISTER, bound, deadline)
        });
        ids.iter()
            .copied()
            .zip(torque)
            .zip(indices)
            .enumerate()
            .map(move |(index, ((id, torque), local))| {
                let sample = torque.and_then(|torque| {
                    let feedback = dynamic.as_ref().unwrap()[index].clone()?;
                    self.decode_feedback(local, torque, feedback)
                });
                (id, sample)
            })
    }

    fn decode_feedback(
        &self,
        index: usize,
        ([torque], torque_alarm, torque_observed_at): Registers<1>,
        (registers, alarm, received_at): Registers<FEEDBACK_WIDTH>,
    ) -> Result<Feedback, Fault> {
        if torque > 1 {
            return Err(reply_fault(invalid("invalid torque state")));
        }
        let count = signed(registers[0], registers[1]);
        let calibration = self.binding.motors[index].encoder.as_ref();
        let position_rad = calibration
            .filter(|_| (0..=4095).contains(&count))
            .map(|cal| radians(cal, count));
        let speed_counts = signed(registers[2], registers[3]);
        let velocity_rad_per_s = calibration.map(|cal| {
            f64::from(cal.direction) * f64::from(speed_counts) * 0.732 * std::f64::consts::TAU
                / 60.0
        });
        Ok(Feedback {
            joint: joint::Feedback {
                torque_enabled: torque == 1,
                alarm: torque_alarm != 0 || alarm != 0 || registers[9] != 0,
                first_observed_at: torque_observed_at,
                last_observed_at: received_at,
                position_rad,
                velocity_rad_per_s,
            },
            registers,
            torque_reply_status: torque_alarm,
            feedback_reply_status: alarm,
            position_counts: count,
            phase_current_a: f64::from(signed(registers[13], registers[14])) * 0.0065,
            supply_voltage_v: f64::from(registers[6]) * 0.1,
            temperature_c: registers[7],
        })
    }
    /// Read the same joint samples with the device-specific reply evidence.
    pub fn read_diagnostics(&mut self, deadline: Instant) -> joint::Batch<Feedback> {
        self.sample(deadline, |feedback| feedback)
    }

    fn read_samples<T>(
        &mut self,
        deadline: Instant,
        project: impl Fn(Feedback) -> T,
    ) -> Vec<(u8, Result<T, Fault>)> {
        let binding = Arc::clone(&self.binding.joint_binding);
        let joints = &binding.joints[self.binding.joint_range.clone()];
        let mut samples = Vec::with_capacity(joints.len());
        for group in 0..self.binding.read_groups.len() {
            let (range, bound) = self.binding.read_groups[group].clone();
            let ids: Vec<_> = joints[range.clone()].iter().map(|joint| joint.id).collect();
            let identity: Vec<_> = range
                .clone()
                .map(|index| self.identification(index))
                .collect();
            if identity.iter().any(Result::is_err) {
                samples.extend(ids.into_iter().zip(identity.into_iter().map(|result| {
                    Err(result.err().unwrap_or_else(|| Fault {
                        kind: FaultKind::NotSampled,
                        detail: "read group contains an unidentified motor".into(),
                    }))
                })));
                continue;
            }
            let torque =
                self.group_registers::<TORQUE_WIDTH>(&ids, TORQUE_REGISTER, bound, deadline);
            samples.extend(
                self.read_group_feedback(range, &ids, torque, bound, deadline)
                    .map(|(id, result)| (id, result.map(&project))),
            );
        }
        samples
    }

    fn sample<T>(&mut self, deadline: Instant, project: impl Fn(Feedback) -> T) -> joint::Batch<T> {
        let started_at = Instant::now();
        let binding = Arc::clone(&self.binding.joint_binding);
        let samples = self.read_samples(deadline, project);
        joint::Batch {
            binding,
            started_at,
            finished_at: Instant::now(),
            samples,
            synchronized: false,
        }
    }
}

impl HardwareBackend for Hd1910 {
    type Capabilities = joint::Binding;
    type Observation = joint::Batch;

    fn capabilities(&self) -> &joint::Binding {
        &self.binding.joint_binding
    }

    fn read(&mut self, deadline: Instant) -> io::Result<joint::Batch> {
        Ok(self.sample(deadline, |feedback| feedback.joint))
    }
}
