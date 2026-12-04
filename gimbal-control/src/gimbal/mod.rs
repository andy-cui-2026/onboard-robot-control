// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Camera gimbal over Linux USB CDC. Enumeration reads host descriptors only.
//! Acquire negotiates a new V2 session and stops the device. While a motion
//! command remains valid, qualify the caller's service loop with
//! `Control::service_timing` and use `read` to service the heartbeat.
//! A stalled caller allows the device watchdog to stop the motors.
//! Revocation waits for a correlated STOP ACK and layout-2 status. These
//! establish the MCU's stopped state and cleared references. V2 status does
//! not provide physical torque readback or prove mechanical standstill.
//! After transport loss, acquire verifies USB identity and a fresh stopped
//! session. This leaves prior unknown transactions attached to their old nonce.

mod body;
pub use body::BodyConfig;
use body::{Clock, now_ns};
mod usb;
mod wire;

use onboard_hardware_sdk::gimbal::{
    BodyControl, BodyJointFeedback, BodyJointTarget, BodySample, Command, Control, Fence,
    GimbalAttitude, GimbalStatus, HeartbeatWindow, Hello, PitchReference, ServiceTiming,
    UsbIdentity,
};
use usb::verify_endpoint;
use wire::{Decoder, Frame};

use onboard_hardware_sdk::{
    Adoption, CommandBackend, HardwareBackend, Receipt, Transaction, Transmission,
};
use onboard_robot_control_board_io::invalid;
use onboard_robot_control_board_io::serial::{Serial, SerialInterrupt};
use onboard_robot_control_board_io::transactions::{Transactions, new_generation};
use std::collections::{HashMap, VecDeque};
use std::io;
use std::num::NonZeroUsize;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

pub struct GimbalConfig {
    pub endpoint: PathBuf,
    pub baud: u32,
    pub usb: UsbIdentity,
    /// Qualified base orientation source and its mounting.
    pub body: Option<BodyConfig>,
    /// Firmware version from the paired assembly manifest.
    pub firmware: String,
    pub watchdog_ms: u32,
    /// Paired upper bound from final host write to device application,
    /// including transport, firmware scheduling and watchdog clock error.
    pub adoption_bound: Duration,
    /// Host budget for collecting an ACK after sending a command.
    pub ack_wait: Duration,
    /// Lifetime receipts, including one slot reserved for a new explicit STOP.
    pub receipt_capacity: NonZeroUsize,
}

impl GimbalConfig {
    pub(crate) fn qualify(&self) -> io::Result<()> {
        Serial::validate_baud(self.baud)?;
        if let Some(body) = self.body {
            body.validate()?;
            if Duration::from_millis(u64::from(body.maximum_age_ms)) <= self.adoption_bound {
                return Err(invalid(
                    "G474 body maximum age must exceed the qualified adoption bound",
                ));
            }
        }
        if self.ack_wait.is_zero() || Instant::now().checked_add(self.ack_wait).is_none() {
            return Err(invalid(
                "G474 ack_wait must be a positive representable duration",
            ));
        }
        if self.receipt_capacity.get() < 2 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "G474 receipt_capacity must cover motion and a reserved STOP",
            ));
        }
        if self.adoption_bound.is_zero()
            || self.adoption_bound >= self.watchdog().saturating_sub(HEARTBEAT)
            || !(100..=1000).contains(&self.watchdog_ms)
            || self.firmware.is_empty()
            || self.firmware.len() >= 40
            || self.firmware.contains('\0')
        {
            return Err(invalid("invalid assembly firmware version or watchdog"));
        }
        Ok(())
    }

    fn watchdog(&self) -> Duration {
        Duration::from_millis(u64::from(self.watchdog_ms))
    }

    fn service_window(&self) -> Duration {
        HEARTBEAT.min(self.watchdog() - self.adoption_bound - HEARTBEAT)
    }
}

fn valid_angle(degrees: f32) -> bool {
    (-120.0..=120.0).contains(&degrees)
}

pub(crate) fn qualify_body_report_age(
    max_report_age: Duration,
    adoption_bound: Duration,
) -> io::Result<()> {
    if max_report_age <= adoption_bound || Instant::now().checked_add(max_report_age).is_none() {
        return Err(invalid(
            "G474 maximum body report age must exceed the adoption bound and fit the monotonic clock",
        ));
    }
    Ok(())
}

fn command_payload(
    command: Command,
    watchdog: u32,
    feedback: Option<BodyJointFeedback>,
) -> io::Result<Vec<u8>> {
    let (kind, yaw, pitch, roll) = match command {
        Command::Stop => {
            let mut bytes = vec![1, 0, 0, 0, 0, 0];
            bytes.extend_from_slice(&watchdog.to_le_bytes());
            return Ok(bytes);
        }
        Command::BindBody { .. } => {
            return Err(invalid("body reference requires its own V2 frame"));
        }
        Command::Calibrate => (12, 0.0, 0.0, None),
        Command::Relative { yaw, pitch } => (13, yaw, pitch, None),
        Command::Home => (14, 0.0, 0.0, None),
        Command::BodyJoint { target, .. } => {
            let mut joints = feedback.ok_or_else(|| invalid("missing G474 joint targets"))?;
            match target {
                BodyJointTarget::Yaw(v) => joints.yaw_target_deg = v,
                BodyJointTarget::Pitch(v) => joints.pitch_target_deg = v,
                BodyJointTarget::Roll(v) => joints.roll_target_deg = v,
            }
            (
                16,
                joints.yaw_target_deg,
                joints.pitch_target_deg,
                Some(joints.roll_target_deg),
            )
        }
    };
    if !valid_angle(yaw) || !valid_angle(pitch) || roll.is_some_and(|v| !valid_angle(v)) {
        return Err(invalid("invalid reference-relative gimbal angles"));
    }
    let mut bytes = vec![kind, 3];
    bytes.extend_from_slice(&yaw.to_le_bytes());
    bytes.extend_from_slice(&pitch.to_le_bytes());
    bytes.extend_from_slice(&watchdog.to_le_bytes());
    if let Some(roll) = roll {
        bytes.extend_from_slice(&roll.to_le_bytes());
    }
    Ok(bytes)
}

fn stale() -> io::Error {
    io::Error::new(io::ErrorKind::PermissionDenied, "inactive gimbal session")
}

fn timed_out() -> io::Error {
    io::Error::new(io::ErrorKind::TimedOut, "gimbal deadline expired")
}

fn state_valid(state: u8, axis: u8, mask: u8) -> bool {
    matches!(state, 0 | 4 | 5 | 6) && axis <= 3 && mask <= 3
}

fn u32le(bytes: &[u8]) -> u32 {
    u32::from_le_bytes(bytes[..4].try_into().expect("validated message length"))
}

const HEARTBEAT: Duration = Duration::from_millis(25);

struct PendingStop {
    seq: u32,
    ack: Option<u8>,
    stopped: bool,
}

enum ReadLimit {
    Until(Instant),
    Ordinary(Instant),
    Available(usize),
}

/// Close a single acquired G474 generation from another thread.
#[derive(Clone)]
pub struct GimbalFence(Arc<SerialInterrupt>);

impl GimbalFence {
    fn check_admission(&self) -> io::Result<()> {
        match self.0.check() {
            Err(error) if error.kind() == io::ErrorKind::Interrupted => Err(stale()),
            result => result,
        }
    }
}

impl Fence for GimbalFence {
    fn close(&self) -> io::Result<()> {
        self.0.close()
    }
}

fn parse_status(binding: &Arc<Hello>, frame: &Frame, arrival: Instant) -> io::Result<GimbalStatus> {
    let p = &frame.payload;
    let extended = p.len() == 280 && binding.supports_body_joints();
    if !(p.len() == 268 || extended) || !state_valid(p[0], p[1], p[2]) {
        return Err(invalid("invalid G474 dual status header"));
    }
    let channel = |index: usize| f32::from_bits(u32le(&p[12 + 4 * index..]));
    if channel(63) != 2.0 {
        return Err(invalid("unknown G474 status channel layout"));
    }
    let attitude = if channel(56) == 1.0 {
        let [yaw_deg, pitch_deg, yaw_rate_deg_per_s] = [52, 53, 54].map(channel);
        [yaw_deg, pitch_deg, yaw_rate_deg_per_s]
            .into_iter()
            .all(f32::is_finite)
            .then_some(GimbalAttitude {
                yaw_deg,
                pitch_deg,
                pitch_reference: if extended {
                    PitchReference::CommandCenter
                } else {
                    PitchReference::CalibrationAlignment
                },
                yaw_rate_deg_per_s,
            })
    } else {
        None
    };
    let body_joints = if extended {
        let [roll_deg, roll_rate_deg_per_s, roll_target_deg] = [64, 65, 66].map(channel);
        let yaw_target_deg = channel(50);
        let pitch_target_deg = channel(51);
        (p[..4] == [6, 3, 3, 0]
            && roll_deg.is_finite()
            && roll_rate_deg_per_s.is_finite()
            && attitude.is_some()
            && [yaw_target_deg, pitch_target_deg, roll_target_deg]
                .into_iter()
                .all(valid_angle))
        .then_some(BodyJointFeedback {
            yaw_target_deg,
            pitch_target_deg,
            roll_target_deg,
            roll_deg,
            roll_rate_deg_per_s,
            source_valid_until: arrival,
        })
    } else {
        None
    };
    Ok(GimbalStatus {
        binding: Arc::clone(binding),
        generation: frame.session,
        frame_sequence: frame.seq,
        received_at: arrival,
        state: p[0],
        active_axis: p[1],
        calibrated_mask: p[2],
        fault: p[3],
        uptime_ms: u32le(&p[4..]),
        last_request_sequence: u32le(&p[8..]),
        attitude,
        body_joints,
    })
}

fn stopped_after(status: &GimbalStatus, request: u32) -> bool {
    status.last_request_sequence == request
        && status.state == 0
        && status.active_axis == 0
        && status.calibrated_mask == 0
        && status.fault == 0
}

enum Event {
    Other,
    Status(GimbalStatus),
    TimeReply { stamp: u64, rx: u32, tx: u32 },
}

struct ActiveCommand {
    seq: u32,
    accepted: bool,
    last_sent: Instant,
    until: Instant,
}

struct Binding {
    source: u64,
    seq: u32,
    tx: Transaction,
    valid_until: Instant,
}

struct SentSample {
    sent_at: Instant,
    first_stamp: u64,
    source: u64,
    stamp: u64,
    tick: u32,
    valid_until: Instant,
}

impl Binding {
    fn applied(
        &self,
        payload: &[u8],
        last: &SentSample,
        config: BodyConfig,
        now: u64,
    ) -> Option<(u64, Duration)> {
        if payload.len() != 36
            || u32le(payload) != 1
            || payload[32..] != [2, 0, 0, 0]
            || u64::from_le_bytes(payload[4..12].try_into().ok()?) != self.source
            || u32le(&payload[20..]) != self.seq
            || last.source != self.source
        {
            return None;
        }
        let stamp = u64::from_le_bytes(payload[12..20].try_into().ok()?);
        if !(last.first_stamp..=last.stamp).contains(&stamp) {
            return None;
        }
        Some((stamp, config.remaining(stamp, u32le(&payload[28..]), now)?))
    }
}

struct Session {
    port: Serial,
    id: u64,
    fence: GimbalFence,
    outgoing: u32,
    incoming: u32,
    decoder: Decoder,
    frames: VecDeque<(Instant, Frame)>,
    outstanding: HashMap<u32, Transaction>,
    unconfirmed_stop: bool,
    latest_status: Option<GimbalStatus>,
    clock: Option<Clock>,
    reference: Option<Binding>,
    last_sample: Option<SentSample>,
    active: Option<ActiveCommand>,
    stop: Option<PendingStop>,
}

impl Session {
    fn new(port: Serial, id: u64) -> io::Result<Self> {
        Ok(Self {
            port,
            id,
            fence: GimbalFence(Arc::new(SerialInterrupt::new()?)),
            outgoing: 0,
            incoming: 0,
            decoder: Decoder::default(),
            frames: VecDeque::new(),
            outstanding: HashMap::new(),
            unconfirmed_stop: false,
            latest_status: None,
            clock: None,
            reference: None,
            last_sample: None,
            active: None,
            stop: None,
        })
    }

    fn heartbeat_window(&self, config: &GimbalConfig) -> Option<HeartbeatWindow> {
        let active = self.active.as_ref()?;
        let watchdog = config.watchdog();
        let due = active.last_sent + HEARTBEAT;
        let mut delivery = (active.until - watchdog).min(active.last_sent + watchdog);
        if let Some(end) = self.body_cutoff() {
            delivery = delivery.min(end);
        }
        let send_before = delivery.checked_sub(config.adoption_bound)?;
        (due < send_before).then_some(HeartbeatWindow { due, send_before })
    }

    fn body_cutoff(&self) -> Option<Instant> {
        let binding = self.reference.as_ref()?;
        let sample = self
            .last_sample
            .as_ref()
            .expect("binding has a sent sample");
        Some(binding.valid_until.min(sample.valid_until))
    }

    fn check_body_source(&self) -> io::Result<()> {
        if self.body_cutoff().is_some_and(|end| Instant::now() >= end) {
            self.fence.close()?;
            return Err(invalid(
                "G474 body source evidence expired; protection required",
            ));
        }
        Ok(())
    }

    fn next_seq(&mut self) -> io::Result<u32> {
        self.outgoing = self
            .outgoing
            .checked_add(1)
            .ok_or_else(|| io::Error::other("gimbal sequence exhausted"))?;
        Ok(self.outgoing)
    }

    fn record_ack(&mut self, transactions: &mut Transactions<Command>, p: &[u8], arrival: Instant) {
        let seq = u32le(p);
        if let Some(stop) = &mut self.stop
            && seq == stop.seq
        {
            stop.ack = Some(p[4]);
        }
        if let Some(tx) = self.outstanding.remove(&seq) {
            let (command, receipt) = transactions
                .command_and_receipt(tx)
                .expect("outstanding ACK has an original transaction");
            let stop = *command == Command::Stop;
            let accepted = p[4] == 1 || (stop && p[4] == 5);
            let binding = matches!(command, Command::BindBody { .. });
            receipt.adoption = if accepted && binding {
                // Only a matched ACTIVE report can establish reference adoption.
                Adoption::Unknown
            } else if accepted {
                Adoption::Adopted
            } else if stop && p[4] == 3 {
                // A stale STOP can stop the device while returning invalid input.
                Adoption::Unknown
            } else {
                Adoption::NotAdopted
            };
            if binding && !accepted && self.reference.as_ref().is_some_and(|r| r.seq == seq) {
                self.reference = None;
            }
            receipt.observed_at = arrival;
            receipt.evidence = format!(
                "V2 ACK request {seq}, result {}, state {}, axis {}, calibrated mask {}",
                p[4], p[5], p[6], p[7]
            );
            // The stale-STOP result cannot establish whether STOP executed.
            if stop && p[4] == 3 {
                self.unconfirmed_stop = true;
            }
            if self.active.as_ref().is_some_and(|v| v.seq == seq) {
                if accepted {
                    self.active.as_mut().unwrap().accepted = true;
                } else {
                    self.active = None;
                }
            }
        }
    }

    fn receive(&mut self, limit: &mut ReadLimit) -> io::Result<(Instant, Frame)> {
        Ok(self
            .receive_if(limit, |_| true)?
            .expect("any frame accepted"))
    }

    fn receive_if(
        &mut self,
        limit: &mut ReadLimit,
        accept: impl Fn(&Frame) -> bool,
    ) -> io::Result<Option<(Instant, Frame)>> {
        loop {
            if matches!(limit, ReadLimit::Ordinary(_)) {
                self.fence.0.check()?;
            }
            if matches!(limit, ReadLimit::Until(deadline) | ReadLimit::Ordinary(deadline) if Instant::now() >= *deadline)
            {
                return Err(timed_out());
            }
            if let Some((_, frame)) = self.frames.front() {
                if frame.session == self.id && frame.seq > self.incoming {
                    if !accept(frame) {
                        return Ok(None);
                    }
                    self.incoming = frame.seq;
                    return Ok(self.frames.pop_front());
                }
                self.frames.pop_front();
                continue;
            }
            let mut buf = [0; 512];
            let size = match limit {
                ReadLimit::Until(deadline) => self.port.read_some(&mut buf, *deadline)?,
                ReadLimit::Ordinary(deadline) => {
                    self.port
                        .read_interruptible(&mut buf, *deadline, &self.fence.0)?
                }
                ReadLimit::Available(0) => return Err(io::ErrorKind::WouldBlock.into()),
                ReadLimit::Available(bytes) => {
                    let length = buf.len().min(*bytes);
                    let received = self.port.try_read(&mut buf[..length])?;
                    *bytes -= received;
                    received
                }
            };
            let arrival = Instant::now();
            self.frames.extend(
                buf[..size]
                    .iter()
                    .filter_map(|&b| self.decoder.push(b).map(|frame| (arrival, frame))),
            );
        }
    }
}

pub struct Gimbal {
    config: GimbalConfig,
    hello: Option<Arc<Hello>>,
    session: Option<Session>,
    transactions: Transactions<Command>,
    body_source_current: Option<Box<dyn Fn(u64) -> bool + Send + Sync>>,
}

impl Gimbal {
    pub fn new(config: GimbalConfig) -> io::Result<Self> {
        config.qualify()?;
        Ok(Self {
            config,
            hello: None,
            session: None,
            transactions: Transactions::default(),
            body_source_current: None,
        })
    }

    pub(crate) fn check_body_source_with(
        &mut self,
        current: impl Fn(u64) -> bool + Send + Sync + 'static,
    ) {
        self.body_source_current = Some(Box::new(current));
    }

    /// Verify the configured host USB identity without opening the tty.
    pub fn describe(&self) -> io::Result<&UsbIdentity> {
        verify_endpoint(
            &self.config.usb,
            Path::new("/sys/class/tty"),
            &self.config.endpoint,
        )?;
        Ok(&self.config.usb)
    }

    fn disconnect(&mut self) {
        self.session = None;
        self.hello = None;
    }

    fn acquire_at(&mut self, class: &Path, deadline: Instant) -> io::Result<u64> {
        if self.session.is_some() {
            return Err(io::Error::new(
                io::ErrorKind::AlreadyExists,
                "gimbal session already acquired",
            ));
        }
        if Instant::now() >= deadline {
            return Err(timed_out());
        }
        let node = verify_endpoint(&self.config.usb, class, &self.config.endpoint)?;
        let port = Serial::open(&self.config.endpoint, self.config.baud)?;
        if port.device_number()? != node
            || verify_endpoint(&self.config.usb, class, &self.config.endpoint)? != node
        {
            return Err(invalid("G474 binding changed while opening CDC tty"));
        }
        self.negotiate(port, deadline)
    }

    fn negotiate(&mut self, port: Serial, deadline: Instant) -> io::Result<u64> {
        let id = new_generation()?;
        let mut session = Session::new(port, id)?;
        let line = format!("GIMBAL2 {id:016x} {}\n", self.config.watchdog_ms);
        // Negotiation itself stops outputs and invalidates references.
        let send_by = deadline
            .checked_sub(self.config.adoption_bound)
            .ok_or_else(timed_out)?;
        session.port.write_all(line.as_bytes(), send_by)?;
        let msg = loop {
            let (_, frame) = session.receive(&mut ReadLimit::Until(deadline))?;
            if frame.kind == 1 {
                break frame.payload;
            }
        };
        if msg.len() != 48 || msg[..2] != [2, 0] || u32le(&msg[4..]) != self.config.watchdog_ms {
            return Err(invalid("unexpected G474 HELLO layout or watchdog"));
        }
        let bits = u16::from_le_bytes([msg[2], msg[3]]);
        // Yaw, pitch, calibration, home, host watchdog and dual command/telemetry.
        if bits & 0x7b != 0x7b {
            return Err(invalid("required G474 capabilities missing"));
        }
        let field = &msg[8..];
        let end = field
            .iter()
            .position(|&v| v == 0)
            .ok_or_else(|| invalid("unterminated firmware version"))?;
        if field[..end] != *self.config.firmware.as_bytes() || field[end..].iter().any(|&v| v != 0)
        {
            return Err(invalid("G474 firmware version does not match assembly"));
        }
        let hello = Arc::new(Hello {
            usb: self.config.usb.clone(),
            firmware: self.config.firmware.clone(),
            capability_bits: bits,
            watchdog_ms: self.config.watchdog_ms,
        });
        loop {
            let (at, frame) = session.receive(&mut ReadLimit::Until(deadline))?;
            if frame.kind == 6 {
                if frame.payload.len() != 268 {
                    return Err(invalid("unexpected G474 status before subscription"));
                }
                if stopped_after(&parse_status(&hello, &frame, at)?, 0) {
                    break;
                }
            }
        }
        if hello.supports_body_joints() && self.config.body.is_some() {
            let seq = session.next_seq()?;
            session
                .port
                .write_all(&Frame::encode(25, id, seq, &[]), send_by)?;
        }
        self.hello = Some(hello);
        self.session = Some(session);
        Ok(id)
    }

    fn event(&mut self, deadline: Instant) -> io::Result<Event> {
        let session = self.session.as_mut().ok_or_else(stale)?;
        session.fence.0.check()?;
        session.check_body_source()?;
        let watchdog = self.config.watchdog();
        let mut wake = session
            .body_cutoff()
            .map_or(deadline, |end| end.min(deadline));
        if let Some(active) = &session.active {
            // The MCU may revoke its session on watchdog expiry. Never resume it.
            if Instant::now() >= active.last_sent + watchdog {
                self.disconnect();
                return Err(stale());
            }
            wake = wake.min(active.last_sent + watchdog);
            if let Some(window) = session.heartbeat_window(&self.config)
                && Instant::now() < window.send_before
            {
                if Instant::now() >= window.due {
                    let write_by = deadline.min(window.send_before);
                    if !active.accepted {
                        // Service a queued ACK before returning cached telemetry.
                        let seq = active.seq;
                        self.collect_ack(seq, ReadLimit::Ordinary(write_by));
                        return Ok(Event::Other);
                    }
                    let started = Instant::now();
                    let seq = session.next_seq()?;
                    let bytes = Frame::encode(5, session.id, seq, &[]);
                    if let Err((count, error)) =
                        session
                            .port
                            .write_interruptible(&bytes, write_by, &session.fence.0)
                    {
                        if count != 0 || error.kind() != io::ErrorKind::Interrupted {
                            self.disconnect();
                        }
                        return Err(error);
                    }
                    session.active.as_mut().unwrap().last_sent = started;
                    return Ok(Event::Other);
                }
                wake = wake.min(window.due);
            }
        }
        if let Some(mut status) = session.latest_status.take() {
            if session.reference.is_none()
                || status
                    .body_joints
                    .is_some_and(|joints| Instant::now() >= joints.source_valid_until)
            {
                status.body_joints = None;
            }
            return Ok(Event::Status(status));
        }
        match self.receive_event(&mut ReadLimit::Ordinary(wake)) {
            Err(e) if e.kind() == io::ErrorKind::TimedOut && wake < deadline => Ok(Event::Other),
            result => result,
        }
    }

    fn receive_event(&mut self, limit: &mut ReadLimit) -> io::Result<Event> {
        let session = self.session.as_mut().ok_or_else(stale)?;
        let (arrival, frame) = match session.receive(limit) {
            Ok(result) => result,
            Err(error)
                if matches!(
                    error.kind(),
                    io::ErrorKind::TimedOut
                        | io::ErrorKind::WouldBlock
                        | io::ErrorKind::Interrupted
                ) =>
            {
                return Err(error);
            }
            Err(error) => {
                self.disconnect();
                return Err(error);
            }
        };
        let p = &frame.payload;
        match frame.kind {
            3 if p.len() == 8 && (1..=7).contains(&p[4]) && state_valid(p[5], p[6], p[7]) => {
                session.record_ack(&mut self.transactions, p, arrival);
                Ok(Event::Other)
            }
            6 => {
                let mut status =
                    parse_status(self.hello.as_ref().ok_or_else(stale)?, &frame, arrival)?;
                if let Some(stop) = &mut session.stop {
                    stop.stopped = stopped_after(&status, stop.seq);
                }
                // A rejected ACK clears the binding. A pending ACK remains outstanding.
                if let Some(joints) = status.body_joints.take()
                    && let Some(reference) = session.reference.as_ref()
                    && !session.outstanding.contains_key(&reference.seq)
                    && let Some(config) = self.config.body
                {
                    let sequence = status.frame_sequence.checked_add(1);
                    // Leave an unrelated next packet in the decoder for its owner.
                    // A missing extension withdraws roll only.
                    let companion =
                        session.receive_if(limit, |f| f.kind == 24 && Some(f.seq) == sequence);
                    let body_frame = match companion {
                        Ok(value) => value,
                        Err(e)
                            if matches!(
                                e.kind(),
                                io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                            ) =>
                        {
                            None
                        }
                        Err(e) if e.kind() == io::ErrorKind::Interrupted => return Err(e),
                        Err(error) => {
                            self.disconnect();
                            return Err(error);
                        }
                    };
                    let at = Instant::now();
                    if let Some((_, body)) = body_frame
                        && let Some(reference) = &mut session.reference
                        && at < reference.valid_until
                        && let Some(last) = &session.last_sample
                        && at < last.valid_until
                        && let Some((applied, remaining)) =
                            reference.applied(&body.payload, last, config, now_ns()?)
                    {
                        let source_valid_until = at + remaining;
                        reference.valid_until = source_valid_until;
                        status.body_joints = Some(BodyJointFeedback {
                            source_valid_until,
                            ..joints
                        });
                        let (_, receipt) = self
                            .transactions
                            .command_and_receipt(reference.tx)
                            .expect("original reference");
                        if receipt.adoption != Adoption::Adopted {
                            receipt.adoption = Adoption::Adopted;
                            receipt.observed_at = at;
                            receipt.evidence = format!(
                                "V2 reference {} ACK and active source {} sample {applied}",
                                reference.seq, reference.source
                            );
                        }
                    }
                }
                Ok(Event::Status(status))
            }
            23 if p.len() == 20 && u32le(p) == 1 => Ok(Event::TimeReply {
                stamp: u64::from_le_bytes(p[4..12].try_into().unwrap()),
                rx: u32le(&p[12..]),
                tx: u32le(&p[16..]),
            }),
            _ => Ok(Event::Other),
        }
    }
    fn send_aux(&mut self, kind: u8, payload: &[u8], deadline: Instant) -> io::Result<()> {
        let session = self.session.as_mut().ok_or_else(stale)?;
        let seq = session.next_seq()?;
        let frame = Frame::encode(kind, session.id, seq, payload);
        if let Err((count, error)) =
            session
                .port
                .write_interruptible(&frame, deadline, &session.fence.0)
        {
            if count != 0
                || !matches!(
                    error.kind(),
                    io::ErrorKind::Interrupted | io::ErrorKind::TimedOut
                )
            {
                self.disconnect();
            }
            return Err(error);
        }
        Ok(())
    }

    fn sync_clock(&mut self, config: BodyConfig, deadline: Instant) -> io::Result<()> {
        let stamp = now_ns()?;
        let mut request = 1u32.to_le_bytes().to_vec();
        request.extend(stamp.to_le_bytes());
        self.send_aux(22, &request, deadline)?;
        loop {
            if Instant::now() >= deadline {
                return Err(timed_out());
            }
            if let Event::TimeReply {
                stamp: echo,
                rx,
                tx,
            } = self.event(deadline)?
                && echo == stamp
            {
                let session = self.session.as_mut().ok_or_else(stale)?;
                match Clock::observe(session.clock.as_ref(), config, stamp, now_ns()?, rx, tx) {
                    Ok(clock) => session.clock = Some(clock),
                    Err(error) => {
                        session.clock = None;
                        if session.reference.is_some() {
                            session.fence.close()?;
                        }
                        return Err(error);
                    }
                }
                return Ok(());
            }
        }
    }

    fn body_targets(&mut self, deadline: Instant) -> io::Result<BodyJointFeedback> {
        self.sync_clock(self.config.body.ok_or_else(stale)?, deadline)?;
        loop {
            if Instant::now() >= deadline {
                return Err(timed_out());
            }
            if let Event::Status(status) = self.event(deadline)? {
                return status.body_joints.ok_or_else(|| {
                    io::Error::new(
                        io::ErrorKind::WouldBlock,
                        "G474 has no valid bound joint report",
                    )
                });
            }
        }
    }

    fn collect_ack(&mut self, sequence: u32, mut limit: ReadLimit) {
        while self.session.as_ref().is_some_and(|s| {
            s.outstanding.contains_key(&sequence)
                || (matches!(limit, ReadLimit::Available(_))
                    && s.reference.as_ref().is_some_and(|r| {
                        r.seq == sequence
                            && self
                                .transactions
                                .query(r.tx)
                                .is_some_and(|v| v.adoption == Adoption::Unknown)
                    }))
        }) {
            match self.receive_event(&mut limit) {
                Ok(Event::Status(status)) => {
                    self.session
                        .as_mut()
                        .expect("received from active session")
                        .latest_status = Some(status);
                }
                Ok(_) => {}
                Err(error) if error.kind() == io::ErrorKind::InvalidData => {}
                Err(_) => break,
            }
        }
    }
}

impl HardwareBackend for Gimbal {
    type Capabilities = Option<Arc<Hello>>;
    type Observation = GimbalStatus;

    fn capabilities(&self) -> &Self::Capabilities {
        &self.hello
    }

    fn read(&mut self, deadline: Instant) -> io::Result<GimbalStatus> {
        loop {
            if Instant::now() >= deadline {
                return Err(timed_out());
            }
            if let Event::Status(status) = self.event(deadline)? {
                return Ok(status);
            }
        }
    }
}

impl Control for Gimbal {
    type Fence = GimbalFence;

    fn service_timing(&self) -> ServiceTiming {
        ServiceTiming {
            service_window: self.config.service_window(),
            motion_start_margin: self.config.watchdog() + self.config.adoption_bound,
            renewal: self
                .session
                .as_ref()
                .filter(|session| {
                    session
                        .active
                        .as_ref()
                        .is_some_and(|active| active.accepted)
                })
                .and_then(|session| session.heartbeat_window(&self.config)),
        }
    }

    fn fence(&self, generation: u64) -> io::Result<Self::Fence> {
        self.session
            .as_ref()
            .filter(|session| session.id == generation)
            .map(|session| session.fence.clone())
            .ok_or_else(stale)
    }

    fn submit_guarded<G>(
        &mut self,
        tx: Transaction,
        command: Command,
        deadline: Instant,
        admit: impl FnOnce() -> io::Result<G>,
    ) -> io::Result<Receipt> {
        if self
            .transactions
            .previous(tx, &command, deadline)?
            .is_some()
        {
            return Ok(self.query(tx).expect("recorded transaction").clone());
        }
        let mut qualification_end = deadline;
        let binding = matches!(command, Command::BindBody { .. });
        let mut payload = match command {
            Command::BindBody { source_generation } => {
                let config = self.config.body.ok_or_else(|| {
                    io::Error::new(
                        io::ErrorKind::Unsupported,
                        "G474 body input is not configured",
                    )
                })?;
                if !self
                    .hello
                    .as_ref()
                    .is_some_and(|h| h.supports_body_joints())
                {
                    return Err(io::ErrorKind::Unsupported.into());
                }
                let session = self
                    .session
                    .as_ref()
                    .filter(|s| s.id == tx.generation)
                    .ok_or_else(stale)?;
                if session.reference.is_some()
                    || !session
                        .active
                        .as_ref()
                        .is_some_and(|a| a.accepted && Instant::now() < a.until)
                {
                    return Err(io::Error::new(
                        io::ErrorKind::WouldBlock,
                        "G474 reference requires an accepted motion and no current binding",
                    ));
                }
                let sample = session
                    .last_sample
                    .as_ref()
                    .filter(|s| s.source == source_generation && Instant::now() < s.valid_until)
                    .ok_or_else(|| invalid("G474 reference has no fresh matching source sample"))?;
                let active = session.active.as_ref().expect("validated active motion");
                qualification_end = sample
                    .valid_until
                    .min(active.until)
                    .min(active.last_sent + self.config.watchdog())
                    .checked_sub(self.config.adoption_bound)
                    .ok_or_else(timed_out)?;
                config.reference(source_generation)
            }
            Command::BodyJoint {
                target,
                max_report_age,
            } => {
                if !self
                    .hello
                    .as_ref()
                    .is_some_and(|hello| hello.supports_body_joints())
                {
                    return Err(io::Error::new(
                        io::ErrorKind::Unsupported,
                        "G474 body joints were not negotiated",
                    ));
                }
                let (BodyJointTarget::Yaw(v)
                | BodyJointTarget::Pitch(v)
                | BodyJointTarget::Roll(v)) = target;
                if self.config.body.is_none()
                    || self
                        .session
                        .as_ref()
                        .and_then(|s| s.reference.as_ref())
                        .is_none()
                {
                    return Err(io::Error::new(
                        io::ErrorKind::WouldBlock,
                        "G474 body reference has not been requested",
                    ));
                }
                if !valid_angle(v) {
                    return Err(invalid("invalid G474 body joint target"));
                }
                qualify_body_report_age(max_report_age, self.config.adoption_bound)?;
                Vec::new()
            }
            other => command_payload(other, self.config.watchdog_ms, None)?,
        };
        let session = self
            .session
            .as_mut()
            .filter(|s| s.id == tx.generation)
            .ok_or_else(stale)?;
        session.fence.check_admission()?;
        let watchdog = self.config.watchdog();
        let stop = command == Command::Stop;
        if !stop {
            session.check_body_source()?;
            if let Some(end) = session.body_cutoff() {
                qualification_end = qualification_end.min(
                    end.checked_sub(self.config.adoption_bound)
                        .ok_or_else(timed_out)?,
                );
            }
        }
        if !stop
            && session
                .active
                .as_ref()
                .is_some_and(|v| Instant::now() >= v.last_sent + watchdog)
        {
            self.disconnect();
            return Err(stale());
        }
        if !stop && (!session.outstanding.is_empty() || session.unconfirmed_stop) {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "an original command has no settled adoption",
            ));
        }
        let delivery = deadline
            .checked_sub(self.config.adoption_bound)
            .ok_or_else(timed_out)?;
        let send_by = if stop {
            delivery
        } else {
            delivery.checked_sub(watchdog).ok_or_else(timed_out)?
        }
        .min(qualification_end);
        if Instant::now() >= send_by {
            return Err(timed_out());
        }
        let remaining = self
            .config
            .receipt_capacity
            .get()
            .saturating_sub(self.transactions.receipt_count());
        let required = if stop { 1 } else { 2 };
        if remaining < required {
            return Err(io::Error::new(
                io::ErrorKind::StorageFull,
                "G474 receipt capacity exhausted",
            ));
        }
        let guard = admit()?;
        // This generation observation orders admission against close. Test the
        // clock after it so an expired operation cannot register a new number.
        session.fence.check_admission()?;
        let now = Instant::now();
        if now >= send_by {
            return Err(timed_out());
        }
        if !stop
            && session
                .active
                .as_ref()
                .is_some_and(|v| now >= v.last_sent + watchdog)
        {
            drop(guard);
            self.disconnect();
            return Err(stale());
        }
        self.transactions.record(
            tx,
            command,
            deadline,
            Receipt {
                transaction: tx,
                observed_at: now,
                transmission: Transmission::NotSent,
                adoption: Adoption::NotAdopted,
                evidence: String::new(),
            },
        );
        // An admitted STOP withdraws renewal even if its frame cannot be sent.
        let stopping_motion = stop && session.active.take().is_some();
        drop(guard);

        let mut write_by = send_by;
        let prepared = (|| {
            if let Command::BodyJoint { max_report_age, .. } = command {
                // Reserve the qualified wire-to-application bound in both budgets.
                write_by = now
                    + (max_report_age - self.config.adoption_bound)
                        .min(send_by.saturating_duration_since(now));
                let feedback = self.body_targets(write_by)?;
                write_by = write_by.min(
                    feedback
                        .source_valid_until
                        .checked_sub(self.config.adoption_bound)
                        .ok_or_else(timed_out)?,
                );
                payload = command_payload(command, self.config.watchdog_ms, Some(feedback))?;
                if let Some(active) = self.session.as_ref().and_then(|s| s.active.as_ref()) {
                    write_by =
                        write_by.min(active.last_sent + watchdog - self.config.adoption_bound);
                }
            }
            // Preparing a single-axis target has read the device's other setpoints.
            // Recheck the actual attitude source after that I/O, before the target write.
            let source = match command {
                Command::BindBody { source_generation } => Some(source_generation),
                Command::BodyJoint { .. } => self.session.as_ref().and_then(|session| {
                    session.reference.as_ref().map(|reference| reference.source)
                }),
                _ => None,
            };
            if let Some(source) = source
                && let Some(current) = &self.body_source_current
                && !current(source)
            {
                return Err(invalid("G474 attitude source withdrew before dispatch"));
            }
            self.session.as_mut().ok_or_else(stale)?.next_seq()
        })();
        let seq = match prepared {
            Ok(seq) => seq,
            Err(error) => {
                let (_, receipt) = self
                    .transactions
                    .command_and_receipt(tx)
                    .expect("registered transaction");
                receipt.observed_at = Instant::now();
                receipt.evidence = format!("G474 target not dispatched: {error}");
                return Ok(receipt.clone());
            }
        };
        let session = self.session.as_mut().expect("prepared on active session");
        let frame = Frame::encode(if binding { 20 } else { 2 }, session.id, seq, &payload);
        let started = Instant::now();
        let write = session
            .port
            .write_interruptible(&frame, write_by, &session.fence.0);
        let receipt_time = Instant::now();
        let (_, receipt) = self
            .transactions
            .command_and_receipt(tx)
            .expect("registered transaction");
        receipt.observed_at = receipt_time;
        match write {
            Ok(()) => {
                receipt.transmission = Transmission::Sent;
                receipt.adoption = Adoption::Unknown;
                receipt.evidence = format!("V2 request {seq}");
                session.outstanding.insert(seq, tx);
                if let Command::BindBody { source_generation } = command {
                    session.reference = Some(Binding {
                        source: source_generation,
                        seq,
                        tx,
                        valid_until: deadline,
                    });
                } else if matches!(command, Command::Stop | Command::Calibrate) {
                    session.reference = None;
                }
                if !stop && !binding {
                    session.active = Some(ActiveCommand {
                        seq,
                        accepted: false,
                        last_sent: started,
                        until: deadline,
                    });
                }
                let wait = deadline
                    .saturating_duration_since(receipt_time)
                    .min(self.config.ack_wait);
                let mut ack_end = receipt_time + wait;
                if !stop && let Some(end) = session.body_cutoff() {
                    ack_end = ack_end.min(end);
                }
                if let Some(window) = session.heartbeat_window(&self.config) {
                    ack_end = ack_end.min(
                        window
                            .send_before
                            .checked_sub(self.config.service_window())
                            .unwrap_or(receipt_time),
                    );
                }
                self.collect_ack(seq, ReadLimit::Ordinary(ack_end));
            }
            Err((count, e)) => {
                if count != 0 {
                    receipt.transmission = Transmission::PartialOrUnknown;
                    receipt.adoption = Adoption::Unknown;
                }
                receipt.evidence = format!(
                    "V2 request {seq}: wrote {count} of {} bytes: {e}",
                    frame.len()
                );
                session.unconfirmed_stop |= stopping_motion;
                if count != 0
                    || !matches!(
                        e.kind(),
                        io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
                    )
                {
                    self.disconnect();
                }
            }
        }
        Ok(self
            .transactions
            .query(tx)
            .expect("recorded transaction")
            .clone())
    }
}

impl BodyControl for Gimbal {
    fn publish_body_sample(
        &mut self,
        generation: u64,
        sample: BodySample,
        deadline: Instant,
    ) -> io::Result<()> {
        let cfg = self
            .config
            .body
            .filter(|_| {
                self.hello
                    .as_ref()
                    .is_some_and(|h| h.supports_body_joints())
            })
            .ok_or(io::ErrorKind::Unsupported)?;
        let session = self
            .session
            .as_ref()
            .filter(|s| s.id == generation)
            .ok_or_else(stale)?;
        session.fence.check_admission()?;
        session.check_body_source()?;
        if let Some(reference) = &session.reference
            && reference.source != sample.source_generation
        {
            session.fence.close()?;
            return Err(invalid(
                "G474 bound fusion generation changed; protection required",
            ));
        }
        let now = now_ns()?;
        if !session
            .clock
            .as_ref()
            .is_some_and(|clock| clock.current(now, cfg))
        {
            self.sync_clock(cfg, deadline)?;
        }
        let session = self.session.as_ref().ok_or_else(stale)?;
        let clock = session.clock.as_ref().ok_or_else(stale)?;
        let start = Instant::now();
        let now = now_ns()?;
        let (packet, tick, remaining) = clock.packet(cfg, sample, now)?;
        if let Some(last) = &session.last_sample
            && last.source == sample.source_generation
            && (sample.source_time_ns <= last.stamp || tick.wrapping_sub(last.tick) as i32 <= 0)
        {
            return Err(invalid("G474 fusion sample did not advance"));
        }
        if session
            .last_sample
            .as_ref()
            .is_some_and(|s| s.sent_at.elapsed() < Duration::from_millis(5))
        {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "G474 body sample stream exceeds 200 Hz",
            ));
        }
        let first_stamp = session
            .last_sample
            .as_ref()
            .filter(|v| v.source == sample.source_generation)
            .map_or(sample.source_time_ns, |v| v.first_stamp);
        let valid_until = start + remaining;
        let delivery = session
            .body_cutoff()
            .map_or(valid_until, |end| end.min(valid_until));
        let write_by = deadline.min(
            delivery
                .checked_sub(self.config.adoption_bound)
                .ok_or_else(timed_out)?,
        );
        self.send_aux(21, &packet, write_by)?;
        self.session.as_mut().expect("sample sent").last_sample = Some(SentSample {
            sent_at: Instant::now(),
            first_stamp,
            source: sample.source_generation,
            stamp: sample.source_time_ns,
            tick,
            valid_until,
        });
        Ok(())
    }
}

impl CommandBackend for Gimbal {
    type Receipt = Receipt;
    type Command = Command;

    fn acquire(&mut self, deadline: Instant) -> io::Result<u64> {
        self.acquire_at(Path::new("/sys/class/tty"), deadline)
    }

    fn submit(
        &mut self,
        tx: Transaction,
        command: Command,
        deadline: Instant,
    ) -> io::Result<Receipt> {
        self.submit_guarded(tx, command, deadline, || Ok(()))
    }

    fn query(&mut self, tx: Transaction) -> Option<&Receipt> {
        if let Some(session) = &self.session
            && let Some(sequence) = session
                .outstanding
                .iter()
                .find_map(|(&sequence, &pending)| (pending == tx).then_some(sequence))
                .or_else(|| {
                    session
                        .reference
                        .as_ref()
                        .filter(|r| {
                            r.tx == tx
                                && self
                                    .transactions
                                    .query(tx)
                                    .is_some_and(|v| v.adoption == Adoption::Unknown)
                        })
                        .map(|r| r.seq)
                })
        {
            match session.port.queued_input() {
                Ok(bytes) => self.collect_ack(sequence, ReadLimit::Available(bytes)),
                Err(_) => self.disconnect(),
            }
        }
        self.transactions.query(tx)
    }

    fn revoke(&mut self, generation: u64, deadline: Instant) -> io::Result<()> {
        let session = self
            .session
            .as_mut()
            .filter(|s| s.id == generation)
            .ok_or_else(stale)?;
        session.fence.close()?;
        session.reference = None;
        session.active = None;
        // A previous ACK may be waiting for its status. Keep the original
        // sequence in that case. A lost ACK permits another idempotent STOP.
        if !matches!(session.stop, Some(ref s) if matches!(s.ack, Some(1 | 5))) {
            let send_by = deadline
                .checked_sub(self.config.adoption_bound)
                .ok_or_else(timed_out)?;
            if Instant::now() >= send_by {
                return Err(timed_out());
            }
            let seq = session.next_seq()?;
            let bytes = Frame::encode(
                2,
                generation,
                seq,
                &command_payload(Command::Stop, self.config.watchdog_ms, None)?,
            );
            if let Err((count, error)) = session.port.write_counted(&bytes, send_by) {
                if count != 0 || error.kind() != io::ErrorKind::TimedOut {
                    self.disconnect();
                }
                return Err(error);
            }
            session.stop = Some(PendingStop {
                seq,
                ack: None,
                stopped: false,
            });
        }
        loop {
            let session = self.session.as_ref().ok_or_else(stale)?;
            if let Some(stop) = &session.stop {
                match stop.ack {
                    Some(1 | 5) if stop.stopped => {
                        self.disconnect();
                        return Ok(());
                    }
                    Some(code) if !matches!(code, 1 | 5) => {
                        return Err(io::Error::other(format!(
                            "G474 rejected cleanup STOP: ACK {code}"
                        )));
                    }
                    _ => {}
                }
            }
            self.receive_event(&mut ReadLimit::Until(deadline))?;
        }
    }
}

#[cfg(test)]
mod tests;
