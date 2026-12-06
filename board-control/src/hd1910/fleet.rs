// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use super::control::{State, Target, axis_outcome};
use super::{
    BusConfig, FEEDBACK_WIDTH, GOAL_REGISTER, Hd1910, TORQUE_REGISTER, TORQUE_WIDTH,
    reserve_group_reads, validate_buses,
};
use crate::slot::Slot;
use onboard_hardware_sdk::joint::{
    self, AxisReceipt, Fault, FaultKind, FleetCommand, FleetControl, FleetReceipt, FleetRevocation,
    Goal,
};
use onboard_hardware_sdk::{Adoption, CommandBackend, HardwareBackend, Transaction, Transmission};
use onboard_robot_control_board_io::transactions::{Transactions, new_generation};
use std::{
    io,
    num::NonZeroUsize,
    ops::Range,
    sync::{
        Arc, Mutex, OnceLock, Weak,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

#[derive(Debug)]
pub struct FleetConfig {
    buses: Vec<BusConfig>,
    handoff_bound: Duration,
    receipt_capacity: NonZeroUsize,
}

impl FleetConfig {
    /// Assemble a Fleet whose bus workers have no write profile.
    pub fn observation_only(buses: Vec<BusConfig>, handoff_bound: Duration) -> io::Result<Self> {
        if buses.iter().any(|bus| bus.write_profile.is_some()) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "observation-only HD1910 Fleet cannot configure a write profile",
            ));
        }
        Self::new(buses, handoff_bound, NonZeroUsize::MIN)
    }

    /// Validate the whole assembly before any endpoint can be opened.
    pub fn new(
        buses: Vec<BusConfig>,
        handoff_bound: Duration,
        receipt_capacity: NonZeroUsize,
    ) -> io::Result<Self> {
        if handoff_bound.is_zero() || Instant::now().checked_add(handoff_bound).is_none() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "HD1910 fleet handoff_bound must be positive and fit the monotonic clock",
            ));
        }
        validate_buses(&buses)?;
        Ok(Self {
            buses,
            handoff_bound,
            receipt_capacity,
        })
    }

    /// Reject a standby schedule that cannot complete the passive read plan.
    pub fn qualify_standby_read(
        &self,
        budget: Duration,
        max_sample_span: Duration,
    ) -> io::Result<()> {
        let window = budget.saturating_sub(self.handoff_bound);
        let mut wire = Duration::ZERO;
        let mut sampling = Duration::ZERO;
        for bus in &self.buses {
            let mut lane_wire = Duration::ZERO;
            let mut lane_sampling = Duration::ZERO;
            for group in &bus.read_groups {
                reserve_group_reads(
                    &mut lane_wire,
                    &mut lane_sampling,
                    bus.baud,
                    group.motors.len(),
                    group.reply_bound,
                    [TORQUE_WIDTH, FEEDBACK_WIDTH],
                );
            }
            wire = wire.max(lane_wire);
            sampling = sampling.max(lane_sampling);
        }
        if wire > max_sample_span {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "HD1910 standby observation wire time {wire:?} exceeds sample span {max_sample_span:?}"
                ),
            ));
        }
        if wire >= window || sampling > window {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "HD1910 standby reads require {sampling:?} of sampling time and a {:?} handoff, effective read budget {budget:?}",
                    self.handoff_bound,
                ),
            ));
        }
        Ok(())
    }
}

type Job = Box<dyn FnOnce(&mut Hd1910) + Send>;

#[derive(Clone, Copy, Eq, PartialEq)]
enum Writer {
    Idle,
    Active(u64),
    Closing(u64),
    Closed(u64),
    ClosingAll(u64, bool),
    ClosedAll(u64),
}

impl Writer {
    const CLOSING_BIT: u64 = 1 << 63;
    const CLOSED_BIT: u64 = 1 << 62;
    const ALL_BIT: u64 = 1 << 61;
    const SCOPE_CONFIRMED_BIT: u64 = 1 << 60;
    const GENERATION_MASK: u64 =
        !(Self::CLOSING_BIT | Self::CLOSED_BIT | Self::ALL_BIT | Self::SCOPE_CONFIRMED_BIT);

    fn from_word(word: u64) -> Self {
        match word {
            0 => Self::Idle,
            word if word & Self::CLOSING_BIT != 0 && word & Self::ALL_BIT != 0 => Self::ClosingAll(
                word & Self::GENERATION_MASK,
                word & Self::SCOPE_CONFIRMED_BIT != 0,
            ),
            word if word & Self::CLOSED_BIT != 0 && word & Self::ALL_BIT != 0 => {
                Self::ClosedAll(word & Self::GENERATION_MASK)
            }
            word if word & Self::CLOSING_BIT != 0 => Self::Closing(word & Self::GENERATION_MASK),
            word if word & Self::CLOSED_BIT != 0 => Self::Closed(word & Self::GENERATION_MASK),
            word => Self::Active(word),
        }
    }

    fn generation(self) -> Option<u64> {
        match self {
            Self::Idle => None,
            Self::Active(generation)
            | Self::Closing(generation)
            | Self::Closed(generation)
            | Self::ClosingAll(generation, _)
            | Self::ClosedAll(generation) => Some(generation),
        }
    }

    fn word(self) -> u64 {
        match self {
            Self::Idle => 0,
            Self::Active(generation) => generation,
            Self::Closing(generation) => generation | Self::CLOSING_BIT,
            Self::Closed(generation) => generation | Self::CLOSED_BIT,
            Self::ClosingAll(generation, scope_confirmed) => {
                let confirmation = if scope_confirmed {
                    Self::SCOPE_CONFIRMED_BIT
                } else {
                    0
                };
                generation | Self::CLOSING_BIT | Self::ALL_BIT | confirmation
            }
            Self::ClosedAll(generation) => generation | Self::CLOSED_BIT | Self::ALL_BIT,
        }
    }
}

/// Binding-order membership for the globally unique HD1910 ID space.
#[derive(Clone, Copy, Eq, PartialEq)]
pub(super) struct Scope([u64; 4]);

impl Scope {
    const ALL: Self = Self([u64::MAX; 4]);
    pub(super) const EMPTY: Self = Self([0; 4]);
    const PARTIAL_BIT: u64 = 1 << 59;

    fn from_ids(ids: &[u8], binding: &joint::Binding, excluded: Self) -> io::Result<Self> {
        let mut scope = Self::EMPTY;
        for &id in ids {
            let index = binding
                .joints
                .iter()
                .position(|joint| joint.id == id)
                .ok_or_else(|| {
                    io::Error::new(
                        io::ErrorKind::InvalidInput,
                        format!("ID {id} is outside the fleet binding"),
                    )
                })?;
            if scope.contains(index) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    format!("duplicate fleet scope ID {id}"),
                ));
            }
            if excluded.contains(index) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    format!("context ID {id} overlaps the fleet writer scope"),
                ));
            }
            scope.0[index / 64] |= 1 << (index % 64);
        }
        Ok(if ids.len() == binding.joints.len() {
            Self::ALL
        } else {
            scope
        })
    }

    fn generation(self, sequence: u64) -> u64 {
        if self == Self::ALL {
            sequence
        } else {
            sequence | Self::PARTIAL_BIT
        }
    }

    pub(super) fn contains(self, index: usize) -> bool {
        self.0[index / 64] & (1 << (index % 64)) != 0
    }

    pub(super) fn union(self, other: Self) -> Self {
        Self(std::array::from_fn(|index| self.0[index] | other.0[index]))
    }

    pub(super) fn remove(&mut self, index: usize) {
        self.0[index / 64] &= !(1 << (index % 64));
    }

    pub(super) fn indices(
        self,
        range: Range<usize>,
        offset: usize,
    ) -> impl Iterator<Item = usize> + Clone {
        range.filter(move |&index| self.contains(index + offset))
    }
}

#[derive(Clone)]
pub(super) struct FrameGate {
    admission: Arc<Admission>,
    expected: Writer,
}

impl FrameGate {
    pub(super) fn admit(&self) -> io::Result<()> {
        if self.admission.writer() != self.expected
            || matches!(self.expected, Writer::Closing(_) | Writer::ClosingAll(..))
        {
            return Err(denied("fleet writer generation is closed"));
        }
        Ok(())
    }
}

struct Response<T: Send> {
    result: Slot<Option<T>>,
    waiter: thread::Thread,
}

impl<T: Send> Response<T> {
    fn channel() -> (Reply<T>, Arc<Self>) {
        let response = Arc::new(Self {
            result: Slot::default(),
            waiter: thread::current(),
        });
        (Reply(Some(Arc::clone(&response))), response)
    }

    fn publish(&self, result: Option<T>) {
        assert!(
            self.result.put(result),
            "bus worker response published twice"
        );
        self.waiter.unpark();
    }

    fn receive_before(&self, deadline: Instant) -> io::Result<T> {
        loop {
            if let Some(result) = self.result.take() {
                return result.ok_or_else(|| io::ErrorKind::BrokenPipe.into());
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Err(io::ErrorKind::TimedOut.into());
            }
            thread::park_timeout(remaining);
        }
    }
}

struct Reply<T: Send>(Option<Arc<Response<T>>>);

impl<T: Send> Reply<T> {
    fn send(mut self, result: T) {
        self.0.take().unwrap().publish(Some(result));
    }
}

impl<T: Send> Drop for Reply<T> {
    fn drop(&mut self) {
        if let Some(response) = self.0.take() {
            response.publish(None);
        }
    }
}

#[derive(Default)]
struct Mailbox {
    joints: Range<usize>,
    normal: Slot<Job>,
    protection: Slot<Job>,
    closed: AtomicBool,
    worker: OnceLock<thread::Thread>,
}

impl Mailbox {
    fn post<T: Send + 'static>(
        &self,
        gate: Option<FrameGate>,
        deadline: Instant,
        command: impl FnOnce(&mut Hd1910) -> T + Send + 'static,
    ) -> io::Result<Arc<Response<T>>> {
        let slot = if gate.is_some() {
            &self.normal
        } else {
            &self.protection
        };
        if Instant::now() >= deadline {
            return Err(io::ErrorKind::TimedOut.into());
        }
        if self.closed.load(Ordering::Acquire) {
            return Err(io::ErrorKind::NotConnected.into());
        }
        let (reply, response) = Response::channel();
        let job: Job = Box::new(move |bus| {
            bus.frame_gate = gate;
            let result = command(bus);
            bus.frame_gate = None;
            reply.send(result);
        });
        if Instant::now() >= deadline {
            return Err(io::ErrorKind::TimedOut.into());
        }
        if !slot.put(job) {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "HD1910 bus worker unavailable",
            ));
        }
        if self.closed.load(Ordering::Acquire) {
            drop(slot.take());
            return Err(io::ErrorKind::NotConnected.into());
        }
        self.worker.get().unwrap().unpark();
        Ok(response)
    }

    fn next(&self) -> Option<Job> {
        while !self.closed.load(Ordering::Acquire) {
            if let Some(job) = self.protection.take().or_else(|| self.normal.take()) {
                return Some(job);
            }
            // An unpark between checking the slots and parking leaves a token.
            thread::park();
        }
        None
    }
}

struct Bus {
    mailbox: Arc<Mailbox>,
    worker: Option<JoinHandle<()>>,
}

impl Bus {
    fn new(mut bus: Hd1910) -> io::Result<Self> {
        let mailbox = Arc::new(Mailbox {
            joints: bus.binding.joint_range.clone(),
            ..Mailbox::default()
        });
        let pending = Arc::clone(&mailbox);
        let worker = thread::Builder::new().spawn(move || {
            while let Some(job) = pending.next() {
                job(&mut bus);
                let _ = bus.finish_receive_tail();
            }
        })?;
        mailbox.worker.set(worker.thread().clone()).unwrap();
        Ok(Self {
            mailbox,
            worker: Some(worker),
        })
    }

    fn dispatch<T: Send + 'static>(
        &self,
        gate: &FrameGate,
        deadline: Instant,
        command: impl FnOnce(&mut Hd1910) -> T + Send + 'static,
    ) -> io::Result<Arc<Response<T>>> {
        if Instant::now() >= deadline {
            return Err(io::ErrorKind::TimedOut.into());
        }
        gate.admit()?;
        self.mailbox.post(Some(gate.clone()), deadline, command)
    }
}

impl Drop for Bus {
    fn drop(&mut self) {
        self.mailbox.closed.store(true, Ordering::Release);
        drop(self.mailbox.protection.take());
        drop(self.mailbox.normal.take());
        if let Some(worker) = self.worker.take() {
            worker.thread().unpark();
            let _ = worker.join();
        }
    }
}

struct Admission {
    writer: AtomicU64,
    scope: [AtomicU64; 4],
    revoking: Mutex<()>,
    buses: Vec<Weak<Mailbox>>,
}

impl Admission {
    fn writer(&self) -> Writer {
        Writer::from_word(self.writer.load(Ordering::Acquire))
    }

    fn scope(&self, generation: u64) -> io::Result<Scope> {
        if generation & Scope::PARTIAL_BIT == 0 {
            return Ok(Scope::ALL);
        }
        let needs_scope = |writer| matches!(writer, Writer::Active(g) | Writer::Closing(g) | Writer::ClosingAll(g, false) if g == generation);
        if !needs_scope(self.writer()) {
            return Err(denied("fleet writer generation is closed"));
        }
        // Ordinary callers hold Fleet exclusively. Protection holds its turn
        // and keeps the writer in Closing until after it has read the scope.
        Ok(Scope(
            self.scope
                .each_ref()
                .map(|word| word.load(Ordering::Relaxed)),
        ))
    }

    // Only Fleet acquisition writes membership. Its predecessor is idle or
    // confirmed closed, so no protection path needs the predecessor's bits.
    // The Active CAS publishes the whole set to a reader of the new writer.
    fn activate(
        &self,
        previous: Writer,
        generation: u64,
        scope: Scope,
        deadline: Instant,
    ) -> io::Result<()> {
        if scope != Scope::ALL {
            for (word, bits) in self.scope.iter().zip(scope.0) {
                word.store(bits, Ordering::Relaxed);
            }
        }
        if Instant::now() >= deadline {
            return Err(io::ErrorKind::TimedOut.into());
        }
        self.replace(previous, Writer::Active(generation))
            .map_err(|_| denied("fleet writer generation is closed"))
    }

    fn replace(&self, current: Writer, next: Writer) -> Result<(), Writer> {
        self.writer
            .compare_exchange(
                current.word(),
                next.word(),
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .map(|_| ())
            .map_err(Writer::from_word)
    }

    fn fence(&self, generation: u64, expand: bool) -> Writer {
        let mut current = self.writer();
        loop {
            let next = match current {
                Writer::Active(g) | Writer::Closing(g) if g == generation && expand => {
                    Writer::ClosingAll(g, false)
                }
                Writer::Closed(g) if g == generation && expand => Writer::ClosingAll(g, true),
                Writer::Active(g) if g == generation => Writer::Closing(g),
                _ => return current,
            };
            match self.replace(current, next) {
                Ok(()) => return next,
                Err(observed) => current = observed,
            }
        }
    }
}

/// A protection handle for this binding. It never owns a serial endpoint.
#[derive(Clone)]
pub struct Revocation(Arc<Admission>);

impl Revocation {
    fn protect(&self, generation: u64, deadline: Instant, all: bool) -> io::Result<()> {
        let expand = all && generation & Scope::PARTIAL_BIT != 0;
        let confirmed = |writer| {
            writer == Writer::ClosedAll(generation)
                || (!expand
                    && (writer == Writer::Closed(generation)
                        || writer == Writer::ClosingAll(generation, true)))
        };
        let eligible = |writer| matches!(writer, Writer::Closing(g) | Writer::ClosingAll(g, _) if g == generation);
        // A request extends the fence even if its attempt cannot dispatch.
        let writer = self.0.fence(generation, expand);
        if confirmed(writer) {
            return Ok(());
        }
        if !eligible(writer) {
            return Err(denied("fleet writer generation is closed"));
        }
        if Instant::now() >= deadline {
            return Err(io::ErrorKind::TimedOut.into());
        }
        let turn = self.0.revoking.try_lock();
        let closing = self.0.writer();
        if confirmed(closing) {
            return Ok(());
        }
        if !eligible(closing) {
            return Err(denied("fleet writer generation is closed"));
        }
        let _revoking = turn.map_err(|_| io::ErrorKind::WouldBlock)?;
        if Instant::now() >= deadline {
            return Err(io::ErrorKind::TimedOut.into());
        }
        let (scope, closed) = match (closing, expand) {
            (Writer::ClosingAll(g, _), true) => (Scope::ALL, Writer::ClosedAll(g)),
            (Writer::Closing(g), false) => (self.0.scope(g)?, Writer::Closed(g)),
            (Writer::ClosingAll(g, false), false) => {
                (self.0.scope(g)?, Writer::ClosingAll(g, true))
            }
            _ => return Err(denied("fleet writer generation is closed")),
        };
        let pending: Vec<_> = self
            .0
            .buses
            .iter()
            .enumerate()
            .filter_map(|(index, bus)| {
                let Some(bus) = bus.upgrade() else {
                    return Some((index, Err(io::ErrorKind::NotConnected.into())));
                };
                scope.indices(bus.joints.clone(), 0).next()?;
                Some((
                    index,
                    bus.post(None, deadline, move |driver| {
                        driver.shutdown_fleet_bus(scope, deadline)
                    }),
                ))
            })
            .collect();
        let failures: Vec<_> = pending
            .into_iter()
            .filter_map(|(index, result)| {
                result
                    .and_then(|response| response.receive_before(deadline)?)
                    .err()
                    .map(|error| format!("bus {index}: {error}"))
            })
            .collect();
        if !failures.is_empty() {
            return Err(io::Error::other(failures.join(", ")));
        }
        let result = self.0.replace(closing, closed).or_else(|observed| {
            if observed == Writer::ClosingAll(generation, false)
                && closed == Writer::Closed(generation)
            {
                // A concurrent whole-fleet request can expand the fence
                // while scoped protection waits for device readbacks.
                self.0
                    .replace(observed, Writer::ClosingAll(generation, true))
            } else {
                Err(observed)
            }
        });
        result.map_err(|_| denied("fleet writer generation is closed"))
    }
}

impl FleetRevocation for Revocation {
    fn revoke(&self, generation: u64, deadline: Instant) -> io::Result<()> {
        self.protect(generation, deadline, false)
    }

    fn revoke_all(&self, generation: u64, deadline: Instant) -> io::Result<()> {
        self.protect(generation, deadline, true)
    }
}

/// HD1910 buses owned by one fleet binding.
pub struct Fleet {
    binding: Arc<joint::Binding>,
    buses: Vec<Bus>,
    revocation: Revocation,
    handoff_bound: Duration,
    receipt_capacity: NonZeroUsize,
    cycle: Option<Cycle>,
    records: Transactions<FleetCommand, FleetReceipt>,
    retired_through: Option<Transaction>,
}

struct Cycle {
    transaction: Transaction,
    deadline: Instant,
    context: Scope,
    feedback: Arc<joint::Batch>,
    states: io::Result<Vec<State>>,
}

impl Cycle {
    fn check_replaceable(&self, now: Instant) -> io::Result<()> {
        if now < self.deadline {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "previous fleet cycle awaits submission",
            ));
        }
        Ok(())
    }
}

type Targets<const N: usize> = Vec<Vec<(usize, Target<N>)>>;

fn denied(detail: &str) -> io::Error {
    io::Error::new(io::ErrorKind::PermissionDenied, detail)
}

fn collect<T: Send>(
    pending: Vec<io::Result<Arc<Response<io::Result<T>>>>>,
    deadline: Instant,
) -> io::Result<Vec<T>> {
    let results: Vec<_> = pending
        .into_iter()
        .map(|result| result?.receive_before(deadline)?)
        .collect();
    results.into_iter().collect()
}

impl Fleet {
    pub fn open(config: FleetConfig, deadline: Instant) -> io::Result<Self> {
        let mut joints = Vec::new();
        let mut buses = Vec::with_capacity(config.buses.len());
        for config in config.buses {
            let mut bus = Hd1910::open_validated(config, deadline)?;
            let start = joints.len();
            joints.append(&mut Arc::get_mut(&mut bus.binding.joint_binding).unwrap().joints);
            bus.binding.joint_range = start..joints.len();
            buses.push(bus);
        }
        let binding = Arc::new(joint::Binding { joints });
        let buses = buses
            .into_iter()
            .map(|mut bus| {
                bus.binding.joint_binding = Arc::clone(&binding);
                Bus::new(bus)
            })
            .collect::<io::Result<Vec<_>>>()?;
        let revocation = Revocation(Arc::new(Admission {
            writer: AtomicU64::new(Writer::Idle.word()),
            scope: Default::default(),
            revoking: Mutex::new(()),
            buses: buses
                .iter()
                .map(|bus| Arc::downgrade(&bus.mailbox))
                .collect(),
        }));
        Ok(Self {
            binding,
            buses,
            revocation,
            handoff_bound: config.handoff_bound,
            receipt_capacity: config.receipt_capacity,
            cycle: None,
            records: Transactions::default(),
            retired_through: None,
        })
    }

    fn frame_gate(&self, expected: Writer) -> FrameGate {
        FrameGate {
            admission: Arc::clone(&self.revocation.0),
            expected,
        }
    }

    fn scoped_buses(&self, scope: Scope) -> impl Iterator<Item = &Bus> {
        self.buses.iter().filter(move |bus| {
            scope
                .indices(bus.mailbox.joints.clone(), 0)
                .next()
                .is_some()
        })
    }

    fn check_capacity(&self, count: usize) -> io::Result<()> {
        let remaining = self
            .receipt_capacity
            .get()
            .saturating_sub(self.records.receipt_count());
        if count > remaining {
            return Err(io::Error::other("HD1910 fleet receipt capacity exhausted"));
        }
        Ok(())
    }

    fn acquire_scope(&mut self, scope: Scope, deadline: Instant) -> io::Result<u64> {
        let previous = self.revocation.0.writer();
        if !matches!(
            previous,
            Writer::Idle | Writer::Closed(_) | Writer::ClosedAll(_)
        ) {
            return Err(denied("fleet writer generation is closed"));
        }
        let gate = self.frame_gate(previous);
        gate.admit()?;
        self.check_capacity(1)?;
        self.check_cold_scope(scope, deadline, &gate)?;
        // Start with a random namespace and never reuse a writer number in
        // this fleet, including generations whose receipts have been retired.
        let sequence = if let Some(current) = previous.generation() {
            let next = (current & (Scope::PARTIAL_BIT - 1)) + 1;
            if next == Scope::PARTIAL_BIT {
                return Err(io::Error::other("HD1910 fleet generations exhausted"));
            }
            next
        } else {
            (new_generation()? & (Scope::PARTIAL_BIT / 2 - 1)) + 1
        };
        let generation = scope.generation(sequence);
        self.revocation
            .0
            .activate(previous, generation, scope, deadline)?;
        self.cycle = None;
        self.retired_through = None;
        Ok(generation)
    }

    fn is_retired(&self, tx: Transaction) -> bool {
        self.retired_through.is_some_and(|through| {
            through.generation == tx.generation && tx.request <= through.request
        })
    }

    fn observe(
        &self,
        deadline: Instant,
        cycle: Option<(Scope, Scope)>,
        gate: &FrameGate,
    ) -> io::Result<(joint::Batch, io::Result<Vec<State>>)> {
        let started_at = Instant::now();
        let sampling_end = deadline
            .checked_sub(self.handoff_bound)
            .ok_or(io::ErrorKind::TimedOut)?;
        if started_at >= sampling_end {
            return Err(io::ErrorKind::TimedOut.into());
        }
        let scope = cycle.map_or(Scope::ALL, |(writer, context)| writer.union(context));
        let pending: Vec<_> = self
            .scoped_buses(scope)
            .map(|bus| {
                let response = bus.dispatch(gate, sampling_end, move |bus| {
                    if let Some((writer, context)) = cycle {
                        let (samples, states) = bus.audited_samples(writer, context, sampling_end);
                        let samples = samples
                            .into_iter()
                            .map(|(id, result)| (id, result.map(|feedback| feedback.joint)))
                            .collect();
                        (samples, states)
                    } else {
                        let samples = bus.read_samples(sampling_end, |feedback| feedback.joint);
                        (samples, Ok(Vec::new()))
                    }
                });
                (bus.mailbox.joints.clone(), response)
            })
            .collect();
        let mut samples = Vec::with_capacity(self.binding.joints.len());
        let mut states = Ok(Vec::new());
        for (range, response) in pending {
            let samples_or_fault = response.and_then(|response| response.receive_before(deadline));
            match samples_or_fault {
                Ok((bus_samples, bus_states)) => {
                    samples.extend(bus_samples);
                    if let Ok(previous) = &mut states {
                        match bus_states {
                            Ok(bus_states) => previous.extend(bus_states),
                            Err(error) => states = Err(error),
                        }
                    }
                }
                Err(error) => {
                    if states.is_ok()
                        && cycle.is_some_and(|(writer, _)| {
                            writer.indices(range.clone(), 0).next().is_some()
                        })
                    {
                        states = Err(io::Error::new(error.kind(), error.to_string()));
                    }
                    let fault = Fault {
                        kind: FaultKind::Transport,
                        detail: error.to_string(),
                    };
                    samples.extend(
                        scope
                            .indices(range, 0)
                            .map(|index| (self.binding.joints[index].id, Err(fault.clone()))),
                    );
                }
            }
        }
        if scope != Scope::ALL {
            let mut selected = samples.into_iter();
            samples = self
                .binding
                .joints
                .iter()
                .enumerate()
                .map(|(i, joint)| {
                    if scope.contains(i) {
                        return selected.next().unwrap();
                    }
                    (
                        joint.id,
                        Err(Fault {
                            kind: FaultKind::NotSampled,
                            detail: "joint is outside the cycle observation scope".into(),
                        }),
                    )
                })
                .collect();
        }
        Ok((
            joint::Batch {
                binding: Arc::clone(&self.binding),
                started_at,
                finished_at: Instant::now(),
                samples,
                synchronized: false,
            },
            states,
        ))
    }

    fn positions_in_assembly_order(&self, goals: &[Goal], scope: Scope) -> io::Result<Vec<f64>> {
        let mut positions = [None; 254];
        for goal in goals {
            if goal.id > 253
                || !goal.position_rad.is_finite()
                || positions[usize::from(goal.id)]
                    .replace(goal.position_rad)
                    .is_some()
            {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    format!("invalid or duplicate fleet position for ID {}", goal.id),
                ));
            }
        }
        let indices = scope.indices(0..self.binding.joints.len(), 0);
        if goals.len() != indices.clone().count() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "fleet position batch must cover every joint in the writer scope",
            ));
        }
        indices
            .map(|index| {
                let joint = &self.binding.joints[index];
                positions[usize::from(joint.id)].ok_or_else(|| {
                    io::Error::new(
                        io::ErrorKind::InvalidInput,
                        format!("missing fleet position for ID {}", joint.id),
                    )
                })
            })
            .collect()
    }

    fn prepare_positions(
        &self,
        states: Vec<State>,
        positions: &[f64],
        scope: Scope,
        end: Instant,
        gate: &FrameGate,
    ) -> io::Result<Targets<2>> {
        let mut states = states.into_iter();
        let mut positions = positions.iter().copied();
        collect(
            self.scoped_buses(scope)
                .map(|bus| {
                    let count = scope.indices(bus.mailbox.joints.clone(), 0).count();
                    let states: Vec<_> = states.by_ref().take(count).collect();
                    let positions: Vec<_> = positions.by_ref().take(count).collect();
                    bus.dispatch(gate, end, move |driver| {
                        let targets = driver
                            .selected_indices(scope)
                            .zip(states)
                            .zip(positions)
                            .map(|((index, state), rad)| {
                                driver
                                    .position_target(index, &state, rad)
                                    .map(|raw| (index, state.target(raw)))
                                    .map_err(|error| {
                                        io::Error::new(
                                            error.kind(),
                                            format!(
                                                "ID {}: {error}",
                                                driver.binding.joints()[index].id
                                            ),
                                        )
                                    })
                            })
                            .collect::<io::Result<Vec<_>>>()?;
                        if targets
                            .iter()
                            .any(|(_, target)| matches!(target, Target::Write(_)))
                        {
                            driver.batch_send_deadline(&targets, end)?;
                        }
                        Ok(targets)
                    })
                })
                .collect(),
            end,
        )
    }

    fn write_wave<const N: usize>(
        &self,
        address: u8,
        targets: Targets<N>,
        scope: Scope,
        end: Instant,
        gate: &FrameGate,
    ) -> Vec<AxisReceipt> {
        let pending: Vec<_> = self
            .scoped_buses(scope)
            .zip(targets)
            .map(|(bus, targets)| {
                let response = bus.dispatch(gate, end, move |driver| {
                    driver.write_verified(address, &targets, end)
                });
                (bus.mailbox.joints.clone(), response)
            })
            .collect();
        let mut axes = Vec::with_capacity(self.binding.joints.len());
        for (range, response) in pending {
            let result = match response {
                Ok(response) => response
                    .receive_before(end)
                    .map_err(|error| (Transmission::PartialOrUnknown, error.to_string())),
                Err(error) => Err((Transmission::NotSent, error.to_string())),
            };
            match result {
                Ok(outcomes) => axes.extend(outcomes),
                Err((transmission, evidence)) => {
                    axes.extend(scope.indices(range, 0).map(|index| {
                        axis_outcome(
                            self.binding.joints[index].id,
                            transmission,
                            evidence.clone(),
                        )
                    }))
                }
            }
        }
        axes
    }

    fn check_cold_scope(&self, scope: Scope, end: Instant, gate: &FrameGate) -> io::Result<()> {
        if Instant::now() >= end {
            return Err(io::ErrorKind::TimedOut.into());
        }
        collect(
            self.scoped_buses(scope)
                .map(|bus| {
                    bus.dispatch(gate, end, move |driver| {
                        let states = driver.fleet_states(scope, end)?;
                        if states.iter().any(|state| state.enabled) {
                            return Err(denied("existing torque prevents cold fleet admission"));
                        }
                        Ok(())
                    })
                })
                .collect(),
            end,
        )
        .map(drop)
    }

    fn hold_and_enable(
        &self,
        states: Vec<State>,
        scope: Scope,
        end: Instant,
        gate: &FrameGate,
    ) -> io::Result<Vec<AxisReceipt>> {
        if states.iter().any(|state| state.enabled) {
            return Err(denied(
                "fleet preload requires disabled torque in the prepared cycle",
            ));
        }
        let windows = collect(
            self.scoped_buses(scope)
                .map(|bus| {
                    bus.dispatch(gate, end, move |driver| {
                        let (adoption, verification) = driver.batch_window(|group| {
                            scope
                                .indices(group.clone(), driver.binding.joint_range.start)
                                .next()
                                .is_some()
                        })?;
                        adoption
                            .checked_add(verification)
                            .ok_or_else(|| io::ErrorKind::TimedOut.into())
                    })
                })
                .collect(),
            end,
        )?;
        let second_wave = windows.iter().copied().max().unwrap_or(Duration::ZERO);
        let preload_end = end
            .checked_sub(second_wave)
            .ok_or(io::ErrorKind::TimedOut)?;
        if windows
            .iter()
            .any(|bound| preload_end.saturating_duration_since(Instant::now()) <= *bound)
        {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "insufficient budget for fleet preload and enable",
            ));
        }
        let mut states = states.into_iter();
        let preload = self
            .scoped_buses(scope)
            .map(|bus| {
                let range = &bus.mailbox.joints;
                scope
                    .indices(0..range.len(), range.start)
                    .zip(states.by_ref())
                    .map(|(index, state)| (index, state.target(state.position)))
                    .collect()
            })
            .collect();
        let mut held = self.write_wave(GOAL_REGISTER, preload, scope, preload_end, gate);
        if held.iter().any(|axis| {
            !matches!(
                axis.adoption,
                Adoption::Adopted | Adoption::AlreadySatisfied
            )
        }) {
            for axis in &mut held {
                if matches!(
                    axis.adoption,
                    Adoption::Adopted | Adoption::AlreadySatisfied
                ) {
                    axis.adoption = Adoption::Unknown;
                    axis.evidence = "hold position verified; fleet torque enable withheld".into();
                }
            }
            return Ok(held);
        }
        let enable = self
            .scoped_buses(scope)
            .map(|bus| {
                let range = &bus.mailbox.joints;
                scope
                    .indices(0..range.len(), range.start)
                    .map(|index| (index, Target::Write([1])))
                    .collect()
            })
            .collect();
        let mut enabled = self.write_wave(TORQUE_REGISTER, enable, scope, end, gate);
        for (axis, held) in enabled.iter_mut().zip(held) {
            if axis.transmission == Transmission::NotSent
                && held.transmission != Transmission::NotSent
            {
                axis.transmission = held.transmission;
                axis.adoption = Adoption::Unknown;
                axis.evidence = format!(
                    "hold position verified; torque enable not sent: {}",
                    axis.evidence
                );
            }
        }
        Ok(enabled)
    }
}

impl HardwareBackend for Fleet {
    type Capabilities = joint::Binding;
    type Observation = joint::Batch;

    fn capabilities(&self) -> &joint::Binding {
        &self.binding
    }

    fn read(&mut self, deadline: Instant) -> io::Result<joint::Batch> {
        self.cycle = None;
        let writer = self.revocation.0.writer();
        self.observe(deadline, None, &self.frame_gate(writer))
            .map(|(batch, _)| batch)
    }
}

impl FleetControl for Fleet {
    type Revocation = Revocation;

    fn revocation(&self) -> Self::Revocation {
        self.revocation.clone()
    }

    fn acquire_joints(&mut self, ids: &[u8], deadline: Instant) -> io::Result<u64> {
        if ids.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "empty fleet writer scope",
            ));
        }
        self.acquire_scope(Scope::from_ids(ids, &self.binding, Scope::EMPTY)?, deadline)
    }

    fn require_receipt_capacity(
        &self,
        generation: u64,
        count: NonZeroUsize,
        deadline: Instant,
    ) -> io::Result<()> {
        self.frame_gate(Writer::Active(generation)).admit()?;
        let now = Instant::now();
        if now >= deadline {
            return Err(io::ErrorKind::TimedOut.into());
        }
        if let Some(cycle) = &self.cycle
            && cycle.transaction.generation == generation
        {
            cycle.check_replaceable(now)?;
        }
        self.check_capacity(count.get())
    }

    fn read_cycle(
        &mut self,
        transaction: Transaction,
        context_only: &[u8],
        deadline: Instant,
    ) -> io::Result<Arc<joint::Batch>> {
        let gate = self.frame_gate(Writer::Active(transaction.generation));
        gate.admit()?;
        let scope = self.revocation.0.scope(transaction.generation)?;
        let context = Scope::from_ids(context_only, &self.binding, scope)?;
        if self.records.query(transaction).is_some() || self.is_retired(transaction) {
            return Err(io::Error::new(
                io::ErrorKind::AlreadyExists,
                "fleet transaction already submitted or retired",
            ));
        }
        self.check_capacity(1)?;
        if let Some(cycle) = &self.cycle {
            if cycle.transaction == transaction {
                if cycle.deadline == deadline && cycle.context == context {
                    return Ok(Arc::clone(&cycle.feedback));
                }
                return Err(io::Error::new(
                    io::ErrorKind::AlreadyExists,
                    "fleet cycle already binds a different deadline or context",
                ));
            }
            cycle.check_replaceable(Instant::now())?;
        }
        let (feedback, states) = self.observe(deadline, Some((scope, context)), &gate)?;
        let feedback = Arc::new(feedback);
        self.cycle = Some(Cycle {
            transaction,
            deadline,
            context,
            feedback: Arc::clone(&feedback),
            states,
        });
        Ok(feedback)
    }

    fn discard_cycle(&mut self, transaction: Transaction) {
        if self
            .cycle
            .as_ref()
            .is_some_and(|cycle| cycle.transaction == transaction)
        {
            self.cycle = None;
        }
    }
    fn retire_cycle_receipt(&mut self, tx: Transaction) -> io::Result<()> {
        if self.is_retired(tx) && self.records.query(tx).is_none() {
            return Ok(());
        }
        let writer = self.revocation.0.writer();
        if writer == Writer::Active(tx.generation)
            && let Some(cycle) = &self.cycle
            && cycle.transaction.generation == tx.generation
            && cycle.transaction.request <= tx.request
        {
            cycle.check_replaceable(Instant::now())?;
        }
        self.records.remove_if(tx, |command, deadline, receipt| {
            if !matches!(command, FleetCommand::Positions(_))
                || receipt.axes.is_empty()
                || !receipt.axes.iter().all(|axis| {
                    axis.observed_at <= deadline
                        && matches!(
                            axis.adoption,
                            Adoption::Adopted | Adoption::AlreadySatisfied
                        )
                })
            {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "only a confirmed fleet position cycle can be retired",
                ));
            }
            Ok(())
        })?;
        if writer.generation() == Some(tx.generation) && !self.is_retired(tx) {
            self.retired_through = Some(tx);
        }
        Ok(())
    }

    fn submit_guarded<G>(
        &mut self,
        tx: Transaction,
        mut command: FleetCommand,
        end: Instant,
        guard: impl FnOnce() -> io::Result<G>,
    ) -> io::Result<FleetReceipt> {
        if let FleetCommand::Positions(goals) = &mut command {
            goals.sort_unstable_by_key(|goal| goal.id);
        }
        if let Some(receipt) = self.records.previous(tx, &command, end)? {
            return Ok(receipt.clone());
        }
        if self.is_retired(tx) {
            return Err(io::Error::new(
                io::ErrorKind::AlreadyExists,
                "fleet transaction number has been retired",
            ));
        }
        if Instant::now() >= end {
            return Err(io::ErrorKind::TimedOut.into());
        }
        let gate = self.frame_gate(Writer::Active(tx.generation));
        gate.admit()?;
        self.check_capacity(1)?;
        let scope = self.revocation.0.scope(tx.generation)?;
        let positions = match &command {
            FleetCommand::HoldAndEnable => None,
            FleetCommand::Positions(goals) => Some(self.positions_in_assembly_order(goals, scope)?),
        };
        if !self
            .cycle
            .as_ref()
            .is_some_and(|cycle| cycle.transaction == tx && cycle.deadline == end)
        {
            return Err(denied(
                "fleet command requires the same feedback cycle and deadline",
            ));
        }
        if Instant::now() >= end {
            return Err(io::ErrorKind::TimedOut.into());
        }
        let qualification = guard()?;
        // This check orders acceptance against fencing while qualification
        // still covers the original record. Its observation must precede
        // the final deadline check.
        gate.admit()?;
        if Instant::now() >= end {
            return Err(io::ErrorKind::TimedOut.into());
        }
        self.records.record(
            tx,
            command,
            end,
            FleetReceipt {
                transaction: tx,
                axes: Vec::new(),
            },
        );
        drop(qualification);
        let result = self
            .cycle
            .take()
            .unwrap()
            .states
            .and_then(|states| match positions {
                None => self.hold_and_enable(states, scope, end, &gate),
                Some(positions) => self
                    .prepare_positions(states, &positions, scope, end, &gate)
                    .map(|targets| self.write_wave(GOAL_REGISTER, targets, scope, end, &gate)),
            });
        let axes = result.unwrap_or_else(|error| {
            scope
                .indices(0..self.binding.joints.len(), 0)
                .map(|index| {
                    axis_outcome(
                        self.binding.joints[index].id,
                        Transmission::NotSent,
                        error.to_string(),
                    )
                })
                .collect()
        });
        if axes
            .iter()
            .any(|axis| axis.transmission != Transmission::NotSent)
            && axes.iter().any(|axis| {
                !matches!(
                    axis.adoption,
                    Adoption::Adopted | Adoption::AlreadySatisfied
                )
            })
        {
            self.revocation.0.fence(tx.generation, false);
        }
        let (_, receipt) = self.records.command_and_receipt(tx).unwrap();
        receipt.axes = axes;
        Ok(receipt.clone())
    }
}

impl CommandBackend for Fleet {
    type Command = FleetCommand;
    type Receipt = FleetReceipt;

    fn acquire(&mut self, deadline: Instant) -> io::Result<u64> {
        self.acquire_scope(Scope::ALL, deadline)
    }

    fn submit(
        &mut self,
        tx: Transaction,
        command: FleetCommand,
        end: Instant,
    ) -> io::Result<FleetReceipt> {
        self.submit_guarded(tx, command, end, || Ok(()))
    }

    fn query(&mut self, tx: Transaction) -> Option<&FleetReceipt> {
        self.records.query(tx)
    }

    fn revoke(&mut self, generation: u64, deadline: Instant) -> io::Result<()> {
        let result = self.revocation.revoke(generation, deadline);
        if !matches!(self.revocation.0.writer(), Writer::Active(_)) {
            self.cycle = None;
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn revocation_fences_before_protection_contention_or_expiry() {
        let admission = Arc::new(Admission {
            writer: AtomicU64::new(Writer::Active(7).word()),
            scope: Default::default(),
            revoking: Mutex::new(()),
            buses: Vec::new(),
        });
        let revocation = Revocation(Arc::clone(&admission));
        let _turn = admission.revoking.lock().unwrap();
        assert_eq!(
            revocation
                .revoke(7, Instant::now() + Duration::from_secs(1))
                .unwrap_err()
                .kind(),
            io::ErrorKind::WouldBlock
        );
        assert!(admission.writer() == Writer::Closing(7));
        assert!(
            admission
                .replace(Writer::Closing(7), Writer::Closed(7))
                .is_ok()
        );
        assert!(revocation.revoke(7, Instant::now()).is_ok());
        assert!(
            admission
                .replace(Writer::Closed(7), Writer::Active(8))
                .is_ok()
        );
        assert_eq!(
            revocation.revoke(7, Instant::now()).unwrap_err().kind(),
            io::ErrorKind::PermissionDenied
        );
        assert_eq!(
            revocation.revoke(8, Instant::now()).unwrap_err().kind(),
            io::ErrorKind::TimedOut
        );
        assert!(admission.writer() == Writer::Closing(8));
    }

    #[test]
    fn pending_fleet_protection_cannot_inherit_a_staged_successor_scope() {
        let scope = Scope([0b101, 0, 0, 0]);
        let generation = scope.generation(7);
        let admission = Arc::new(Admission {
            writer: AtomicU64::new(Writer::Idle.word()),
            scope: Default::default(),
            revoking: Mutex::new(()),
            buses: Vec::new(),
        });
        let revocation = Revocation(Arc::clone(&admission));
        let end = Instant::now() + Duration::from_secs(1);
        admission
            .activate(Writer::Idle, generation, scope, end)
            .unwrap();
        assert!(admission.scope(generation).unwrap() == scope);
        revocation.revoke(generation, end).unwrap();
        assert_eq!(
            revocation
                .revoke_all(generation, Instant::now())
                .unwrap_err()
                .kind(),
            io::ErrorKind::TimedOut
        );
        let successor = Scope([0b010, 0, 0, 0]);
        let next = successor.generation(8);
        assert_eq!(
            admission
                .activate(Writer::Closed(generation), next, successor, end)
                .unwrap_err()
                .kind(),
            io::ErrorKind::PermissionDenied
        );
        assert!(admission.scope(next).is_err());
        assert!(admission.scope(generation).is_err());
        revocation.revoke(generation, end).unwrap();
        assert!(admission.writer() == Writer::ClosingAll(generation, true));
        revocation.revoke_all(generation, end).unwrap();
        assert!(admission.writer() == Writer::ClosedAll(generation));
        admission
            .activate(Writer::ClosedAll(generation), next, successor, end)
            .unwrap();
        assert!(admission.scope(next).unwrap() == successor);
    }

    #[test]
    fn protection_slot_stays_available_when_normal_slot_is_full() {
        thread::spawn(|| {
            let mailbox = Mailbox::default();
            mailbox.worker.set(thread::current()).unwrap();
            let gate = FrameGate {
                admission: Arc::new(Admission {
                    writer: AtomicU64::new(Writer::Idle.word()),
                    scope: Default::default(),
                    revoking: Mutex::new(()),
                    buses: Vec::new(),
                }),
                expected: Writer::Idle,
            };
            let end = Instant::now() + Duration::from_secs(1);
            let normal = mailbox.post(Some(gate.clone()), end, |_| ()).unwrap();
            assert_eq!(
                mailbox
                    .post(Some(gate.clone()), end, |_| ())
                    .err()
                    .expect("normal slot was full")
                    .kind(),
                io::ErrorKind::WouldBlock
            );
            assert_eq!(
                mailbox
                    .post(Some(gate), Instant::now(), |_| ())
                    .err()
                    .expect("normal job expired")
                    .kind(),
                io::ErrorKind::TimedOut
            );
            let protection = mailbox.post(None, end, |_| ()).unwrap();
            drop(mailbox.next().unwrap());
            let now = Instant::now();
            assert_eq!(
                protection.receive_before(now).unwrap_err().kind(),
                io::ErrorKind::BrokenPipe
            );
            assert_eq!(
                normal.receive_before(now).unwrap_err().kind(),
                io::ErrorKind::TimedOut
            );
            drop(mailbox.next().unwrap());
            assert_eq!(
                normal.receive_before(now).unwrap_err().kind(),
                io::ErrorKind::BrokenPipe
            );
        })
        .join()
        .unwrap();
    }

    #[test]
    fn response_times_out_before_publication_and_preserves_ready_evidence() {
        thread::spawn(|| {
            let (reply, response) = Response::channel();
            let end = Instant::now() + Duration::from_millis(5);
            assert_eq!(
                response.receive_before(end).unwrap_err().kind(),
                io::ErrorKind::TimedOut
            );
            reply.send(17);
            assert_eq!(response.receive_before(end).unwrap(), 17);
        })
        .join()
        .unwrap();
    }
}
