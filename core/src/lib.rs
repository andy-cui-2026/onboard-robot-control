// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Reference control service. Composition injects a validated fleet, run binding and record path.

mod binding;
mod body;
mod cycle;
mod cycle_queue;
mod device;
mod gimbal;
mod grant;
pub use gimbal::{GimbalBody, GimbalDevice};
mod observation;
pub use observation::ObservationPermit;
mod operation_wait;
mod playback;
mod policy;
mod record;
mod session;
mod stop_window;
mod teaching_capture;
mod tracking;
use binding::{BoundJoint, SessionSource, invalid};
pub use binding::{
    DeviceBinding, FleetBinding, FleetMode, FleetScope, GimbalBodyMode, GimbalMode,
    JointPositionCondition, JointRange, MissingCandidate, Mode, ModeScope, PlaybackJoint,
    PolicyMode, PrefixEvidence, ReferenceInput, ReferenceKind, RunBinding, RunConfig, Source,
    SourceRole, TrackingMode,
};
pub use body::{BodyFeedback, TransitionInput, WalkAcceleration, WalkInput};
pub use device::{
    Device as ManagedHardware, FleetCancelReset, FleetHandbackNotice, FleetStopRead, FleetStopTime,
    read_host_stop,
};
pub use stop_window::FleetStopConfirmation;

use device::Device;
use grant::GateState;
use onboard_hardware_sdk::joint::FleetControl;
use onboard_robot_control_sdk::{Deadline, ReleaseTarget, monotonic_ns};
use record::Record;
use std::{
    io,
    path::Path,
    sync::{Arc, Mutex},
    thread::{self, JoinHandle, Thread},
    time::{Duration, Instant},
};

pub struct Core<B: Device> {
    binding: RunBinding,
    joints: Vec<BoundJoint>,
    boot: String,
    anchor: (Instant, u64),
    record: Record,
    feed: Arc<observation::Feed>,
    body_observations: Option<observation::BodySource>,
    gimbal_attitude: Option<gimbal::GimbalAttitudeSource>,
    ordinary: Mutex<B>,
    stop_read: B::StopRead,
    fleet_handback: Option<Arc<FleetHandbackNotice>>,
    fleet_cancel_reset: Option<FleetCancelReset<B::Revocation>>,
    revoke: B::Revocation,
    policy_workers: Mutex<Vec<std::thread::JoinHandle<()>>>,
    workers: Mutex<Vec<JoinHandle<()>>>,
    gate: Mutex<GateState>,
    releasing: Mutex<std::collections::BTreeMap<(String, u64), ReleaseTarget>>,
    next_connection: std::sync::atomic::AtomicU64,
}

struct DeviceProjections<StopRead, Revocation> {
    stop_read: StopRead,
    fleet_handback: Option<Arc<FleetHandbackNotice>>,
    fleet_cancel_reset: Option<FleetCancelReset<Revocation>>,
    body_observations: Option<observation::BodySource>,
    gimbal_attitude: Option<gimbal::GimbalAttitudeSource>,
}

impl<B: FleetControl + Send + 'static> Core<B> {
    /// Check the run configuration before calling the assembly's fleet opener.
    /// Qualify the actual capabilities before opening the control record.
    pub fn open_with(
        binding: RunBinding,
        record_path: &Path,
        open_fleet: impl FnOnce() -> io::Result<(B, FleetStopRead<B>)>,
    ) -> io::Result<Arc<Self>> {
        Self::open_managed_fleet(binding, record_path, open_fleet, None, false)
    }

    /// Open a fleet and publish its committed handbacks to the assembly.
    /// Supply a new notice for this service instance.
    pub fn open_with_handback(
        binding: RunBinding,
        record_path: &Path,
        open_fleet: impl FnOnce() -> io::Result<(B, FleetStopRead<B>)>,
        notice: Arc<FleetHandbackNotice>,
    ) -> io::Result<Arc<Self>> {
        Self::open_managed_fleet(binding, record_path, open_fleet, Some(notice), false)
    }

    /// Open the managed Fleet with its requested observation and handback projections.
    pub fn open_managed_fleet(
        binding: RunBinding,
        record_path: &Path,
        open_fleet: impl FnOnce() -> io::Result<(B, FleetStopRead<B>)>,
        notice: Option<Arc<FleetHandbackNotice>>,
        body_observations: bool,
    ) -> io::Result<Arc<Self>> {
        Self::open_managed_fleet_with_cancel_reset(
            binding,
            record_path,
            open_fleet,
            notice,
            None,
            body_observations,
        )
    }

    /// Configure a verified simulation reset as the explicit cancellation operation.
    pub fn open_managed_fleet_with_cancel_reset(
        binding: RunBinding,
        record_path: &Path,
        open_fleet: impl FnOnce() -> io::Result<(B, FleetStopRead<B>)>,
        notice: Option<Arc<FleetHandbackNotice>>,
        cancel_reset: Option<FleetCancelReset<B::Revocation>>,
        body_observations: bool,
    ) -> io::Result<Arc<Self>> {
        if notice.is_some() && cancel_reset.is_some() {
            return Err(invalid(
                "Fleet cancellation requires a single device completion path",
            ));
        }
        let boot = std::fs::read_to_string("/proc/sys/kernel/random/boot_id")?
            .trim()
            .to_owned();
        binding.validate_config()?;
        let DeviceBinding::Fleet(fleet_binding) = &binding.config.device else {
            return Err(invalid("fleet host requires a joint or fleet run binding"));
        };
        let body_source = body_observations
            .then(|| observation::BodySource::bind(&binding.config.modes))
            .transpose()?;
        let (fleet, stop_read) = open_fleet()?;
        let joints = fleet_binding.bind_device(fleet.capabilities(), &binding.config.modes)?;
        let revoke = fleet.revocation();
        Self::open_device(
            binding,
            fleet,
            revoke,
            DeviceProjections {
                stop_read,
                fleet_handback: notice,
                fleet_cancel_reset: cancel_reset,
                body_observations: body_source,
                gimbal_attitude: None,
            },
            joints,
            boot,
            record_path,
        )
    }
}

impl<B: Device> Core<B> {
    /// The installed identity used to authorize observation sockets.
    pub fn observation_binding(&self) -> &str {
        &self.binding.config.identity
    }

    fn open_device(
        binding: RunBinding,
        ordinary: B,
        revoke: B::Revocation,
        projections: DeviceProjections<B::StopRead, B::Revocation>,
        joints: Vec<BoundJoint>,
        boot: String,
        record_path: &Path,
    ) -> io::Result<Arc<Self>> {
        let feed = Arc::new(observation::Feed::new(binding.config.observation_readers)?);
        let record = Record::open(
            record_path,
            Arc::clone(&feed),
            projections.fleet_cancel_reset.is_some(),
        )?;
        let unresolved = record.occupied()?;
        let core = Arc::new(Self {
            binding,
            joints,
            boot,
            anchor: (Instant::now(), monotonic_ns()),
            record,
            feed,
            body_observations: projections.body_observations,
            gimbal_attitude: projections.gimbal_attitude,
            ordinary: Mutex::new(ordinary),
            stop_read: projections.stop_read,
            fleet_handback: projections.fleet_handback,
            fleet_cancel_reset: projections.fleet_cancel_reset,
            policy_workers: Mutex::new(Vec::new()),
            workers: Mutex::default(),
            revoke,
            gate: Mutex::new(GateState::new(!unresolved.is_empty())),
            releasing: Mutex::default(),
            next_connection: 0.into(),
        });
        core.reconcile(unresolved)?;
        Ok(core)
    }

    fn spawn_worker(&self, work: impl FnOnce() + Send + 'static) -> Thread {
        let mut workers = self.workers.lock().unwrap();
        workers.retain(|worker| !worker.is_finished());
        let worker = thread::spawn(work);
        let handle = worker.thread().clone();
        workers.push(worker);
        handle
    }

    /// Join the binding's background work after draining and closing its sessions.
    pub fn join_workers(&self) -> io::Result<()> {
        {
            let gate = self.gate.lock().unwrap();
            if gate.admitting || !matches!(gate.phase, grant::Gate::Free) || gate.operations != 0 {
                return Err(io::ErrorKind::WouldBlock.into());
            }
        }
        let workers = std::mem::take(&mut *self.workers.lock().unwrap());
        let policy = std::mem::take(&mut *self.policy_workers.lock().unwrap());
        for worker in &workers {
            worker.thread().unpark();
        }
        let mut result = Ok(());
        for worker in workers.into_iter().chain(policy) {
            if worker.join().is_err() {
                result = Err(io::Error::other("control background worker panicked"));
            }
        }
        result
    }

    fn deadline(&self, until: &Deadline) -> io::Result<Instant> {
        let anchor = Instant::now();
        if until.boot != self.boot {
            return Err(invalid("deadline belongs to another boot"));
        }
        let ns = until
            .ns
            .checked_sub(monotonic_ns())
            .filter(|ns| *ns > 0)
            .ok_or_else(|| invalid("deadline expired"))?;
        anchor
            .checked_add(Duration::from_nanos(ns))
            .ok_or_else(|| invalid("deadline out of range"))
    }

    fn instant_at(&self, timestamp: u64) -> Option<Instant> {
        let (anchor, ns) = self.anchor;
        let delta = Duration::from_nanos(ns.abs_diff(timestamp));
        if timestamp >= ns {
            anchor.checked_add(delta)
        } else {
            anchor.checked_sub(delta)
        }
    }

    fn stamp(&self, observed_at: Instant) -> io::Result<Deadline> {
        let (base, ns) = self.anchor;
        let delta = u64::try_from(
            observed_at
                .max(base)
                .duration_since(observed_at.min(base))
                .as_nanos(),
        )
        .map_err(io::Error::other)?;
        let ns = if observed_at >= base {
            ns.checked_add(delta)
        } else {
            ns.checked_sub(delta)
        }
        .ok_or_else(|| invalid("observation timestamp out of range"))?;
        Ok(Deadline {
            boot: self.boot.clone(),
            ns,
        })
    }
}
