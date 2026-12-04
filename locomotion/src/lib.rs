// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Locomotion policies for the versioned M3 actor observation and action contract.

mod engine;
mod onnx;
mod transition;

use crate::engine::Engine;
pub use crate::transition::{
    ActiveMotionAngularSpeed, TransitionDirection, TransitionLimits, TransitionSource,
};
use onboard_robot_control_sdk::{
    BodyObservation, ControlPolicy, FragmentOutput, JointFeedback, PolicyObservation,
    PolicyReference, PolicySnapshot, PolicyState, PrefixRequirement, TransitionSchedule,
};
use ort::session::ModelMetadata;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeMap,
    fs, io,
    num::{NonZeroU32, NonZeroUsize},
    path::Path,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

/// Observation snapshot words required by this policy.
pub const OBSERVATIONS: usize = 78;
/// Raw action words required by this policy.
pub const ACTIONS: usize = 23;

const POSITION: usize = 6;
const VELOCITY: usize = POSITION + ACTIONS;
const HISTORY: usize = VELOCITY + ACTIONS;
const COMMAND: usize = HISTORY + ACTIONS;
const CONTRACT: &str = "m3-walk-78x23-v1";
const TERMS: &str = "base_ang_vel,projected_gravity,joint_pos,joint_vel,actions,command";
const UNITS: [&str; 6] = ["rad/s", "unit", "rad", "rad/s", "unit", "m/s,m/s,rad/s"];
const RESET: &str = "zero_action_current_velocity_then_previous";

#[derive(Clone, Copy)]
enum Contract {
    Velocity,
    Transition,
}

impl Contract {
    fn name(self) -> &'static str {
        match self {
            Self::Velocity => CONTRACT,
            Self::Transition => "m3-transition-78x23-v1",
        }
    }

    fn semantics(self) -> &'static str {
        match self {
            Self::Velocity => "forward_m_per_s,lateral_m_per_s,yaw_rad_per_s",
            Self::Transition => transition::SEMANTICS,
        }
    }

    fn units(self) -> [&'static str; 6] {
        let mut units = UNITS;
        if matches!(self, Self::Transition) {
            units[5] = "unit,rad,m";
        }
        units
    }

    fn reset(self) -> &'static str {
        match self {
            Self::Velocity => RESET,
            Self::Transition => "entry_position_current_velocity_then_previous_target",
        }
    }
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Manifest {
    contract: String,
    model_version: String,
    sha256: String,
    input: TensorSpec,
    output: TensorSpec,
    observation_terms: String,
    observation_units: [String; 6],
    position_joints: [String; ACTIONS],
    velocity_joints: [String; ACTIONS],
    action_joints: [String; ACTIONS],
    reset: String,
}

#[derive(Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
struct TensorSpec {
    name: String,
    dtype: String,
    shape: [usize; 2],
}

/// A model joint and its calibrated fleet joint, in fleet order.
pub struct Joint<'a> {
    pub model_joint: &'a str,
    pub fleet_joint: &'a str,
}

/// The effective calibrated goal limits for one axis in fleet order.
pub struct JointGoalRange<'a> {
    pub fleet_joint: &'a str,
    pub limits_rad: [f64; 2],
}

struct Axis {
    fleet: String,
    position: usize,
    velocity: usize,
    action: usize,
    home: f32,
    offset: f32,
    scale: f32,
    bounds: Option<[f64; 2]>,
    entry: Option<f64>,
}

impl Axis {
    fn bind_goal_range(&mut self, range: &JointGoalRange<'_>) -> io::Result<()> {
        let [low, high] = range.limits_rad;
        if self.fleet != range.fleet_joint || !low.is_finite() || !high.is_finite() || low > high {
            return Err(invalid(
                "Walk goal range differs from the calibrated binding",
            ));
        }
        let (low, high) = self.bounds.map_or((low, high), |[model_low, model_high]| {
            (low.max(model_low), high.min(model_high))
        });
        if low > high {
            return Err(invalid(
                "Walk model and calibrated goal ranges do not overlap",
            ));
        }
        self.bounds = Some([low, high]);
        Ok(())
    }
}

/// The explicit process-wide ONNX Runtime selected by the assembly.
pub struct Runtime {
    _installed: (),
}

impl Runtime {
    /// Initialize the process with the selected shared library before loading any models.
    pub fn open(library: &Path) -> io::Result<Self> {
        engine::install_runtime(library)?;
        Ok(Self { _installed: () })
    }

    /// Verify the model, manifest and joint binding, then warm the reusable CPU session.
    pub fn load(
        &self,
        model: &Path,
        manifest: &Path,
        entry: WalkEntry,
        joints: &[Joint<'_>; ACTIONS],
        inference_threads: NonZeroUsize,
    ) -> io::Result<LocomotionPolicy> {
        let entry = entry.qualified()?;
        let mut walk = self.load_policy(model, manifest, joints, inference_threads, None)?;
        walk.walk_entry = Some(entry);
        Ok(walk)
    }

    /// Verify and warm a posture actor and its bound direction and reference.
    pub fn load_transition(
        &self,
        model: &Path,
        manifest: &Path,
        source: TransitionSource<'_>,
        joints: &[Joint<'_>; ACTIONS],
        inference_threads: NonZeroUsize,
    ) -> io::Result<LocomotionPolicy> {
        self.load_policy(model, manifest, joints, inference_threads, Some(source))
    }

    fn load_policy(
        &self,
        model: &Path,
        manifest: &Path,
        joints: &[Joint<'_>; ACTIONS],
        inference_threads: NonZeroUsize,
        source: Option<TransitionSource<'_>>,
    ) -> io::Result<LocomotionPolicy> {
        let manifest: Manifest = serde_json::from_slice(&fs::read(manifest)?)?;
        let (policy, _) = prepare(
            model,
            &manifest.model_version,
            Some(&manifest),
            joints,
            inference_threads,
            source,
        )?;
        Ok(policy)
    }

    /// Generate a Walk manifest after qualifying and warming the actual model.
    ///
    /// Pass the calibrated joint mapping in fleet order. The model author
    /// supplies an explicit version and selects this crate's Walk contract.
    pub fn export_manifest(
        &self,
        model: &Path,
        model_version: &str,
        joints: &[Joint<'_>; ACTIONS],
        inference_threads: NonZeroUsize,
    ) -> io::Result<Vec<u8>> {
        let (_, manifest) = prepare(model, model_version, None, joints, inference_threads, None)?;
        serde_json::to_vec_pretty(&manifest).map_err(Into::into)
    }

    /// Export a manifest using the same qualification as transition startup.
    pub fn export_transition_manifest(
        &self,
        model: &Path,
        model_version: &str,
        source: TransitionSource<'_>,
        joints: &[Joint<'_>; ACTIONS],
        inference_threads: NonZeroUsize,
    ) -> io::Result<Vec<u8>> {
        let (_, manifest) = prepare(
            model,
            model_version,
            None,
            joints,
            inference_threads,
            Some(source),
        )?;
        serde_json::to_vec_pretty(&manifest).map_err(Into::into)
    }
}

fn prepare(
    model: &Path,
    model_version: &str,
    expected: Option<&Manifest>,
    joints: &[Joint<'_>; ACTIONS],
    inference_threads: NonZeroUsize,
    source: Option<TransitionSource<'_>>,
) -> io::Result<(LocomotionPolicy, Manifest)> {
    let model = fs::read(model)?;
    let digest = format!("{:x}", Sha256::digest(&model));
    let contract = if source.is_some() {
        Contract::Transition
    } else {
        Contract::Velocity
    };
    if let Some(manifest) = expected {
        if manifest.sha256 != digest {
            return Err(invalid("Walk model SHA-256 differs from its manifest"));
        }
        manifest.validate(contract)?;
    }
    let metadata = onnx::qualify(&model, contract.semantics())?;
    let transition = source
        .map(|source| transition::Material::load(&metadata, source))
        .transpose()?;
    let (engine, axes, manifest) = Engine::load(
        &model,
        model_version,
        digest,
        expected,
        joints,
        inference_threads,
        transition.as_ref(),
    )?;
    Ok((
        LocomotionPolicy {
            digest: manifest.sha256.clone(),
            axes: Arc::new(axes),
            motion: transition.map(|material| Arc::new(material.motion)),
            walk_entry: None,
            terminal: None,
            engine: Mutex::new(engine),
        },
        manifest,
    ))
}

impl Manifest {
    fn inspect(
        model_version: &str,
        sha256: String,
        input: TensorSpec,
        output: TensorSpec,
        metadata: &ModelMetadata<'_>,
        contract: Contract,
    ) -> io::Result<Self> {
        let malformed = |key| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("invalid or missing Walk ONNX metadata {key}"),
            )
        };
        let observe = |key| metadata.custom(key).ok_or_else(|| malformed(key));
        let joints = |key| {
            observe(key)?
                .split(',')
                .map(str::to_owned)
                .collect::<Vec<_>>()
                .try_into()
                .map_err(|_| malformed(key))
        };
        Ok(Self {
            contract: contract.name().into(),
            model_version: model_version.into(),
            sha256,
            input,
            output,
            observation_terms: observe("observation_names")?,
            observation_units: contract.units().map(str::to_owned),
            position_joints: joints("joint_pos_names")?,
            velocity_joints: joints("joint_vel_names")?,
            action_joints: joints("joint_names")?,
            reset: contract.reset().into(),
        })
    }

    fn match_model(&self, inspected: &Self) -> io::Result<()> {
        if self.input != inspected.input || self.output != inspected.output {
            return Err(invalid(
                "Walk ONNX tensor contract differs from its manifest",
            ));
        }
        if self.observation_terms != inspected.observation_terms
            || self.position_joints != inspected.position_joints
            || self.velocity_joints != inspected.velocity_joints
            || self.action_joints != inspected.action_joints
        {
            return Err(invalid(
                "Walk ONNX semantic metadata differs from its manifest",
            ));
        }
        Ok(())
    }

    fn validate(&self, contract: Contract) -> io::Result<()> {
        if self.contract != contract.name()
            || self.model_version.trim().is_empty()
            || self.observation_terms != TERMS
            || self.observation_units != contract.units()
            || self.reset != contract.reset()
            || !self.input.valid(OBSERVATIONS)
            || !self.output.valid(ACTIONS)
        {
            return Err(invalid("unsupported Walk manifest contract"));
        }
        Ok(())
    }

    fn bind(
        &self,
        joints: &[Joint<'_>; ACTIONS],
        metadata: &ModelMetadata<'_>,
    ) -> io::Result<[Axis; ACTIONS]> {
        let home = model_vector(metadata, "default_joint_pos", false)?;
        let offset = model_vector(metadata, "action_offset", false)?;
        let scale = model_vector(metadata, "action_scale", true)?;
        if scale.contains(&0.0) {
            return Err(invalid("Walk model action scale contains zero"));
        }
        let bounds_key = "position_target_limits_rad";
        let invalid_bounds = || invalid("invalid Walk model position target bounds");
        let mut bounds: BTreeMap<String, [f64; 2]> = BTreeMap::new();
        // Use the key inventory to distinguish an omitted property from an
        // empty value, which the Runtime string lookup represents identically.
        let keys = metadata.custom_keys().map_err(io::Error::other)?;
        if keys.iter().any(|key| key == bounds_key) {
            let value = metadata.custom(bounds_key).ok_or_else(invalid_bounds)?;
            bounds = serde_json::from_str(&value).map_err(|_| invalid_bounds())?;
        }
        if bounds.iter().any(|(name, [low, high])| {
            !self.action_joints.contains(name)
                || !low.is_finite()
                || !high.is_finite()
                || low >= high
        }) {
            return Err(invalid_bounds());
        }

        let mut slots = [[false; ACTIONS]; 3];
        let mut bound = Vec::with_capacity(ACTIONS);
        for (index, joint) in joints.iter().enumerate() {
            if joint.fleet_joint.trim().is_empty()
                || joint.model_joint.trim().is_empty()
                || joint.model_joint.contains(',')
                || joints[..index]
                    .iter()
                    .any(|prior| prior.fleet_joint == joint.fleet_joint)
            {
                return Err(invalid("invalid Walk model or fleet joint identity"));
            }
            let orders = [
                &self.position_joints,
                &self.velocity_joints,
                &self.action_joints,
            ];
            let mut indexes = [0; 3];
            for ((order, used), index) in orders.into_iter().zip(&mut slots).zip(&mut indexes) {
                *index = order
                    .iter()
                    .position(|name| name == joint.model_joint)
                    .filter(|index| !std::mem::replace(&mut used[*index], true))
                    .ok_or_else(|| {
                        invalid("Walk joint order differs from the calibrated binding")
                    })?;
            }
            let action = indexes[2];
            bound.push(Axis {
                fleet: joint.fleet_joint.into(),
                position: indexes[0],
                velocity: indexes[1],
                action,
                home: home[action],
                offset: offset[action],
                scale: scale[action],
                bounds: bounds.get(joint.model_joint).copied(),
                entry: None,
            });
        }
        Ok(bound.try_into().unwrap_or_else(|_| unreachable!()))
    }
}

fn model_vector(
    metadata: &ModelMetadata<'_>,
    key: &'static str,
    scalar: bool,
) -> io::Result<[f32; ACTIONS]> {
    let malformed = || {
        io::Error::new(
            io::ErrorKind::InvalidData,
            format!("invalid or missing Walk ONNX metadata {key}"),
        )
    };
    let value = metadata.custom(key).ok_or_else(malformed)?;
    let entries: Vec<f32> = value
        .split(',')
        .map(|entry| entry.trim().parse())
        .collect::<Result<_, _>>()
        .map_err(|_| malformed())?;
    if !entries.iter().all(|entry| entry.is_finite()) {
        return Err(malformed());
    }
    if scalar && let [value] = entries.as_slice() {
        return Ok([*value; ACTIONS]);
    }
    entries.try_into().map_err(|_| malformed())
}

impl TensorSpec {
    fn valid(&self, width: usize) -> bool {
        !self.name.trim().is_empty() && self.dtype == "float32" && self.shape == [1, width]
    }
}

/// Initial velocity-mode posture admitted by the assembly. Joint targets come
/// from the selected actor's HOME after its binding has been verified.
#[derive(Clone, Copy, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct WalkEntry {
    pub projected_gravity: [f64; 3],
    pub gravity_error_rad: f64,
    pub joint_error_rad: f64,
    pub angular_speed_rad_per_s: f64,
}

impl WalkEntry {
    fn qualified(mut self) -> io::Result<Self> {
        let norm_squared = squared_norm(self.projected_gravity);
        if !((norm_squared - 1.0).abs() <= f64::EPSILON.sqrt()
            && (0.0..std::f64::consts::PI).contains(&self.gravity_error_rad)
            && self.gravity_error_rad > 0.0
            && self.joint_error_rad.is_finite()
            && self.joint_error_rad > 0.0
            && self.angular_speed_rad_per_s > 0.0
            && self.angular_speed_rad_per_s.powi(2).is_finite())
        {
            return Err(invalid("invalid Walk entry posture window"));
        }
        self.projected_gravity = self
            .projected_gravity
            .map(|axis| axis / norm_squared.sqrt());
        Ok(self)
    }
}

/// The loaded model and its fixed joint projection for one assembled mode.
pub struct LocomotionPolicy {
    digest: String,
    axes: Arc<[Axis; ACTIONS]>,
    motion: Option<Arc<transition::Motion>>,
    walk_entry: Option<WalkEntry>,
    terminal: Option<TerminalGoal>,
    engine: Mutex<Engine>,
}

struct TerminalGoal {
    slots: u32,
    compensation: f64,
    axes: [(f64, [f64; 2]); ACTIONS],
}

impl TerminalGoal {
    fn blend(
        &self,
        reference: PolicyReference<'_>,
        motion: Option<&transition::Motion>,
    ) -> Option<f64> {
        let remaining = match reference {
            PolicyReference::WalkPlan {
                remaining_slots,
                terminal_zero_slots,
                ..
            } if terminal_zero_slots >= self.slots => remaining_slots,
            PolicyReference::Transition { elapsed } => motion?.terminal_slots_remaining(elapsed)?,
            _ => return None,
        };
        if !(1..=self.slots).contains(&remaining) {
            return None;
        }
        let progress = f64::from(self.slots - remaining + 1) / f64::from(self.slots);
        Some(progress * progress * (3.0 - 2.0 * progress))
    }
}

impl LocomotionPolicy {
    /// Bind a loaded policy to the assembly's effective goal ranges.
    /// Call before creating policy state. Model-specific ranges can narrow the
    /// projection. Core and the hardware backend still qualify each target.
    pub fn with_goal_ranges(mut self, ranges: &[JointGoalRange<'_>; ACTIONS]) -> io::Result<Self> {
        let axes = Arc::get_mut(&mut self.axes).ok_or_else(|| {
            invalid("Walk goal ranges must be bound before creating policy state")
        })?;
        for (axis, range) in axes.iter_mut().zip(ranges) {
            axis.bind_goal_range(range)?;
        }
        Ok(self)
    }

    /// Bind the final plan segment to the receiving mode's loaded entry pose.
    /// Use the source mode's qualified grid and bind both goal ranges first.
    pub fn bind_terminal(
        &mut self,
        receiver: &Self,
        period: Duration,
        capacity: NonZeroU32,
        duration: Duration,
        compensation: f64,
    ) -> io::Result<()> {
        if period.is_zero()
            || duration.is_zero()
            || !duration.as_nanos().is_multiple_of(period.as_nanos())
            || !compensation.is_finite()
            || compensation < 0.0
        {
            return Err(invalid("invalid terminal plan timing or compensation"));
        }
        let slots = u32::try_from(duration.as_nanos() / period.as_nanos())
            .ok()
            .filter(|slots| *slots <= capacity.get())
            .ok_or_else(|| invalid("terminal segment exceeds the configured grid"))?;
        if let Some(motion) = &self.motion
            && (motion.schedule
                != (TransitionSchedule {
                    period,
                    slots: capacity,
                })
                || duration > motion.tail)
        {
            return Err(invalid(
                "terminal segment exceeds the transition tail or differs from its grid",
            ));
        }
        let mut axes = [(0.0, [0.0; 2]); ACTIONS];
        for ((destination, source), target) in axes
            .iter_mut()
            .zip(self.axes.iter())
            .zip(receiver.axes.iter())
        {
            let [source_low, source_high] = source.bounds.ok_or_else(missing)?;
            let [target_low, target_high] = target.bounds.ok_or_else(missing)?;
            let low = source_low.max(target_low);
            let high = source_high.min(target_high);
            let home = target.entry.unwrap_or_else(|| f64::from(target.home));
            if source.fleet != target.fleet || !(low..=high).contains(&home) {
                return Err(invalid(
                    "receiving entry pose differs from the shared axis bounds",
                ));
            }
            *destination = (home, [low, high]);
        }
        self.terminal = Some(TerminalGoal {
            slots,
            compensation,
            axes,
        });
        Ok(())
    }

    /// Reset the velocity observation history for a new activation.
    pub fn new_state(&self) -> Box<dyn PolicyState> {
        Box::new(History {
            axes: Arc::clone(&self.axes),
            motion: self.motion.clone(),
            previous: None,
        })
    }
}

impl ControlPolicy for LocomotionPolicy {
    fn validate_layout(
        &self,
        joints: &[&str],
        snapshot_words: usize,
        action_words: usize,
    ) -> io::Result<()> {
        if snapshot_words != OBSERVATIONS
            || action_words != ACTIONS
            || joints.len() != ACTIONS
            || joints
                .iter()
                .zip(self.axes.iter())
                .any(|(name, axis)| *name != axis.fleet)
        {
            return Err(invalid(
                "Walk workspaces or fleet order differ from the loaded binding",
            ));
        }
        Ok(())
    }

    fn model_sha256(&self) -> Option<&str> {
        Some(&self.digest)
    }

    fn transition_schedule(&self) -> Option<TransitionSchedule> {
        self.motion.as_ref().map(|motion| motion.schedule)
    }

    fn support_tail_slots(&self) -> Option<std::num::NonZeroU32> {
        self.terminal
            .as_ref()
            .and_then(|goal| goal.slots.try_into().ok())
    }

    fn qualify_entry(&self, feedback: &dyn JointFeedback, body: BodyObservation) -> io::Result<()> {
        if let Some(motion) = &self.motion {
            return qualify_transition_entry(motion, &self.axes, feedback, body);
        }
        let entry = self.walk_entry.ok_or_else(missing)?;
        let gravity = body.projected_gravity;
        let length = squared_norm(gravity).sqrt();
        let alignment = gravity
            .into_iter()
            .zip(entry.projected_gravity)
            .map(|(actual, target)| actual * target)
            .sum::<f64>();
        let angular_speed_squared = squared_norm(body.angular_velocity_rad_per_s);
        if !length.is_finite()
            || length == 0.0
            || alignment < length * entry.gravity_error_rad.cos()
            || !angular_speed_squared.is_finite()
            || angular_speed_squared > entry.angular_speed_rad_per_s.powi(2)
        {
            return Err(invalid(
                "Walk body feedback is outside the qualified entry window",
            ));
        }
        qualify_entry_joints(&self.axes, feedback, entry.joint_error_rad, |axis| {
            Ok(f64::from(axis.home))
        })
    }

    fn evaluate(
        &self,
        snapshot: PolicySnapshot<'_>,
        output: &mut FragmentOutput<'_>,
    ) -> io::Result<()> {
        if !matches!(
            (&self.motion, snapshot.observation.reference),
            (
                None,
                PolicyReference::Walk(_) | PolicyReference::WalkPlan { .. }
            ) | (Some(_), PolicyReference::Transition { .. })
        ) || snapshot.observation.body.is_none()
        {
            return Err(missing());
        }
        let state: &[f64; OBSERVATIONS] = snapshot.state.try_into().map_err(|_| missing())?;
        let input = state.map(|value| value as f32);
        if !input.iter().all(|value| value.is_finite()) {
            return Err(missing());
        }
        if Instant::now() >= snapshot.observation.cutoff {
            return Err(io::ErrorKind::TimedOut.into());
        }
        let mut engine = self
            .engine
            .try_lock()
            .map_err(|_| io::ErrorKind::WouldBlock)?;
        let action = engine.run(&input)?;
        let step = output.step(0).ok_or_else(missing)?;
        let raw: &mut [f64; ACTIONS] = step.raw_action.try_into().map_err(|_| missing())?;
        let positions: &mut [f64; ACTIONS] =
            step.positions_rad.try_into().map_err(|_| missing())?;
        let terminal = self.terminal.as_ref().and_then(|goal| {
            goal.blend(snapshot.observation.reference, self.motion.as_deref())
                .map(|blend| (goal, blend))
        });
        *raw = action.map(f64::from);
        for (index, (position, axis)) in positions.iter_mut().zip(self.axes.iter()).enumerate() {
            let target = action[axis.action] * axis.scale + axis.offset;
            if !target.is_finite() {
                return Err(missing());
            }
            let target = f64::from(target);
            *position = axis
                .bounds
                .map_or(target, |[low, high]| target.clamp(low, high));
            if let Some((goal, blend)) = terminal {
                let sample = snapshot
                    .observation
                    .feedback
                    .sample(index)
                    .ok_or_else(missing)?;
                let (home, [low, high]) = goal.axes[index];
                let corrected = home + goal.compensation * (home - sample.position_rad);
                let adjusted = (1.0 - blend) * *position + blend * corrected;
                if sample.joint != axis.fleet || !adjusted.is_finite() {
                    return Err(missing());
                }
                *position = adjusted.clamp(low, high);
            }
            if self.motion.is_some() {
                raw[axis.action] = (*position - f64::from(axis.offset)) / f64::from(axis.scale);
            }
        }
        *step.prefix = Some(
            snapshot
                .observation
                .adopted
                .last()
                .map_or(PrefixRequirement::Any, |prior| {
                    PrefixRequirement::PreviousAdoption(prior.transaction)
                }),
        );
        Ok(())
    }
}

struct History {
    axes: Arc<[Axis; ACTIONS]>,
    motion: Option<Arc<transition::Motion>>,
    previous: Option<(u64, [f64; ACTIONS])>,
}

impl PolicyState for History {
    fn advance(
        &mut self,
        observation: PolicyObservation<'_>,
        snapshot: &mut [f64],
    ) -> io::Result<()> {
        let snapshot: &mut [f64; OBSERVATIONS] = snapshot.try_into().map_err(|_| missing())?;
        let body = observation.body.ok_or_else(missing)?;
        let first = observation.sequence == 0;
        let command = match (&self.motion, observation.reference) {
            (
                None,
                PolicyReference::Walk(velocity) | PolicyReference::WalkPlan { velocity, .. },
            ) => [
                velocity.forward_m_per_s,
                velocity.lateral_m_per_s,
                velocity.yaw_rad_per_s,
            ],
            (Some(motion), PolicyReference::Transition { elapsed }) => {
                let command = motion.command(elapsed);
                if first {
                    qualify_transition_entry(motion, &self.axes, observation.feedback, body)?;
                } else if !motion.qualifies(body, command[1], elapsed) {
                    return Err(invalid(
                        "transition body feedback is outside the qualified window",
                    ));
                }
                command.map(f64::from)
            }
            _ => return Err(missing()),
        };
        if observation.feedback.joint_count() != ACTIONS {
            return Err(missing());
        }
        snapshot[..3].copy_from_slice(&body.angular_velocity_rad_per_s);
        snapshot[3..POSITION].copy_from_slice(&body.projected_gravity);
        let mut velocities = [0.0; ACTIONS];
        let mut entry_action = [0.0; ACTIONS];
        for (index, axis) in self.axes.iter().enumerate() {
            let sample = observation.feedback.sample(index).ok_or_else(missing)?;
            snapshot[POSITION + axis.position] = sample.position_rad - f64::from(axis.home);
            velocities[axis.velocity] = sample.velocity_rad_per_s.ok_or_else(missing)?;
            if first && self.motion.is_some() {
                entry_action[axis.action] =
                    (sample.position_rad - f64::from(axis.offset)) / f64::from(axis.scale);
            }
        }
        let previous = self.previous.replace((observation.sequence, velocities));
        let velocity = match previous {
            None if observation.sequence == 0 => velocities,
            Some((prior, velocity)) if prior.checked_add(1) == Some(observation.sequence) => {
                velocity
            }
            _ => return Err(missing()),
        };
        snapshot[VELOCITY..HISTORY].copy_from_slice(&velocity);
        let action = match observation.previous_action {
            Some(action) => action.try_into().map_err(|_| missing())?,
            None if self.motion.is_none() || first => &entry_action,
            None => return Err(missing()),
        };
        snapshot[HISTORY..COMMAND].copy_from_slice(action);
        snapshot[COMMAND..].copy_from_slice(&command);
        Ok(())
    }
}

fn squared_norm(vector: [f64; 3]) -> f64 {
    vector.into_iter().map(|value| value * value).sum()
}

fn qualify_transition_entry(
    motion: &transition::Motion,
    axes: &[Axis; ACTIONS],
    feedback: &dyn JointFeedback,
    body: BodyObservation,
) -> io::Result<()> {
    if !motion.qualifies(body, motion.command(Duration::ZERO)[1], Duration::ZERO) {
        return Err(invalid(
            "transition body feedback is outside the qualified entry window",
        ));
    }
    qualify_entry_joints(axes, feedback, motion.entry_joint_error_rad, |axis| {
        axis.entry.ok_or_else(missing)
    })
}

fn qualify_entry_joints(
    axes: &[Axis; ACTIONS],
    feedback: &dyn JointFeedback,
    tolerance: f64,
    target: impl Fn(&Axis) -> io::Result<f64>,
) -> io::Result<()> {
    if feedback.joint_count() != ACTIONS {
        return Err(missing());
    }
    for (index, axis) in axes.iter().enumerate() {
        let sample = feedback.sample(index).ok_or_else(missing)?;
        let error = (sample.position_rad - target(axis)?).abs();
        if sample.joint != axis.fleet || !error.is_finite() || error > tolerance {
            return Err(invalid(
                "motion entry joints differ from the bound initial posture",
            ));
        }
    }
    Ok(())
}

fn invalid(reason: &'static str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, reason)
}

fn missing() -> io::Error {
    io::ErrorKind::InvalidData.into()
}

#[cfg(test)]
mod tests {
    use super::{ACTIONS, Axis, JointGoalRange, PolicyReference, TerminalGoal};
    use onboard_robot_control_sdk::BodyVelocity;

    #[test]
    fn terminal_blend_uses_the_admitted_zero_suffix() {
        let goal = TerminalGoal {
            slots: 4,
            compensation: 0.0,
            axes: [(0.0, [0.0; 2]); ACTIONS],
        };
        let velocity = BodyVelocity {
            forward_m_per_s: 0.0,
            lateral_m_per_s: 0.0,
            yaw_rad_per_s: 0.0,
        };
        let plan = |remaining_slots, terminal_zero_slots| PolicyReference::WalkPlan {
            velocity,
            remaining_slots,
            terminal_zero_slots,
        };
        for reference in [
            PolicyReference::Walk(velocity),
            plan(11, 6),
            plan(5, 6),
            plan(3, 3),
            plan(4, 0),
            plan(0, 6),
        ] {
            assert_eq!(goal.blend(reference, None), None);
        }
        assert_eq!(goal.blend(plan(4, 6), None), Some(0.15625));
        assert_eq!(goal.blend(plan(1, 6), None), Some(1.0));
    }

    fn axis(bounds: Option<[f64; 2]>) -> Axis {
        Axis {
            fleet: String::from("ankle"),
            position: 0,
            velocity: 0,
            action: 0,
            home: 0.0,
            offset: 0.0,
            scale: 1.0,
            bounds,
            entry: None,
        }
    }

    #[test]
    fn goal_range_intersects_model_limits() {
        let mut axis = axis(Some([-0.1, 0.3]));
        axis.bind_goal_range(&JointGoalRange {
            fleet_joint: "ankle",
            limits_rad: [-0.2, 0.2],
        })
        .unwrap();
        assert_eq!(axis.bounds, Some([-0.1, 0.2]));
    }

    #[test]
    fn single_calibrated_goal_is_valid() {
        let mut axis = axis(Some([-0.1, 0.3]));
        axis.bind_goal_range(&JointGoalRange {
            fleet_joint: "ankle",
            limits_rad: [0.2, 0.2],
        })
        .unwrap();
        assert_eq!(axis.bounds, Some([0.2, 0.2]));
    }

    #[test]
    fn invalid_goal_ranges_leave_axis_unqualified() {
        let mut axis = axis(Some([0.1, 0.2]));
        for (fleet_joint, limits_rad) in [
            ("other", [-0.2, 0.2]),
            ("ankle", [0.2, -0.2]),
            ("ankle", [f64::NEG_INFINITY, 0.2]),
            ("ankle", [-0.2, 0.05]),
        ] {
            assert!(
                axis.bind_goal_range(&JointGoalRange {
                    fleet_joint,
                    limits_rad,
                })
                .is_err()
            );
            assert_eq!(axis.bounds, Some([0.1, 0.2]));
        }
    }
}
