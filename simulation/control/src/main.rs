// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod fleet;
mod motion;
mod motion_witness;
mod observer;
mod plant;
mod snapshots;

use onboard_hardware_sdk::joint::{Binding, Joint};
use onboard_robot_control_assembly as locomotion;
use onboard_robot_control_runtime::{
    BodyFeedback, FleetHandbackNotice, FleetStopConfirmation, FleetTrackingPolicy, JointRange,
    RuntimeHost,
};
use rustix::thread::CpuSet;
use serde::{Deserialize, Serialize};
use std::{
    cell::{Cell, RefCell},
    collections::BTreeSet,
    env, fs, io,
    num::NonZeroUsize,
    path::PathBuf,
    sync::Arc,
    time::Duration,
};

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Hardware {
    scene: FrozenAsset,
    scenario: serde_json::Value,
    period: Duration,
    #[serde(skip_serializing)]
    robot_pose: Option<RobotPoseOutput>,
    #[serde(skip_serializing)]
    receipt_capacity: NonZeroUsize,
    joints: Vec<Axis>,
    initial_pose: FrozenAsset,
    #[serde(skip_serializing)]
    motion: Option<motion::Settings>,
    #[serde(skip_serializing)]
    observer_cpus: Option<Vec<usize>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    head_axes: Option<FrozenAsset>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct FrozenAsset {
    #[serde(skip_serializing)]
    path: PathBuf,
    sha256: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RobotPoseOutput {
    socket_path: PathBuf,
    reader_uid: u32,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Axis {
    id: u8,
    name: String,
    limits_rad: [f64; 2],
}

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Attitude {
    SameStep,
}

fn locomotion_mode<'a, P: std::borrow::Borrow<locomotion::LocomotionProfile>>(
    tracking: &'a FleetTrackingPolicy<P>,
) -> locomotion::LocomotionMode<'a> {
    locomotion::LocomotionMode {
        name: &tracking.name,
        period: tracking.period,
        slots: tracking.slots,
        profile: tracking.policy.borrow(),
    }
}

impl Hardware {
    fn qualify_stop(&self, stop: FleetStopConfirmation) -> io::Result<()> {
        let path = locomotion::installed_asset(&self.scene.path)?;
        let timestep = plant::frozen_timestep(&path, &self.scene.sha256, self.period)?;
        Self::qualify_stop_timestep(stop, timestep)
    }

    fn qualify_stop_timestep(stop: FleetStopConfirmation, timestep: Duration) -> io::Result<()> {
        if stop.max_sample_gap < timestep {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "Fleet stop sample gap is shorter than the frozen MuJoCo timestep",
            ));
        }
        Ok(())
    }

    fn prepare(self) -> io::Result<(Self, Vec<(String, JointRange)>)> {
        let mut names = BTreeSet::new();
        let mut ids = BTreeSet::new();
        if self.joints.is_empty()
            || self.period.is_zero()
            || !self.joints.iter().all(|joint| {
                let [min, max] = joint.limits_rad;
                !joint.name.is_empty()
                    && names.insert(joint.name.clone())
                    && ids.insert(joint.id)
                    && min.is_finite()
                    && max.is_finite()
                    && min < max
            })
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "Invalid MuJoCo axis binding or period",
            ));
        }
        let ranges = self
            .joints
            .iter()
            .map(|joint| {
                let [min_rad, max_rad] = joint.limits_rad;
                (
                    joint.name.clone(),
                    JointRange {
                        device_id: joint.id,
                        min_rad,
                        max_rad,
                    },
                )
            })
            .collect();
        Ok((self, ranges))
    }

    fn locomotion_axis_count(&self) -> io::Result<usize> {
        self.joints
            .len()
            .checked_sub(if self.head_axes.is_some() { 3 } else { 0 })
            .filter(|&count| count > 0)
            .ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "Simulation has no locomotion axes",
                )
            })
    }

    fn open_plant(
        &self,
        robot_pose: Option<&RobotPoseOutput>,
        observer_cpus: Option<CpuSet>,
    ) -> io::Result<(plant::Plant, Option<plant::GroundPlane>)> {
        let initial_path = locomotion::installed_asset(&self.initial_pose.path)?;
        let scene_path = locomotion::installed_asset(&self.scene.path)?;
        let head = self
            .head_axes
            .as_ref()
            .map(|asset| -> io::Result<String> {
                use sha2::{Digest, Sha256};
                let data = fs::read(locomotion::installed_asset(&asset.path)?)?;
                if format!("{:x}", Sha256::digest(&data)) != asset.sha256 {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "The simulation head axes do not match the Profile",
                    ));
                }
                String::from_utf8(data).map_err(io::Error::other)
            })
            .transpose()?;
        let robot_pose = robot_pose
            .map(|output| {
                self.motion
                    .as_ref()
                    .map(|motion| {
                        (
                            output.socket_path.as_path(),
                            output.reader_uid,
                            motion.run_binding.as_str(),
                        )
                    })
                    .ok_or_else(|| {
                        io::Error::new(
                            io::ErrorKind::InvalidInput,
                            "Robot pose requires the run binding",
                        )
                    })
            })
            .transpose()?;
        let plant = plant::Plant::open(
            &scene_path,
            &self.scene.sha256,
            &self.scenario,
            (&initial_path, &self.initial_pose.sha256),
            self.period,
            robot_pose,
            observer_cpus,
            head.as_deref(),
        )?;
        if !plant
            .joints
            .iter()
            .eq(self.joints.iter().map(|joint| &joint.name))
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "The configured axes do not match the frozen MuJoCo joint order",
            ));
        }
        if plant.joint_limits.len() != self.joints.len()
            || self
                .joints
                .iter()
                .zip(&plant.joint_limits)
                .any(|(axis, &[lo, hi])| {
                    let [min, max] = axis.limits_rad;
                    !(lo <= min && max <= hi)
                })
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "The configured limits exceed the MuJoCo joint ranges",
            ));
        }
        let ground = self
            .motion
            .as_ref()
            .and_then(|settings| settings.transition_ground_geom.as_deref())
            .map(|name| plant.ground_plane(name))
            .transpose()?;
        Ok((plant, ground))
    }

    fn open(
        self,
        body: BodyFeedback,
        handback: Arc<FleetHandbackNotice>,
    ) -> io::Result<(fleet::Fleet, Option<motion::Provider>)> {
        let observer_cpus = self
            .observer_cpus
            .as_deref()
            .map(observer::cpu_set)
            .transpose()?;
        let (plant, ground) = self.open_plant(self.robot_pose.as_ref(), observer_cpus)?;
        let locomotion_axis_count = self.locomotion_axis_count()?;
        let binding = Binding {
            joints: self
                .joints
                .into_iter()
                .map(|axis| Joint {
                    id: axis.id,
                    name: axis.name,
                    position_limits_rad: Some(axis.limits_rad),
                    identified: true,
                })
                .collect(),
        };
        let source = if let Some(settings) = self.motion {
            let capture = Arc::new(motion::Capture::default());
            let provider = motion::Provider::start(
                settings,
                self.scene.sha256,
                binding.joints[..locomotion_axis_count]
                    .iter()
                    .map(|joint| joint.name.clone())
                    .collect(),
                self.period,
                plant.substeps,
                Arc::clone(&capture),
                observer_cpus,
                ground,
            )?;
            Some((capture, provider))
        } else {
            None
        };
        let (capture, provider) = source.unzip();
        let fleet = fleet::Fleet::new(
            plant,
            binding,
            body,
            self.receipt_capacity,
            capture,
            handback,
            observer_cpus,
        )?;
        Ok((fleet, provider))
    }
}

fn main() -> io::Result<()> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    if args == ["check-motion-evidence"] {
        return locomotion::motion_qualification::check(
            io::stdin().lock(),
            io::stdout().lock(),
            locomotion::motion_qualification::RuntimeTarget::LinuxX86_64,
        );
    }
    if let [action, config_flag, config, mode_flag, mode] = args.as_slice()
        && let Some(action @ ("check-world" | "check-policy" | "describe-policy")) = action.to_str()
        && config_flag == "--config"
        && mode_flag == "--mode"
    {
        let mode = mode
            .to_str()
            .filter(|mode| !mode.is_empty())
            .ok_or(io::ErrorKind::InvalidInput)?;
        let selected = onboard_robot_control_runtime::fleet_policy::<
            Hardware,
            locomotion::LocomotionProfile,
            locomotion::Setup<Attitude>,
        >(&fs::read(config)?, mode)?;
        let stop = selected.protection.stop_confirmation();
        if action == "check-world" {
            let (fleet, _) = selected.fleet.prepare()?;
            let (plant, _) = fleet.open_plant(None, None)?;
            return Hardware::qualify_stop_timestep(stop, plant.timestep);
        }
        let policy = selected.policy;
        selected.fleet.qualify_stop(stop)?;
        let setup = selected
            .policy_setup
            .ok_or_else(locomotion::missing_setup)?;
        if action == "describe-policy" {
            policy.describe(
                &setup,
                &selected.binding,
                mode,
                &selected.control_socket,
                selected.mode_index,
            );
            return Ok(());
        }
        let receipt_capacity = selected.fleet.receipt_capacity;
        let hardware = serde_json::to_value(&selected.fleet).map_err(io::Error::other)?;
        let locomotion_axis_count = selected.fleet.locomotion_axis_count()?;
        let (_, joints) = selected.fleet.prepare()?;
        let peers = selected
            .peers
            .iter()
            .map(locomotion_mode)
            .collect::<Vec<_>>();
        let policy = locomotion::LocomotionMode {
            name: mode,
            period: selected.period,
            slots: selected.slots,
            profile: &policy,
        };
        return locomotion::report_check(
            &selected.binding,
            mode,
            selected.period,
            selected.slots,
            receipt_capacity,
            policy.check(
                &peers,
                &setup,
                &joints[..locomotion_axis_count],
                &selected.protection,
                hardware,
            )?,
        );
    }
    let body = Cell::new(None);
    let fleet_layout = RefCell::new(Vec::new());
    let mut motion_provider = None;
    let handback = Arc::new(FleetHandbackNotice::default());
    let host = RuntimeHost::command_line().with_fleet_handback(Arc::clone(&handback));
    host.run_fleet(
        |hardware: &Hardware, reserved| {
            if hardware.motion.as_ref().is_some_and(|settings| {
                !settings.socket_path.is_absolute() || reserved.contains(&settings.socket_path)
            }) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "MuJoCo motion requires a distinct absolute socket path",
                ));
            }
            if let Some(output) = &hardware.robot_pose
                && (!output.socket_path.is_absolute()
                    || reserved.contains(&output.socket_path)
                    || hardware
                        .motion
                        .as_ref()
                        .is_some_and(|motion| motion.socket_path == output.socket_path))
            {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "MuJoCo robot pose requires a distinct absolute socket path",
                ));
            }
            Ok(())
        },
        |hardware: Hardware, stop| {
            hardware.qualify_stop(stop)?;
            let locomotion_axis_count = hardware.locomotion_axis_count()?;
            let (fleet, joints) = hardware.prepare()?;
            fleet_layout.replace(joints[..locomotion_axis_count].to_vec());
            Ok((fleet, joints))
        },
        |hardware, deadline| {
            let feedback = body.take().ok_or_else(locomotion::missing_setup)?;
            let (fleet, provider) = hardware.open(feedback, handback)?;
            if std::time::Instant::now() >= deadline {
                return Err(io::ErrorKind::TimedOut.into());
            }
            motion_provider = provider;
            Ok((fleet, fleet::Fleet::read_for_stop))
        },
        |policy: &locomotion::LocomotionProfile| (policy.reference_kind(), true),
        |setup: Option<locomotion::Setup<Attitude>>, deadline, policies| {
            let inputs = setup.ok_or_else(locomotion::missing_setup)?.prepare(
                deadline,
                |Attitude::SameStep, tolerance| {
                    let feedback = BodyFeedback::new(tolerance)?;
                    body.set(Some(feedback.clone()));
                    Ok(feedback)
                },
            )?;
            let layout = fleet_layout.take();
            let modes = policies.iter().map(locomotion_mode).collect::<Vec<_>>();
            let mut loaded = inputs.load_modes(&modes, &layout, deadline)?;
            Ok(move |name: &str, policy: locomotion::LocomotionProfile| {
                let walk = loaded.remove(name).ok_or_else(|| {
                    io::Error::new(
                        io::ErrorKind::InvalidInput,
                        "Locomotion mode was not loaded",
                    )
                })?;
                policy.prepare(&inputs, walk)
            })
        },
    )
}
