// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_board_control::hd1910::{
    AuditedReadTiming, BusConfig, Calibration, FleetConfig, Motor, MotorLimits, ReadGroup,
    WriteProfile,
};
use onboard_robot_control_assembly::LocomotionProfile;
use onboard_robot_control_runtime::{FleetTrackingTiming, JointRange};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeSet, io, num::NonZeroUsize, path::PathBuf, time::Duration};

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Hd1910Profile {
    buses: Vec<Bus>,
    handoff_bound: Duration,
    #[serde(skip_serializing)]
    receipt_capacity: Option<NonZeroUsize>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Bus {
    #[serde(skip_serializing)]
    endpoint: PathBuf,
    baud: u32,
    transfer_timeout: Duration,
    read_groups: Vec<Group>,
    #[serde(skip_serializing_if = "Option::is_none")]
    write_profile: Option<Write>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Group {
    motors: Vec<Axis>,
    reply_bound: Duration,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Axis {
    id: u8,
    joint: String,
    raw_zero: u16,
    direction: i8,
    #[serde(skip_serializing_if = "Option::is_none")]
    calibrated_limits_rad: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    control_limits_rad: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    max_current_counts: Option<u16>,
    #[serde(skip_serializing_if = "Option::is_none")]
    max_speed_counts: Option<u16>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Write {
    adoption_bound: Duration,
    revoke_readback_bound: Duration,
}

fn invalid(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidInput, message)
}

impl Axis {
    fn prepare(self, observation_only: bool) -> io::Result<(Motor, JointRange)> {
        let Self {
            id,
            joint,
            raw_zero,
            direction,
            calibrated_limits_rad,
            control_limits_rad,
            max_current_counts,
            max_speed_counts,
        } = self;
        let (calibration, limits, write_limits) = if observation_only {
            if calibrated_limits_rad.is_some()
                || control_limits_rad.is_some()
                || max_current_counts.is_some()
                || max_speed_counts.is_some()
            {
                return Err(invalid(
                    "observation-only HD1910 axes cannot configure motion limits",
                ));
            }
            let calibration = Calibration::from_single_turn_encoder(raw_zero, direction);
            let range = [calibration.min_rad, calibration.max_rad];
            (calibration, range, None)
        } else {
            let [min_rad, max_rad] = calibrated_limits_rad
                .ok_or_else(|| invalid("motion HD1910 axes require calibrated_limits_rad"))?;
            let limits = control_limits_rad
                .ok_or_else(|| invalid("motion HD1910 axes require control_limits_rad"))?;
            let write_limits = MotorLimits {
                max_current_counts: max_current_counts
                    .ok_or_else(|| invalid("motion HD1910 axes require max_current_counts"))?,
                max_speed_counts: max_speed_counts
                    .ok_or_else(|| invalid("motion HD1910 axes require max_speed_counts"))?,
            };
            (
                Calibration {
                    raw_zero,
                    direction,
                    min_rad,
                    max_rad,
                },
                limits,
                Some(write_limits),
            )
        };
        Ok((
            Motor {
                id,
                joint,
                calibration: Some(calibration),
                control_limits_rad: (!observation_only).then_some(limits),
                write_limits,
            },
            JointRange {
                device_id: id,
                min_rad: limits[0],
                max_rad: limits[1],
            },
        ))
    }
}

impl Hd1910Profile {
    pub(crate) fn qualify_locomotion_timing(
        &self,
        name: &str,
        policy: &LocomotionProfile,
        timing: FleetTrackingTiming<'_>,
    ) -> io::Result<()> {
        let (body_age, body_span, submission_budget) = policy.tracking_budgets();
        let mut wire = Duration::ZERO;
        let mut sampling = Duration::ZERO;
        let mut write_reserve = Duration::ZERO;
        for bus in &self.buses {
            if bus.baud == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "HD1910 baud must be positive",
                ));
            }
            let mut lane = AuditedReadTiming::default();
            for group in &bus.read_groups {
                let members = group
                    .motors
                    .iter()
                    .filter(|motor| {
                        timing
                            .resources
                            .is_none_or(|resources| resources.contains(&motor.joint))
                    })
                    .count();
                if members > 0 {
                    lane.include_group(bus.baud, members, group.reply_bound);
                }
            }
            if !lane.wire.is_zero() {
                wire = wire.max(lane.wire);
                sampling = sampling.max(lane.sampling);
                write_reserve = write_reserve.max(
                    bus.write_profile
                        .as_ref()
                        .ok_or_else(|| invalid("motion HD1910 buses require write_profile"))?
                        .adoption_bound
                        .saturating_add(lane.write_replies),
                );
            }
        }
        let impossible = |phase: &str, required: Duration, limit: Duration| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("HD1910 mode {name}: {phase} requires {required:?}, limit {limit:?}"),
            )
        };
        let span = body_span.min(timing.max_sample_span);
        if wire > span {
            return Err(impossible("audited observation wire time", wire, span));
        }
        let body_valid_through = body_age.saturating_add(body_span);
        let through = |work: Duration| work.saturating_add(timing.adoption_margin);
        let sample_through = through(sampling.saturating_add(self.handoff_bound));
        let wire_through = through(wire.saturating_add(self.handoff_bound));
        if sample_through > body_valid_through || wire_through >= body_valid_through {
            return Err(impossible(
                "adoption with fresh body feedback",
                sample_through,
                body_valid_through,
            ));
        }
        let io_window = timing
            .cycle_budget
            .min(timing.max_feedback_age)
            .saturating_sub(timing.adoption_margin);
        let sample_window = io_window.saturating_sub(self.handoff_bound);
        if sampling > sample_window || wire >= sample_window {
            return Err(impossible(
                "audited group sampling budget",
                sampling,
                sample_window,
            ));
        }
        let candidate_window = io_window.saturating_sub(submission_budget);
        if wire >= candidate_window {
            return Err(impossible(
                "audited reads before policy cutoff",
                wire,
                candidate_window,
            ));
        }
        let candidate_through = through(wire.saturating_add(submission_budget));
        if candidate_through >= body_valid_through {
            return Err(impossible(
                "policy cutoff with fresh body feedback",
                candidate_through,
                body_valid_through,
            ));
        }
        // Qualify a change across the declared scope. A runtime command reserves only the
        // groups whose targets change, which can include every group in that scope.
        let change = wire.saturating_add(write_reserve);
        if change >= io_window {
            return Err(impossible(
                "audited reads and changed-goal readback",
                change,
                io_window,
            ));
        }
        let write_through = through(change);
        if write_through >= body_valid_through {
            return Err(impossible(
                "changed-goal readback with fresh body feedback",
                write_through,
                body_valid_through,
            ));
        }
        Ok(())
    }

    pub(crate) fn receipt_capacity(&self) -> io::Result<NonZeroUsize> {
        self.receipt_capacity
            .ok_or_else(|| invalid("motion HD1910 Fleet requires receipt_capacity"))
    }

    pub fn validate_endpoints(&self, reserved: &BTreeSet<PathBuf>) -> io::Result<()> {
        for bus in &self.buses {
            if !bus.endpoint.is_absolute() || reserved.contains(&bus.endpoint) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "device endpoints must be distinct absolute paths",
                ));
            }
        }
        Ok(())
    }

    pub fn prepare(
        self,
        observation_only: bool,
    ) -> io::Result<(FleetConfig, Vec<(String, JointRange)>)> {
        if observation_only && self.receipt_capacity.is_some() {
            return Err(invalid(
                "observation-only HD1910 Fleet cannot configure receipt_capacity",
            ));
        }
        let receipt_capacity = self.receipt_capacity;
        let mut joints = Vec::new();
        let mut buses = Vec::with_capacity(self.buses.len());
        for bus in self.buses {
            if observation_only == bus.write_profile.is_some() {
                return Err(invalid(if observation_only {
                    "observation-only HD1910 buses cannot configure write_profile"
                } else {
                    "motion HD1910 buses require write_profile"
                }));
            }
            let mut groups = Vec::with_capacity(bus.read_groups.len());
            for group in bus.read_groups {
                let mut motors = Vec::with_capacity(group.motors.len());
                for axis in group.motors {
                    let (motor, range) = axis.prepare(observation_only)?;
                    joints.push((motor.joint.clone(), range));
                    motors.push(motor);
                }
                groups.push(ReadGroup {
                    motors,
                    reply_bound: group.reply_bound,
                });
            }
            buses.push(BusConfig {
                endpoint: bus.endpoint,
                baud: bus.baud,
                transfer_timeout: bus.transfer_timeout,
                read_groups: groups,
                write_profile: bus.write_profile.map(|profile| WriteProfile {
                    adoption_bound: profile.adoption_bound,
                    revoke_readback_bound: profile.revoke_readback_bound,
                }),
            });
        }
        let fleet = if observation_only {
            FleetConfig::observation_only(buses, self.handoff_bound)?
        } else {
            let capacity = receipt_capacity
                .ok_or_else(|| invalid("motion HD1910 Fleet requires receipt_capacity"))?;
            FleetConfig::new(buses, self.handoff_bound, capacity)?
        };
        Ok((fleet, joints))
    }
}
