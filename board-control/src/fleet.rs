// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_board_control::hd1910::{
    BusConfig, Calibration, FleetConfig, Motor, MotorLimits, ReadGroup, WriteProfile,
};
use onboard_robot_control_runtime::JointRange;
use serde::{Deserialize, Serialize};
use std::{collections::BTreeSet, io, num::NonZeroUsize, path::PathBuf, time::Duration};

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Hd1910Profile {
    buses: Vec<Bus>,
    handoff_bound: Duration,
    #[serde(skip_serializing)]
    receipt_capacity: NonZeroUsize,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Bus {
    #[serde(skip_serializing)]
    endpoint: PathBuf,
    baud: u32,
    transfer_timeout: Duration,
    read_groups: Vec<Group>,
    write_profile: Write,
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
    calibrated_limits_rad: [f64; 2],
    control_limits_rad: [f64; 2],
    max_current_counts: u16,
    max_speed_counts: u16,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Write {
    adoption_bound: Duration,
    revoke_readback_bound: Duration,
}

impl Hd1910Profile {
    pub(crate) fn receipt_capacity(&self) -> NonZeroUsize {
        self.receipt_capacity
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

    pub fn prepare(self) -> io::Result<(FleetConfig, Vec<(String, JointRange)>)> {
        let mut joints = Vec::new();
        let mut buses = Vec::with_capacity(self.buses.len());
        for bus in self.buses {
            let mut groups = Vec::with_capacity(bus.read_groups.len());
            for group in bus.read_groups {
                let mut motors = Vec::with_capacity(group.motors.len());
                for axis in group.motors {
                    let [lower, upper] = axis.control_limits_rad;
                    joints.push((
                        axis.joint.clone(),
                        JointRange {
                            device_id: axis.id,
                            min_rad: lower,
                            max_rad: upper,
                        },
                    ));
                    motors.push(Motor {
                        id: axis.id,
                        joint: axis.joint,
                        calibration: Some(Calibration {
                            raw_zero: axis.raw_zero,
                            direction: axis.direction,
                            min_rad: axis.calibrated_limits_rad[0],
                            max_rad: axis.calibrated_limits_rad[1],
                        }),
                        write_limits: Some(MotorLimits {
                            max_current_counts: axis.max_current_counts,
                            max_speed_counts: axis.max_speed_counts,
                        }),
                    });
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
                write_profile: Some(WriteProfile {
                    adoption_bound: bus.write_profile.adoption_bound,
                    revoke_readback_bound: bus.write_profile.revoke_readback_bound,
                }),
            });
        }
        Ok((
            FleetConfig::new(buses, self.handoff_bound, self.receipt_capacity)?,
            joints,
        ))
    }
}
