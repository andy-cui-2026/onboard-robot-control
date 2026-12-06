// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Test assembly for a PTY-backed fleet using Control's HD1910 driver.
use onboard_board_control::hd1910::{
    BusConfig, Calibration, Motor, MotorLimits, ReadGroup, WriteProfile,
};
use std::{path::PathBuf, time::Duration};

pub(crate) fn fixture_bus_config(endpoint: PathBuf, joints: &[(u8, String)]) -> BusConfig {
    let transfer_timeout = Duration::from_millis(200);
    BusConfig {
        endpoint,
        baud: 115200,
        transfer_timeout,
        read_groups: vec![ReadGroup {
            reply_bound: transfer_timeout,
            motors: joints
                .iter()
                .map(|(id, joint)| Motor {
                    id: *id,
                    joint: joint.clone(),
                    calibration: Some(Calibration {
                        raw_zero: 2048,
                        direction: 1,
                        min_rad: -1.0,
                        max_rad: 1.0,
                    }),
                    control_limits_rad: None,
                    write_limits: Some(MotorLimits {
                        max_current_counts: 350,
                        max_speed_counts: 100,
                    }),
                })
                .collect(),
        }],
        write_profile: Some(WriteProfile {
            adoption_bound: Duration::from_millis(if joints.len() == 1 { 2 } else { 10 }),
            revoke_readback_bound: Duration::from_millis(40),
        }),
    }
}
