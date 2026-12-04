// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_robot_control_board_io::attitude::Sample;
pub(crate) use onboard_robot_control_board_io::attitude::Source;
use onboard_robot_control_runtime::BodyFeedback;
use onboard_robot_control_sdk::{BodyObservation, monotonic_ns};
use std::{
    io, thread,
    time::{Duration, Instant},
};

pub(crate) fn connect(
    source: Source,
    gravity_norm_tolerance: f64,
    deadline: Instant,
) -> io::Result<BodyFeedback> {
    let body = BodyFeedback::new(gravity_norm_tolerance)?;
    let mut reader = source.connect(deadline)?;
    let output = body.clone();
    thread::Builder::new()
        .name("walk-attitude".into())
        .spawn(move || {
            while let Ok(message) = reader.read() {
                let _ = output.publish(message.and_then(observation));
            }
            let _ = output.publish(None);
        })?;
    Ok(body)
}

fn observation(sample: Sample) -> Option<BodyObservation> {
    let anchor = Instant::now();
    let now = monotonic_ns();
    let observed_at = |stamp| anchor.checked_sub(Duration::from_nanos(now.checked_sub(stamp)?));
    Some(BodyObservation {
        first_observed: observed_at(sample.first_observed_ns)?,
        last_observed: observed_at(sample.last_observed_ns)?,
        angular_velocity_rad_per_s: sample.angular_velocity_rad_per_s,
        projected_gravity: sample.projected_gravity,
    })
}
