// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_robot_control_sdk::BodyObservation;
use std::{
    fs, io,
    path::Path,
    time::{Duration, Instant},
};

pub fn start(
    work: &Path,
    publish: impl Fn(Option<BodyObservation>) -> io::Result<()> + Send + 'static,
) -> io::Result<()> {
    let probe = work.to_owned();
    let control = probe.join("body-source");
    let acknowledgment = probe.join("body-published");
    std::thread::spawn(move || {
        let mut last = String::new();
        loop {
            let state = fs::read_to_string(&control).unwrap_or_else(|_| "fresh".into());
            let when = Instant::now()
                - match state.as_str() {
                    "short" => Duration::from_millis(120),
                    "skew" => Duration::from_millis(310),
                    "stale" => Duration::from_secs(1),
                    _ => Duration::ZERO,
                };
            let observation = (state != "absent").then_some(BodyObservation {
                angular_velocity_rad_per_s: [0.0, 0.0, 0.12],
                projected_gravity: if state == "invalid" {
                    [0.0; 3]
                } else if let Some(pitch) = state.strip_prefix("pitch:") {
                    let (sin, cos) = pitch.parse::<f64>().unwrap().sin_cos();
                    [sin, 0.0, -cos]
                } else {
                    [0.0, 0.6, -0.8]
                },
                first_observed: if state == "wide" {
                    when - Duration::from_millis(300)
                } else {
                    when
                },
                last_observed: when,
            });
            let published = publish(observation).is_ok();
            if state != last && (published || state == "invalid") {
                fs::write(&acknowledgment, &state).unwrap();
                last = state;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    });
    let ready = work.join("body-published");
    let deadline = Instant::now() + Duration::from_secs(1);
    while !ready.exists() {
        if Instant::now() >= deadline {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "body fixture did not publish",
            ));
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    Ok(())
}
