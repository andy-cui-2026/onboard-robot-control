// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod gimbal;
mod usb;

use arc_swap::ArcSwapOption;
use gimbal::{BodyConfig, Gimbal, GimbalConfig};
use onboard_hardware_sdk::gimbal::{BodySample, UsbIdentity};
use onboard_robot_control_board_io::{attitude, monotonic};
use onboard_robot_control_runtime::GimbalBody;
use serde::Deserialize;
use std::{
    collections::BTreeSet,
    io,
    num::NonZeroUsize,
    path::PathBuf,
    sync::Arc,
    thread,
    time::{Duration, Instant},
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Input {
    endpoint: PathBuf,
    baud: u32,
    vid: u16,
    pid: u16,
    serial: String,
    firmware: String,
    watchdog_ms: u32,
    adoption_bound: Duration,
    ack_wait: Duration,
    receipt_capacity: NonZeroUsize,
    body: Option<BodyInput>,
}

impl Input {
    fn gimbal_config(&self) -> GimbalConfig {
        GimbalConfig {
            endpoint: self.endpoint.clone(),
            baud: self.baud,
            usb: UsbIdentity {
                vid: self.vid,
                pid: self.pid,
                serial: self.serial.clone(),
            },
            firmware: self.firmware.clone(),
            watchdog_ms: self.watchdog_ms,
            adoption_bound: self.adoption_bound,
            ack_wait: self.ack_wait,
            receipt_capacity: self.receipt_capacity,
            body: self.body.as_ref().map(|body| body.reference),
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BodyInput {
    attitude: attitude::Source,
    reference: BodyConfig,
}

impl BodyInput {
    fn subscribe(self, backend: &mut Gimbal, deadline: Instant) -> io::Result<GimbalBody<Gimbal>> {
        let max_age = Duration::from_millis(u64::from(self.reference.maximum_age_ms));
        let max_uncertainty_ns = u64::from(self.reference.maximum_uncertainty_us) * 1_000;
        let latest = Arc::new(ArcSwapOption::<BodySample>::empty());
        let output = Arc::clone(&latest);
        thread::Builder::new()
            .name("gimbal-attitude".into())
            .spawn(move || match self.attitude.connect(deadline) {
                Ok(mut reader) => {
                    while let Ok(record) = reader.read() {
                        output.store(record.and_then(|sample| {
                            let orientation = sample.orientation_wxyz.map(|value| value as f32);
                            let gyro = sample.angular_velocity_rad_per_s.map(|value| value as f32);
                            let uncertainty_ns = sample.last_observed_ns - sample.first_observed_ns;
                            let unit = (orientation.iter().map(|value| value * value).sum::<f32>()
                                - 1.0)
                                .abs()
                                <= 0.001;
                            (unit && gyro.iter().all(|value| value.is_finite())).then(|| {
                                Arc::new(BodySample {
                                    source_generation: sample.source_generation.get(),
                                    source_time_ns: sample.last_observed_ns,
                                    uncertainty_ns,
                                    orientation_wxyz: orientation,
                                    angular_velocity_rad_per_s: gyro,
                                })
                            })
                        }));
                    }
                    output.store(None);
                }
                Err(error) => eprintln!("G474 attitude provider unavailable: {error}"),
            })?;
        let read = move || {
            let sample = latest.load().as_deref().copied()?;
            if sample.uncertainty_ns > max_uncertainty_ns {
                return None;
            }
            let oldest = sample.source_time_ns.checked_sub(sample.uncertainty_ns)?;
            let now = monotonic().ok()?;
            (now.as_nanos() >= u128::from(sample.source_time_ns)
                && now.checked_sub(Duration::from_nanos(oldest))? < max_age)
                .then_some(sample)
        };
        let check = read.clone();
        backend.check_body_source_with(move |source| {
            check().is_some_and(|sample| sample.source_generation == source)
        });
        Ok(GimbalBody::new(read))
    }
}

fn validate_endpoint(input: &Input, reserved: &BTreeSet<PathBuf>) -> io::Result<()> {
    if !input.endpoint.is_absolute() || reserved.contains(&input.endpoint.canonicalize()?) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "G474 endpoint must be a distinct absolute path",
        ));
    }
    if let Some(body) = &input.body {
        let source = body.attitude.socket();
        if !source.is_absolute() || source == input.endpoint || reserved.contains(source) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "G474 attitude source must be a distinct absolute path",
            ));
        }
    }
    Ok(())
}

fn prepare(input: Input, deadline: Instant) -> io::Result<(Gimbal, Option<GimbalBody<Gimbal>>)> {
    let mut backend = Gimbal::new(input.gimbal_config())?;
    backend.describe()?;
    let body = input
        .body
        .map(|body| body.subscribe(&mut backend, deadline))
        .transpose()?;
    Ok((backend, body))
}

fn main() -> io::Result<()> {
    onboard_robot_control_runtime::run_gimbal_with_body(
        validate_endpoint,
        |input| input.gimbal_config().qualify(),
        |input: &Input, age| {
            if input.body.is_none() {
                return Err(onboard_robot_control_board_io::invalid(
                    "gimbal body joints require a configured attitude source",
                ));
            }
            gimbal::qualify_body_report_age(age, input.adoption_bound)
        },
        prepare,
    )
}
