// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_board_control::hd1910::{BusConfig, Calibration, Hd1910, Motor, ReadGroup};
use onboard_robot_control_sdk::monotonic_ns;
use serde_json::json;
use std::{
    env,
    error::Error,
    fmt::Display,
    io::{self, Write},
    path::PathBuf,
    process::ExitCode,
    str::FromStr,
    time::{Duration, Instant},
};

fn number<T: FromStr>(value: &str, field: &str) -> Result<T, Box<dyn Error>>
where
    T::Err: Display,
{
    value
        .parse()
        .map_err(|error| format!("invalid {field}: {error}").into())
}

fn motor(arg: String) -> Result<Motor, Box<dyn Error>> {
    let fields: Vec<_> = arg.split(':').collect();
    let (id, joint, calibration) = match fields.as_slice() {
        [id, joint] => (id, joint, None),
        [id, joint, zero, sign, min, max] => (
            id,
            joint,
            Some(Calibration {
                raw_zero: number(zero, "ZERO")?,
                direction: number(sign, "SIGN")?,
                min_rad: number(min, "MIN_RAD")?,
                max_rad: number(max, "MAX_RAD")?,
            }),
        ),
        _ => return Err("expected ID:JOINT or ID:JOINT:ZERO:SIGN:MIN_RAD:MAX_RAD".into()),
    };
    Ok(Motor {
        id: number(id, "ID")?,
        joint: joint.to_string(),
        calibration,
        control_limits_rad: None,
        write_limits: None,
    })
}

fn run() -> Result<bool, Box<dyn Error>> {
    let mut args = env::args().skip(1).peekable();
    let settings = args.next_if(|arg| arg == "--settings").is_some();
    let usage = "usage: hd1910-probe ENDPOINT BAUD TRANSFER_MS BUDGET_MS ID:JOINT[:ZERO:SIGN:MIN_RAD:MAX_RAD] ...\n       hd1910-probe --settings ENDPOINT BAUD TRANSFER_MS BUDGET_MS ID:JOINT";
    let endpoint = PathBuf::from(args.next().ok_or(usage)?);
    let baud = number(&args.next().ok_or("missing BAUD")?, "BAUD")?;
    let transfer_timeout = Duration::from_millis(number(
        &args.next().ok_or("missing TRANSFER_MS")?,
        "TRANSFER_MS",
    )?);
    let budget = Duration::from_millis(number(
        &args.next().ok_or("missing BUDGET_MS")?,
        "BUDGET_MS",
    )?);
    if transfer_timeout.is_zero() {
        return Err("TRANSFER_MS must be positive".into());
    }
    if budget.is_zero() {
        return Err("BUDGET_MS must be positive".into());
    }
    let first_monotonic_ns = monotonic_ns();
    let started = Instant::now();
    let last_monotonic_ns = monotonic_ns();
    let deadline = started.checked_add(budget).ok_or("invalid BUDGET_MS")?;
    if settings {
        let axis = args.next().ok_or(usage)?;
        if !endpoint.is_absolute() || axis.split(':').count() != 2 || args.next().is_some() {
            return Err(
                "settings inspection requires one ID:JOINT and an absolute ENDPOINT".into(),
            );
        }
        let motor = motor(axis)?;
        let boot = std::fs::read_to_string("/proc/sys/kernel/random/boot_id")?;
        let id = motor.id;
        let joint = motor.joint.clone();
        let mut bus = Hd1910::open(
            BusConfig {
                endpoint: endpoint.clone(),
                baud,
                transfer_timeout,
                read_groups: vec![ReadGroup {
                    motors: vec![motor],
                    reply_bound: transfer_timeout,
                }],
                write_profile: None,
            },
            deadline,
        )?;
        let readback = bus.read_single_axis_settings(deadline)?;
        let device_number = bus.discovery().device_number;
        drop(bus);
        if Instant::now() >= deadline {
            return Err(io::Error::from(io::ErrorKind::TimedOut).into());
        }
        let bytes = readback.registers;
        let identity = readback.identity;
        let evidence = json!({
            "endpoint": endpoint,
            "device_number": device_number,
            "baud": baud,
            "id": id,
            "configured_joint": joint,
            "clock": {
                "boot_id": boot.trim(),
                "start_monotonic_ns_range": [first_monotonic_ns, last_monotonic_ns],
                "budget_ms": budget.as_millis(),
            },
            "identity": {
                "model": identity.model,
                "firmware": identity.firmware,
                "status": identity.status,
                "received_after_start_ns": identity.observed_at.duration_since(started).as_nanos(),
            },
            "settings": {
                "first_register": readback.first_register,
                "registers": bytes,
                "status": readback.status,
                "received_after_start_ns": readback.observed_at.duration_since(started).as_nanos(),
                "mode": bytes[3],
                "torque_enable": bytes[10],
                "current_counts": u16::from_le_bytes([bytes[14], bytes[15]]),
                "speed_counts": u16::from_le_bytes([bytes[16], bytes[17]]),
            }
        });
        let mut stdout = io::stdout().lock();
        serde_json::to_writer(&mut stdout, &evidence)?;
        writeln!(stdout)?;
        return Ok(true);
    }
    let read_groups = args
        .map(|arg| {
            motor(arg).map(|motor| ReadGroup {
                motors: vec![motor],
                reply_bound: transfer_timeout,
            })
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut bus = Hd1910::open(
        BusConfig {
            endpoint,
            baud,
            transfer_timeout,
            read_groups,
            write_profile: None,
        },
        deadline,
    )?;
    let discovery = bus.discovery();
    println!(
        "Endpoint {:?}, device {}, {} baud, transfer timeout {:?}",
        discovery.endpoint, discovery.device_number, discovery.baud, discovery.transfer_timeout
    );
    for (joint, identity) in discovery.identities() {
        println!("ID {} ({}): {identity:#?}", joint.id, joint.name);
    }
    let batch = bus.read_diagnostics(deadline);
    println!("{batch:#?}");
    Ok(batch.complete())
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(2),
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}
