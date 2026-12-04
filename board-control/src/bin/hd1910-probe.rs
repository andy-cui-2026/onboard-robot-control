// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_board_control::hd1910::{BusConfig, Calibration, Hd1910, Motor, ReadGroup};
use std::{
    env,
    error::Error,
    fmt::Display,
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
        write_limits: None,
    })
}

fn run() -> Result<bool, Box<dyn Error>> {
    let mut args = env::args().skip(1);
    let usage = "usage: hd1910-probe ENDPOINT BAUD TRANSFER_MS BUDGET_MS ID:JOINT[:ZERO:SIGN:MIN_RAD:MAX_RAD] ...";
    let endpoint = args.next().ok_or(usage)?.into();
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
    let deadline = Instant::now()
        .checked_add(budget)
        .ok_or("invalid BUDGET_MS")?;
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
