// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only
use onboard_robot_control_sdk::{Client, Request};
use std::{
    env, fs,
    io::{self, BufRead, Write},
    os::unix::net::UnixStream,
    path::Path,
};
fn main() -> io::Result<()> {
    let mut arguments = env::args().skip(1);
    let path = arguments.next().unwrap();
    let mut client = if let Some(claim_file) = arguments.next() {
        let claim = serde_json::from_slice(&fs::read(claim_file)?)?;
        Client::bind_execution(UnixStream::connect(path)?, &claim)?
    } else {
        Client::connect(Path::new(&path))?
    };
    for line in io::stdin().lock().lines() {
        let req: Request = serde_json::from_str(&line?)?;
        let result = client.call(&req)?;
        serde_json::to_writer(io::stdout(), &result)?;
        println!();
        io::stdout().flush()?;
    }
    Ok(())
}
