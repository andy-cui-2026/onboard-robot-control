// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_robot_control_sdk::{
    Deadline, MAX_REQUEST_JSON_BYTES, Observation, Outcome, Request, RequestFrame,
    read_observation, read_outcome, respond, send_observation,
};
use std::{
    io::{self, Read},
    os::unix::net::UnixStream,
};

#[test]
fn split_request_uses_the_existing_provider_wire() -> io::Result<()> {
    let (mut caller, mut provider) = UnixStream::pair()?;
    let request = Request::QueryAcquire { number: 42 };
    let mut wire = Vec::new();
    RequestFrame::encode(&request)?.write_to(&mut wire)?;
    let json = br#"{"QueryAcquire":{"number":42}}"#;
    assert_eq!(&wire[..4], &(json.len() as u32 + 1).to_be_bytes());
    assert_eq!(wire[4], 1);
    assert_eq!(&wire[5..], json);

    RequestFrame::encode(&request)?.write_to(&mut caller)?;
    respond(&mut provider, |received| {
        assert_eq!(received, request);
        Ok(Outcome::NotFound)
    })?;
    assert_eq!(read_outcome(&mut caller)?, Outcome::NotFound);
    drop(provider);
    assert_eq!(
        read_outcome(&mut caller).unwrap_err().kind(),
        io::ErrorKind::UnexpectedEof
    );

    let oversized = Request::QueryMode {
        binding: "x".repeat(MAX_REQUEST_JSON_BYTES),
        mode: "test".into(),
    };
    assert_eq!(
        RequestFrame::encode(&oversized).err().unwrap().kind(),
        io::ErrorKind::InvalidInput
    );
    Ok(())
}

#[test]
fn observation_read_preserves_eof_and_terminal_io_errors() -> io::Result<()> {
    let observation = Observation::Started {
        binding: "fixture".into(),
        started_at: Deadline {
            boot: "fixture-boot".into(),
            ns: 42,
        },
        next_sequence: 7,
    };
    let mut wire = Vec::new();
    send_observation(&mut wire, &observation)?;
    assert_eq!(read_observation(&mut wire.as_slice())?, Some(observation));
    assert_eq!(read_observation(&mut &[][..])?, None);
    for end in 1..wire.len() {
        assert_eq!(
            read_observation(&mut &wire[..end]).unwrap_err().kind(),
            io::ErrorKind::UnexpectedEof
        );
    }
    for kind in [io::ErrorKind::TimedOut, io::ErrorKind::ConnectionAborted] {
        struct Error(io::ErrorKind);
        impl Read for Error {
            fn read(&mut self, _: &mut [u8]) -> io::Result<usize> {
                Err(self.0.into())
            }
        }
        let mut partial = wire[..6].chain(Error(kind));
        assert_eq!(read_observation(&mut partial).unwrap_err().kind(), kind);
    }
    *wire.last_mut().unwrap() = b' ';
    assert_eq!(
        read_observation(&mut wire.as_slice()).unwrap_err().kind(),
        io::ErrorKind::InvalidData
    );
    Ok(())
}
