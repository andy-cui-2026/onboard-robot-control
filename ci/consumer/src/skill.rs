// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_board_control::hd1910::Fleet;
use onboard_robot_control_core::Core;
use onboard_robot_control_sdk::{
    Adoption, Client, Command, Deadline, ExecutionBinding, Kind, Operation, Outcome, Position,
    ReleaseTarget, Request,
};
use std::{
    fs, io,
    os::unix::net::UnixStream,
    path::Path,
    sync::Arc,
    time::{Duration, Instant},
};

pub(super) fn exercise(core: &Arc<Core<Fleet>>, joint: &str, mode: &str) -> io::Result<()> {
    let claims = |execution: &str| -> io::Result<ExecutionBinding> {
        Ok(ExecutionBinding {
            run_binding: "fixture-binding".into(),
            execution: execution.into(),
            step: "step-1".into(),
            target_revision: 4,
            modes: [mode.to_owned()].into(),
            until: Deadline::after(Duration::from_secs(8))?,
        })
    };
    let (a, server_a) = UnixStream::pair()?;
    let (b, server_b) = UnixStream::pair()?;
    let request = Request::Acquire {
        number: 10,
        binding: "fixture-binding".into(),
        mode: mode.into(),
        resources: vec![joint.into()],
        until: Deadline::after(Duration::from_secs(6))?,
    };
    let query = |kind, number| Request::Query(Operation { kind, number });
    std::thread::scope(|scope| -> io::Result<()> {
        let first = scope.spawn(|| core.serve(server_a, Some(claims("execution-A")?)));
        let second = scope.spawn(|| core.serve(server_b, Some(claims("execution-B")?)));
        let mut a = Client::from(a);
        let mut b = Client::from(b);
        let acquired = a.call(&request)?;
        let Outcome::Granted { grant, .. } = acquired else {
            panic!("{acquired:?}")
        };
        let held = a.call(&Request::Submit {
            number: 1,
            grant,
            command: Command::HoldAndEnable,
            until: Deadline::after(Duration::from_secs(2))?,
        })?;
        assert!(matches!(held, Outcome::Submitted { .. }));
        assert_eq!(b.call(&query(Kind::Submit, 1))?, Outcome::NotFound);
        assert_eq!(b.call(&query(Kind::Acquire, 10))?, Outcome::NotFound);
        let release = Request::Release {
            number: 2,
            target: ReleaseTarget::Grant(grant),
        };
        assert_eq!(b.call(&release)?, Outcome::NotFound);
        let denied = b.call(&request)?;
        assert!(matches!(&denied, Outcome::Denied(_)));
        assert_eq!(b.call(&query(Kind::Acquire, 10))?, denied);
        assert_eq!(a.call(&query(Kind::Acquire, 10))?, acquired);
        assert!(matches!(
            a.call(&release)?,
            Outcome::Closed {
                handed_back: true,
                ..
            }
        ));
        assert_eq!(b.call(&release)?, Outcome::NotFound);
        drop(a);
        drop(b);
        first.join().unwrap()?;
        second.join().unwrap()?;
        Ok(())
    })?;
    // The trusted runtime can reconnect the same execution for original-number queries.
    let (a, peer) = UnixStream::pair()?;
    std::thread::scope(|scope| -> io::Result<()> {
        let service = scope.spawn(|| core.serve(peer, Some(claims("execution-A")?)));
        let mut client = Client::from(a);
        assert!(matches!(
            client.call(&query(Kind::Submit, 1))?,
            Outcome::Submitted { .. }
        ));
        drop(client);
        service.join().unwrap()
    })?;
    let (_, peer) = UnixStream::pair()?;
    assert_eq!(
        core.serve(peer, None).unwrap_err().kind(),
        io::ErrorKind::PermissionDenied
    );
    Ok(())
}

pub(super) fn rebind(
    core: &Arc<Core<Fleet>>,
    work: &Path,
    action: &str,
    joint: &str,
    mode: &str,
) -> io::Result<()> {
    let old = "fixture-binding";
    let replacement = "fixture-replacement";
    let unsealed = action == "skill-rebind-unsealed";
    let rebound = action == "skill-rebind-new" || unsealed;
    let query = |kind, number| Request::Query(Operation { kind, number });
    let known = [
        (Kind::Acquire, 10),
        (Kind::Submit, 11),
        (Kind::Submit, 12),
        (Kind::Slot(0), 12),
        (Kind::Release, 13),
    ];
    let witness = work.join("original-outcomes.json");
    let execute = |binding: &str,
                   execution: &str,
                   check: &dyn Fn(&mut Client) -> io::Result<()>|
     -> io::Result<()> {
        let claims = ExecutionBinding {
            run_binding: binding.into(),
            execution: execution.into(),
            step: "original-step".into(),
            target_revision: 4,
            modes: if rebound && binding == old {
                Default::default()
            } else {
                [mode.to_owned()].into()
            },
            until: Deadline::after(Duration::from_secs(8))?,
        };
        let (socket, peer) = UnixStream::pair()?;
        std::thread::scope(|scope| {
            let service = scope.spawn(|| core.serve(peer, Some(claims)));
            let mut client = Client::from(socket);
            let result = check(&mut client);
            drop(client);
            result.and(service.join().unwrap())
        })
    };

    execute(old, "original-execution", &|client| {
        if action == "skill-rebind-create" {
            let acquired = client.call(&Request::Acquire {
                number: 10,
                binding: old.into(),
                mode: mode.into(),
                resources: vec![joint.into()],
                until: Deadline::after(Duration::from_secs(6))?,
            })?;
            let Outcome::Granted { grant, .. } = acquired else {
                panic!("{acquired:?}")
            };
            assert!(matches!(client.call(&Request::Submit {
                number: 11,
                grant,
                command: Command::HoldAndEnable,
                until: Deadline::after(Duration::from_secs(2))?,
            })?, Outcome::Submitted { axes, .. } if axes[0].adoption == Adoption::Adopted));
            let scheduled = client.call(&Request::Submit {
                number: 12,
                grant,
                command: Command::Reference {
                    sequence: 1,
                    slots: 1.try_into().unwrap(),
                    positions: vec![Position {
                        joint: joint.into(),
                        rad: 0.125,
                    }],
                },
                until: Deadline::after(Duration::from_secs(2))?,
            })?;
            let Outcome::Scheduled { first, .. } = scheduled else {
                panic!("{scheduled:?}")
            };
            let end = Instant::now() + Duration::from_millis(450);
            loop {
                let slot = client.call(&query(Kind::Slot(0), 12))?;
                if slot != Outcome::Pending {
                    assert!(matches!(slot, Outcome::Submitted { transaction, axes }
                        if transaction == first && axes[0].adoption == Adoption::Adopted));
                    break;
                }
                assert!(Instant::now() < end, "original slot did not settle");
                std::thread::sleep(Duration::from_millis(2));
            }
            assert!(matches!(
                client.call(&Request::Release {
                    number: 13,
                    target: ReleaseTarget::Grant(grant),
                })?,
                Outcome::Closed {
                    handed_back: true,
                    ..
                }
            ));
        }

        let outcomes = known
            .into_iter()
            .map(|(kind, number)| client.call(&query(kind, number)))
            .collect::<io::Result<Vec<_>>>()?;
        println!("{action}: {}", serde_json::to_string(&outcomes)?);
        if action == "skill-rebind-create" {
            return fs::write(&witness, serde_json::to_vec(&outcomes)?);
        }
        let mut original: Vec<Outcome> = serde_json::from_slice(&fs::read(&witness)?)?;
        if unsealed {
            let Outcome::Scheduled { first, .. } = original[2] else {
                unreachable!()
            };
            original[3] = Outcome::SlotUnconfirmed { transaction: first };
        }
        assert_eq!(outcomes, original);
        if rebound {
            let Outcome::Closed { grant, .. } = outcomes[0] else {
                unreachable!()
            };
            for request in [
                Request::Acquire {
                    number: 14,
                    binding: replacement.into(),
                    mode: mode.into(),
                    resources: vec![joint.into()],
                    until: Deadline::after(Duration::from_secs(6))?,
                },
                Request::Submit {
                    number: 14,
                    grant,
                    command: Command::HoldAndEnable,
                    until: Deadline::after(Duration::from_secs(2))?,
                },
                Request::Release {
                    number: 14,
                    target: ReleaseTarget::Grant(grant),
                },
            ] {
                assert_eq!(
                    client.call(&request)?,
                    Outcome::Denied(
                        "historical execution session only permits original queries".into()
                    )
                );
            }
            for kind in [Kind::Acquire, Kind::Submit, Kind::Release] {
                assert_eq!(client.call(&query(kind, 14))?, Outcome::NotFound);
            }
        }
        Ok(())
    })?;
    if rebound {
        for (binding, execution) in [
            (old, "other-execution"),
            (replacement, "original-execution"),
        ] {
            execute(binding, execution, &|client| {
                for (kind, number) in known {
                    assert_eq!(client.call(&query(kind, number))?, Outcome::NotFound);
                }
                Ok(())
            })?;
        }
    }
    Ok(())
}
