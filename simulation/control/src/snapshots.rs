// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use arc_swap::ArcSwap;
use rustix::{
    event::{PollFd, PollFlags, Timespec, poll},
    io::Errno,
    net::{
        AddressFamily, RecvFlags, SendFlags, SocketAddrUnix, SocketFlags, SocketType, accept_with,
        bind, listen, recv, send, socket_with,
        sockopt::{Timeout, set_socket_timeout, socket_peercred},
    },
    thread::CpuSet,
};
use serde::Serialize;
use std::{
    collections::BTreeMap,
    io,
    os::fd::OwnedFd,
    path::Path,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread::JoinHandle,
    time::Duration,
};

use crate::observer;

const PEER_TIMEOUT: Duration = Duration::from_millis(100);

pub struct Frame {
    pub sampled_at_ns: u64,
    pub root_position_m: [f64; 3],
    pub root_orientation_wxyz: [f64; 4],
    pub angular_velocity_rad_s: [f64; 3],
    pub projected_gravity: [f64; 3],
    pub joint_positions_rad: Vec<f64>,
}

pub struct RobotReader {
    pub uid: u32,
    pub binding: String,
    pub joints: Vec<String>,
}

#[derive(Serialize)]
struct RobotPose<'a> {
    binding: &'a str,
    sampled_at_ns: u64,
    root_position_m: [f64; 3],
    root_orientation_wxyz: [f64; 4],
    angular_velocity_rad_s: [f64; 3],
    projected_gravity: [f64; 3],
    joint_positions_rad: BTreeMap<&'a str, f64>,
}

struct Feed {
    latest: ArcSwap<Frame>,
    robot: RobotReader,
    stopping: AtomicBool,
}

pub struct SnapshotSource {
    feed: Arc<Feed>,
    worker: Option<JoinHandle<()>>,
}

impl SnapshotSource {
    pub fn start(
        path: &Path,
        initial: Frame,
        cpus: Option<CpuSet>,
        robot: RobotReader,
    ) -> io::Result<Self> {
        let listener = socket_with(
            AddressFamily::UNIX,
            SocketType::SEQPACKET,
            SocketFlags::NONBLOCK | SocketFlags::CLOEXEC,
            None,
        )?;
        bind(&listener, &SocketAddrUnix::new(path)?)?;
        listen(&listener, 1)?;
        let feed = Arc::new(Feed {
            latest: ArcSwap::from_pointee(initial),
            robot,
            stopping: AtomicBool::new(false),
        });
        let source = Arc::clone(&feed);
        let worker = observer::spawn("robot-pose", cpus, move || source.serve(listener))?;
        Ok(Self {
            feed,
            worker: Some(worker),
        })
    }

    pub fn publish(&self, state: Frame) {
        self.feed.latest.store(Arc::new(state));
    }
}

impl Drop for SnapshotSource {
    fn drop(&mut self) {
        self.feed.stopping.store(true, Ordering::Release);
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

impl Feed {
    fn serve(&self, listener: OwnedFd) {
        let mut ready = [PollFd::new(&listener, PollFlags::IN)];
        let poll_timeout = Timespec::try_from(PEER_TIMEOUT).expect("Snapshot timeout is bounded");
        while !self.stopping.load(Ordering::Acquire) {
            match accept_with(&listener, SocketFlags::CLOEXEC) {
                Ok(peer) => {
                    let _ = self.serve_peer(peer);
                }
                Err(Errno::AGAIN) => {
                    if let Err(error) = poll(&mut ready, Some(&poll_timeout))
                        && error != Errno::INTR
                    {
                        eprintln!("Wait for robot pose reader: {error}");
                        break;
                    }
                }
                Err(Errno::INTR) => {}
                Err(error) => {
                    eprintln!("Accept robot pose reader: {error}");
                    break;
                }
            }
        }
    }

    fn serve_peer(&self, peer: OwnedFd) -> io::Result<()> {
        set_socket_timeout(&peer, Timeout::Recv, Some(PEER_TIMEOUT))?;
        set_socket_timeout(&peer, Timeout::Send, Some(PEER_TIMEOUT))?;
        let mut request = [0; 2];
        while !self.stopping.load(Ordering::Acquire) {
            match recv(&peer, request.as_mut_slice(), RecvFlags::empty()) {
                Ok((_, 1)) if request[0] == 2 => return self.robot_pose(&peer),
                Ok(_) | Err(Errno::AGAIN) => break,
                Err(Errno::INTR) => {}
                Err(error) => return Err(error.into()),
            }
        }
        Ok(())
    }

    fn robot_pose(&self, peer: &OwnedFd) -> io::Result<()> {
        let reader = &self.robot;
        if socket_peercred(peer)?.uid.as_raw() != reader.uid {
            return Err(io::ErrorKind::PermissionDenied.into());
        }
        let state = self.latest.load_full();
        let pose = RobotPose {
            binding: &reader.binding,
            sampled_at_ns: state.sampled_at_ns,
            root_position_m: state.root_position_m,
            root_orientation_wxyz: state.root_orientation_wxyz,
            angular_velocity_rad_s: state.angular_velocity_rad_s,
            projected_gravity: state.projected_gravity,
            joint_positions_rad: reader
                .joints
                .iter()
                .map(String::as_str)
                .zip(state.joint_positions_rad.iter().copied())
                .collect(),
        };
        let frame = serde_json::to_vec(&pose)?;
        if send(peer, &frame, SendFlags::NOSIGNAL)? != frame.len() {
            return Err(io::ErrorKind::WriteZero.into());
        }
        Ok(())
    }
}
