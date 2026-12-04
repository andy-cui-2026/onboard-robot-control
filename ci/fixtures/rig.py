#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""PTY-backed SDK peers and shared request fixtures."""

import fcntl
import json
import os
from pathlib import Path
import pty
import select
import subprocess
import termios
import threading
import time
import tty

from hd1910_device import handle, register_file

BOOT = Path("/proc/sys/kernel/random/boot_id").read_text().strip()


def deadline(seconds):
    return {"boot": BOOT, "ns": time.monotonic_ns() + int(seconds * 1e9)}


def query(kind, n):
    return {"Query": {"kind": kind, "number": n}}


def acquire(n, mode="discrete"):
    return {"Acquire": {"number": n, "binding": "fixture-binding", "mode": mode,
                        "resources": ["elbow"], "until": deadline(18)}}


def submit(number, grant, command):
    return {"Submit": {"number": number, "grant": grant, "command": command, "until": deadline(6)}}


def release(number, target, n):
    return {"Release": {"number": number, "target": {target: n}}}


class Rig:
    def __init__(self, binaries, directory, ids=(17,)):
        self.binaries = Path(binaries)
        self.directory = Path(directory)
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        self.registers = {axis: register_file(axis) for axis in ids}
        self.events = []
        self.trigger = None
        self.reached = threading.Event()
        self.done = threading.Event()
        self.stopping = threading.Event()
        self.clients = []
        self.server = None
        self.wire = threading.Thread(target=self.bus)
        self.wire.start()

    def bus(self):
        pending = bytearray()
        while not self.stopping.is_set():
            if not select.select([self.master], [], [], 0.02)[0]:
                continue
            pending.extend(os.read(self.master, 4096))
            while len(pending) >= 4 and len(pending) >= pending[3] + 4:
                n = pending[3] + 4
                frame = bytes(pending[:n])
                del pending[:n]
                replies, writes = handle(frame, self.registers)
                self.events.append({"tx": frame.hex(), "writes": writes})
                if self.trigger and self.trigger(frame, writes):
                    server = self.server
                    self.reached.set()
                    self.done.wait(7)
                    self.trigger = None
                    if server.poll() is not None:
                        # The held reply belongs to the process that requested it.
                        continue
                self.write_replies(replies)

    def write_replies(self, replies):
        for reply in replies:
            os.write(self.master, reply)

    def start(self, mode="discrete", rebound=False, env=None, stderr=None, observations=None,
              joints=("elbow",)):
        self.socket.unlink(missing_ok=True)
        action = observations or ("serve-rebound" if rebound else "serve")
        self.server = subprocess.Popen([self.binaries / "test-assembly", action, os.ttyname(self.slave), self.directory,
                                       ",".join(joints), mode, "17", "0.5","1"], env=env, stderr=stderr)
        for _ in range(300):
            if self.server.poll() is not None:
                raise ValueError("Service failed to start")
            if self.socket.exists():
                return
            time.sleep(.01)
        raise TimeoutError("Service did not listen")

    @property
    def socket(self):
        return self.directory / "control.sock"

    def client(self, claim=None):
        command = [self.binaries / "sdk-call", self.socket]
        if claim is not None:
            command.append(claim)
        client = subprocess.Popen(command, stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        self.clients.append(client)
        return client

    def send(self, client, request):
        client.stdin.write(json.dumps(request) + "\n")
        client.stdin.flush()

    def receive(self, client):
        if not select.select([client.stdout], [], [], 4)[0]:
            raise TimeoutError("SDK client did not answer")
        return json.loads(client.stdout.readline())

    def call(self, client, request):
        self.send(client, request)
        return self.receive(client)

    def writes(self):
        return [(w["register"], w["value"]) for e in self.events for w in e["writes"]]

    def crash(self):
        if self.server is not None and self.server.poll() is None:
            self.server.kill()
            self.server.wait()
        self.reset_pty()
        self.done.set()
        for proc in self.clients:
            proc.kill()
            proc.communicate()
        self.clients.clear()

    def reset_pty(self):
        # The fixture retains its own slave descriptor across provider exits.
        assert self.server is None or self.server.poll() is not None
        fcntl.ioctl(self.slave, termios.TIOCNXCL)

    def close(self):
        self.crash()
        self.stopping.set()
        self.wire.join()
        os.close(self.master)
        os.close(self.slave)


def reference(number, grant, sequence, slots, rad):
    return submit(number, grant, {"Reference": {
        "sequence": sequence,
        "slots": slots,
        "positions": [{"joint": "elbow", "rad": rad}],
    }})


def await_result(rig, client, request, until):
    while time.monotonic() < until:
        outcome = rig.call(client, request)
        if outcome != "Pending" and "Granted" not in outcome:
            return outcome
        time.sleep(0.002)
    raise AssertionError(f"Original operation did not settle: {request}")


def velocity(number, grant, forward=0.13, slots=1):
    return submit(number, grant, {"Walk": {"sequence": number, "slots": slots,
        "velocity": {"forward_m_per_s": forward, "lateral_m_per_s": 0.0, "yaw_rad_per_s": 0.0}}})


def await_file(path, value=None):
    until = time.monotonic() + 1
    while time.monotonic() < until:
        if path.exists() and (value is None or path.read_text() == value):
            return
        time.sleep(0.002)
    raise AssertionError(f"Missing fixture evidence at {path}")
