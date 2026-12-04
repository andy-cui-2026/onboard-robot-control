#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Run a consumer on an isolated HD1910 register-file PTY and record both directions."""

import argparse
import json
import os
import pty
import select
import subprocess
import time
import tty
from pathlib import Path

from hd1910_device import GOAL, TORQUE, handle, register_file


def run(master, slave, args, registers, trace):
    command = [os.ttyname(slave) if arg == "{pty}" else arg for arg in args.command]
    pending = bytearray()
    with subprocess.Popen(command) as proc:
        try:
            deadline = time.monotonic() + args.timeout
            while True:
                if time.monotonic() >= deadline:
                    raise TimeoutError("Consumer did not exit before the fixture deadline")
                if select.select([master], [], [], 0.02)[0]:
                    pending.extend(os.read(master, 4096))
                    while len(pending) >= 4:
                        length = pending[3] + 4
                        if len(pending) < length:
                            break
                        packet = bytes(pending[:length])
                        del pending[:length]
                        replies, updates = handle(packet, registers)
                        for reply in replies:
                            if os.write(master, reply) != len(reply):
                                raise OSError("Incomplete PTY response")
                        trace.append({"tx": packet.hex(), "rx": [r.hex() for r in replies], "writes": updates})
                elif proc.poll() is not None:
                    if pending:
                        raise ValueError(f"Truncated instruction at exit {pending.hex()}")
                    return proc.returncode
        finally:
            if proc.poll() is None:
                proc.kill()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--ids", type=int, nargs="+", default=[17])
    parser.add_argument("--timeout", type=float, default=30)
    parser.add_argument("command", nargs=argparse.REMAINDER, help="command with a standalone {pty} argument")
    args = parser.parse_args()
    if args.command[:1] == ["--"]:
        args.command.pop(0)
    if not args.command or args.command.count("{pty}") != 1:
        parser.error("Provide a consumer command with one {pty} argument")
    if len(set(args.ids)) != len(args.ids) or any(not 0 <= i <= 253 for i in args.ids):
        parser.error("Device IDs must be unique and in the range 0 through 253")
    registers = {device: register_file(device) for device in args.ids}
    master, slave = pty.openpty()
    events = []
    try:
        tty.setraw(slave)
        return run(master, slave, args, registers, events)
    finally:
        os.close(master)
        os.close(slave)
        writes = [w for entry in events for w in entry["writes"]]
        report = {
            "request_frames": len(events),
            "reply_frames": sum(len(event["rx"]) for event in events),
            "position_writes": sum(w["register"] == GOAL for w in writes),
            "torque_writes": sum(w["register"] == TORQUE for w in writes),
            "events": events,
        }
        args.report.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
