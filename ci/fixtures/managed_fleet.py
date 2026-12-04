#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Assemble managed Runtime fixture profiles and PTY fleets."""

from copy import deepcopy
import json
import os
from pathlib import Path
import select
import subprocess

from rig import Rig

AXES = range(17, 40)


def query_mode(mode):
    return {"QueryMode": {"binding": "fixture-binding", "mode": mode}}


def span(ms):
    seconds, rest = divmod(ms, 1000)
    return {"secs": seconds, "nanos": rest * 1_000_000}


def profile(rig, role, mode="discrete"):
    path = rig.directory / "run"
    state = rig.directory / "state"
    path.mkdir()
    state.mkdir()
    return {
        "version": 2,
        "runtime_directory": str(path),
        "persistent_directory": str(state),
        "sockets": {key: str(path / f"{key}.sock") for key in
                    ("lock", "control", "skill", "management")} | {"observations": []},
        "ledger": str(state / "control.sqlite"),
        "supervisor_uid": os.getuid(),
        "startup_budget": span(3000), "local_io_budget": span(2000),
        "shutdown_check_period": span(10), "max_connections_per_endpoint": 4,
        "hardware": {"handoff_bound": span(5), "receipt_capacity": 16, "buses": [{
            "endpoint": os.ttyname(rig.slave), "baud": 115200, "transfer_timeout": span(200),
            "read_groups": [{"reply_bound": span(200), "motors": [{
                "id": 17, "joint": "elbow", "raw_zero": 2048, "direction": 1,
                "calibrated_limits_rad": [-1, 1], "control_limits_rad": [-0.5, 0.5],
                "max_current_counts": 350, "max_speed_counts": 100,
            }]}],
            "write_profile": {"adoption_bound": span(2),
                              "revoke_readback_bound": span(40)},
        }]},
        "control": {
            "identity": "fixture-binding", "valid_for": span(60_000), "reclaim_after": span(60_000),
            "sources": [{"uid": os.getuid(), "identity": "fixture-skill", "generation": 7,
                         "role": role, "modes": [mode]}],
            "modes": [{"name": mode, "priority": 0, "preempts": [], "scope": "fleet",
                       "synchronized_feedback": False}],
            "observation_readers": 0,
            "max_grant": span(20_000), "protection_budget": span(1000),
            "device": {"max_feedback_age": span(500), "max_sample_span": span(200),
                       "adoption_margin": span(5), "stopped_velocity_rad_per_s": 0.0,
                       "stop_confirmation": {"minimum_duration": span(1), "max_sample_gap": span(400)}},
        },
    }


class ManagedRig(Rig):
    def __init__(self, binaries, directory, mode):
        super().__init__(binaries, directory, AXES)
        self.settings = profile(self, "independent", mode)
        self.config = self.directory / "runtime.json"
        group = self.settings["hardware"]["buses"][0]["read_groups"][0]
        group["motors"] = [group["motors"][0] | {"id": axis, "joint": f"axis-{i}"}
                           for i, axis in enumerate(AXES)]

    @property
    def socket(self):
        return Path(self.settings["sockets"]["control"])

    def split_bus(self, other, split):
        first = self.settings["hardware"]["buses"][0]
        second = deepcopy(first)
        second["endpoint"] = os.ttyname(other.slave)
        first["read_groups"][0]["motors"] = first["read_groups"][0]["motors"][:split]
        second["read_groups"][0]["motors"] = second["read_groups"][0]["motors"][split:]
        self.settings["hardware"]["buses"].append(second)

    def command(self, action):
        return [(self.binaries / "managed-pty").resolve(), action, "--config", self.config]

    def start(self, expected="Standby"):
        (self.directory / "body-published").unlink(missing_ok=True)
        self.server = subprocess.Popen(self.command("serve"), stdout=subprocess.PIPE,
                                       stderr=subprocess.PIPE, text=True)
        assert select.select([self.server.stdout], [], [], 5)[0], "provider readiness timed out"
        row = self.server.stdout.readline()
        assert row, self.server.communicate(timeout=2)[1]
        assert json.loads(row)["state"] == expected, row

    def stop(self):
        result = subprocess.run(self.command("drain"), capture_output=True, text=True, timeout=4)
        assert result.returncode == 0 and json.loads(result.stdout)["state"] == "Drained", result
        self.server.terminate()
        assert self.server.wait(timeout=4) == 0
        self.crash()
