#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise the shipped board entry and the read-only bus probe on a PTY."""

from contextlib import closing
from copy import deepcopy
import hashlib
import json
import math
import os
from pathlib import Path
import select
import socket
import sqlite3
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory

from hd1910_device import GOAL, POSITION
from managed_fleet import profile, span
from managed_runtime import claims, session
from rig import Rig, acquire, query, release, submit


def check_board(binaries, service):
    with TemporaryDirectory() as directory, closing(Rig(binaries, directory)) as rig:
        settings = profile(rig, "skill_runtime")
        config = Path(directory) / "robot-control.json"
        config.write_text(json.dumps(settings))
        result = subprocess.run([service, "check-config", "--config", config],
                                capture_output=True, text=True, timeout=4, check=True)
        expected_digest = hashlib.sha256(config.read_bytes()).hexdigest()
        assert json.loads(result.stdout)["config_sha256"] == expected_digest
        assert not rig.events and not Path(settings["ledger"]).exists()

        quantized_boundary = 0.75 * math.tau / 4096
        count_angle = math.tau / 4096
        for calibrated, control, diagnostic in (
            ([-0.25, 0.25], [-0.5, 0.5], "not contained in calibrated_limits_rad"),
            ([-1, quantized_boundary], [-0.5, quantized_boundary], "upper endpoint encodes outside"),
            ([-1, 1], [0.1 * count_angle, 0.4 * count_angle], "contains no single-turn encoder count"),
        ):
            invalid = deepcopy(settings)
            motor = invalid["hardware"]["buses"][0]["read_groups"][0]["motors"][0]
            motor.update(calibrated_limits_rad=calibrated, control_limits_rad=control, direction=-1)
            config.write_text(json.dumps(invalid))
            for command in ("check-config", "serve"):
                rejected = subprocess.run([service, command, "--config", config],
                                          capture_output=True, text=True, timeout=4)
                assert rejected.returncode == 1 and not rejected.stdout, rejected
                assert "HD1910 joint elbow:" in rejected.stderr and diagnostic in rejected.stderr, rejected
                assert not rig.events and not Path(settings["ledger"]).exists()
                assert not Path(settings["sockets"]["lock"]).exists()
        config.write_text(json.dumps(settings))
        print("Board rejected unqualified calibrated bounds before accessing the bus")

        provider = subprocess.Popen([service, "serve", "--config", config], text=True,
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        rig.server = provider
        assert select.select([provider.stdout], [], [], 5)[0], "Board readiness timed out"
        assert json.loads(provider.stdout.readline())["state"] == "Standby"
        client = session(rig, claims("board-control-fixture"))
        grant = rig.call(client, acquire(1))["Granted"]["grant"]
        held = rig.call(client, submit(1, grant, "HoldAndEnable"))
        assert held["Submitted"]["axes"][0]["adoption"] == "Adopted"
        stopped = rig.call(client, release(1, "Grant", grant))
        assert stopped["Closed"]["handed_back"]
        assert rig.call(client, query("Acquire", 1)) == stopped
        assert rig.call(client, query("Submit", 1)) == held
        assert rig.call(client, query("Release", 1)) == stopped
        provider.terminate()
        assert provider.wait(timeout=4) == 0
        assert rig.writes() == [(42, 2048), (40, 1), (40, 0)]
        print("Board service checked, adopted hold, and settled the original grant")


def check_command_edges(binaries, service):
    for direction in (-1, 1):
        with TemporaryDirectory() as directory, closing(Rig(binaries, directory)) as rig:
            settings = profile(rig, "skill_runtime")
            motor = settings["hardware"]["buses"][0]["read_groups"][0]["motors"][0]
            motor["direction"] = direction
            config = Path(directory) / "robot-control.json"
            config.write_text(json.dumps(settings))
            subprocess.run([service, "check-config", "--config", config],
                           capture_output=True, text=True, timeout=4, check=True)
            provider = subprocess.Popen([service, "serve", "--config", config], text=True,
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            rig.server = provider
            assert select.select([provider.stdout], [], [], 5)[0], "Board readiness timed out"
            assert json.loads(provider.stdout.readline())["state"] == "Standby"
            client = session(rig, claims("board-control-edge-fixture"))
            grant = rig.call(client, acquire(1))["Granted"]["grant"]
            assert rig.call(client, submit(1, grant, "HoldAndEnable"))["Submitted"]["axes"][0]["adoption"] == "Adopted"

            def follow_target(_frame, writes):
                for write in writes:
                    if write["register"] == GOAL:
                        struct.pack_into("<H", rig.registers[17], POSITION, write["value"])
                return False

            rig.trigger = follow_target
            for number, target in enumerate((-0.5, 0.5, -0.499, 0.499), 2):
                receipt = rig.call(client, submit(number, grant, {
                    "Positions": [{"joint": "elbow", "rad": target}],
                }))
                assert receipt["Submitted"]["axes"][0]["adoption"] == "Adopted", receipt
                expected = 2048 + (325 if target > 0 else -325) * direction
                assert rig.writes()[-1] == (GOAL, expected), rig.writes()
                assert rig.call(client, query("Submit", number)) == receipt

            release_receipt = rig.call(client, release(1, "Grant", grant))
            assert release_receipt["Closed"]["handed_back"], release_receipt
            assert rig.call(client, query("Acquire", 1)) == release_receipt
            assert rig.call(client, query("Release", 1)) == release_receipt
            provider.terminate()
            assert provider.wait(timeout=4) == 0
    print("Both encoder directions kept edge targets and original handback within the control range")


def check_probe(probe):
    with TemporaryDirectory() as directory:
        report = Path(directory) / "probe.json"
        subprocess.run([sys.executable, Path(__file__).with_name("hd1910_pty.py"),
                        "--report", report, "--", probe, "{pty}", "115200", "200",
                        "1000", "17:elbow:2048:1:-1:1"], timeout=5, check=True)
        wire = json.loads(report.read_text())
        assert wire["request_frames"] > 0 and wire["reply_frames"] > 0 and all(
            not frame["writes"] for frame in wire["events"]
        ), wire
        print("HD1910 probe read bus data without issuing a register write")


def check_passive_board(binaries, service):
    with TemporaryDirectory() as directory, closing(Rig(binaries, directory)) as rig:
        motion = profile(rig, "skill_runtime")
        settings = deepcopy(motion)
        observer = Path(settings["runtime_directory"]) / "observations.sock"
        settings["sockets"]["observations"] = [{
            "path": str(observer), "uid": os.getuid(), "feedback": False, "receipts": False,
            "capacity": 4, "check_period": span(10),
            "standby_feedback": {"period": span(30), "read_budget": span(250)},
        }]
        settings["control"] = {
            "observation_only": True, "identity": "fixture-binding", "observation_readers": 1,
            "max_feedback_age": span(500), "max_sample_span": span(200),
        }
        del settings["hardware"]["receipt_capacity"]
        bus, = settings["hardware"]["buses"]
        del bus["write_profile"]
        motor, = bus["read_groups"][0]["motors"]
        for key in ("calibrated_limits_rad", "control_limits_rad", "max_current_counts", "max_speed_counts"):
            del motor[key]
        motor.update(direction=-1, raw_zero=2000)
        config = Path(directory) / "robot-control.json"

        def command(action):
            return [service, action, "--config", config]

        config.write_text(json.dumps(settings))
        checked = subprocess.run(command("check-config"), capture_output=True, text=True, timeout=4, check=True)
        report = json.loads(checked.stdout)
        assert report["fleet_observation_only"] is True
        assert report["control_skill_endpoint_offers"] == []
        assert not rig.events and not Path(settings["ledger"]).exists()
        config.write_text(json.dumps(settings).replace('"observation_only": true,',
                                                       '"observation_only": false, "observation_only": true,'))
        duplicate = subprocess.run(command("check-config"), capture_output=True, text=True, timeout=4)
        assert duplicate.returncode == 1 and "duplicate field" in duplicate.stderr, duplicate
        config.write_text(json.dumps(settings | {"control": settings["control"] | {"sources": []}}))
        for action in ("check-config", "serve"):
            bad = subprocess.run(command(action), capture_output=True, text=True, timeout=4)
            assert bad.returncode == 1 and "sources" in bad.stderr and not rig.events, bad
        config.write_text(json.dumps(settings))

        def start():
            rig.server = subprocess.Popen(command("serve"), stdout=subprocess.PIPE,
                                          stderr=subprocess.PIPE, text=True)
            assert select.select([rig.server.stdout], [], [], 5)[0], "Board readiness timed out"
            line = rig.server.stdout.readline()
            assert line, rig.server.stderr.read()
            assert json.loads(line)["state"] == "Standby", line

        start()
        assert not any(Path(settings["sockets"][name]).exists() for name in ("control", "skill"))
        with socket.socket(socket.AF_UNIX) as peer, peer.makefile("rb") as stream:
            peer.settimeout(3)
            peer.connect(str(observer))

            def frame():
                length = struct.unpack("!I", stream.read(4))[0]
                body = stream.read(length)
                assert body[0] == 1
                return json.loads(body[1:])

            started = frame()["Started"]["started_at"]
            assert frame()["StandbyFeedback"]["sample"] is None
            sample = frame()["StandbyFeedback"]["sample"]
            assert sample["started_at"]["ns"] >= started["ns"]
            axis, name, status = sample["samples"][0]
            assert (axis, name) == (17, "elbow")
            assert status["Measured"]["position_rad"] == -48 * math.tau / 4096
            request = b"\x01" + json.dumps(acquire(1)).encode()
            peer.sendall(struct.pack("!I", len(request)) + request)
            try:
                assert stream.read(1) == b""
            except ConnectionResetError:
                pass
        rig.server.terminate()
        assert rig.server.wait(timeout=4) == 0 and not rig.writes()
        with closing(sqlite3.connect(settings["ledger"])) as db:
            assert db.execute("SELECT count(*) FROM operations").fetchone() == (0,)
        rig.reset_pty()

        config.write_text(json.dumps(motion))
        start()
        client = session(rig, claims("board-observer-occupied-fixture"))
        assert "Granted" in rig.call(client, acquire(1))
        rig.crash()
        config.write_text(json.dumps(settings))
        ledger = Path(settings["ledger"])
        before = ledger.read_bytes()
        received = len(rig.events)
        bad = subprocess.run(command("serve"), capture_output=True, text=True, timeout=4)
        assert bad.returncode == 1 and "occupied control records" in bad.stderr, bad
        assert not bad.stdout and len(rig.events) == received and ledger.read_bytes() == before
        assert not rig.writes()
    print("Board passive joint observation had no command listeners, writes, or grant recovery")


if __name__ == "__main__":
    binaries, service, probe = map(Path, sys.argv[1:])
    check_board(binaries, service)
    check_command_edges(binaries, service)
    check_passive_board(binaries, service)
    check_probe(probe)
