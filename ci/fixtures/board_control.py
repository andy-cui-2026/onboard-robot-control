#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise the shipped board entry and the read-only bus probe on a PTY."""

from contextlib import closing
import hashlib
import json
from pathlib import Path
import select
import subprocess
import sys
from tempfile import TemporaryDirectory

from managed_fleet import profile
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


if __name__ == "__main__":
    binaries, service, probe = map(Path, sys.argv[1:])
    check_board(binaries, service)
    check_probe(probe)
