#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise the packaged operator executable through the actual Core socket."""
import contextlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

from rig import Rig, acquire, query, release, submit


def exercise(rig, tool):
    rig.start()
    owner, reader = rig.client(), rig.client()

    def query_acquire(number):
        return json.loads(subprocess.run(
            [tool, "--socket", rig.socket, "session"],
            input=json.dumps({"QueryAcquire": {"number": number}}) + "\n",
            text=True, capture_output=True, check=True, timeout=3,
        ).stdout)

    unseen = acquire(8)
    no_frames = len(rig.events)
    assert rig.call(reader, query("Acquire", 8)) == "NotFound"
    missing = query_acquire(8)["AcquireAbsent"]["observed_at"]
    assert missing["boot"] == unseen["Acquire"]["until"]["boot"]
    assert missing["ns"] < unseen["Acquire"]["until"]["ns"]
    expired = acquire(9)
    expired["Acquire"]["until"] = missing
    assert query_acquire(9)["AcquireAbsent"]["observed_at"]["ns"] >= missing["ns"]
    denied = rig.call(owner, expired)
    assert denied == {"Denied": "deadline expired"}
    assert query_acquire(9) == rig.call(owner, expired) == denied
    other_boot = acquire(7)
    other_boot["Acquire"]["until"]["boot"] = "00000000-0000-0000-0000-000000000000"
    assert query_acquire(7)["AcquireAbsent"]["observed_at"]["boot"] == missing["boot"]
    denied_boot = rig.call(owner, other_boot)
    assert denied_boot == {"Denied": "deadline belongs to another boot"}
    assert query_acquire(7) == denied_boot and len(rig.events) == no_frames

    grant = rig.call(owner, acquire(10))["Granted"]["grant"]
    assert query_acquire(10) == rig.call(reader, query("Acquire", 10))
    hold = rig.call(owner, submit(1, grant, "HoldAndEnable"))
    assert hold["Submitted"]["axes"][0]["adoption"] == "Adopted"
    operation = 2**64 - 1

    def call(*args):
        return subprocess.run([tool, "--socket", rig.socket, *map(str, args)],
                              capture_output=True, check=True, timeout=3).stdout

    assert json.loads(call("query-release", operation)) == "NotFound"
    for args in [
        ("query-release", operation + 1),
        ("release-grant", operation, "-1"),
        ("release-grant", operation),
    ]:
        rejected = subprocess.run([tool, "--socket", rig.socket, *map(str, args)],
                                  capture_output=True, timeout=3)
        assert rejected.returncode and not rejected.stdout, rejected
    assert rig.writes() == [(42, 2048), (40, 1)]
    original = json.loads(call("release-grant", operation, grant))
    assert original["Closed"]["handed_back"], original
    assert query_acquire(10) == original
    assert rig.call(reader, query("Release", operation)) == original
    assert call("query-release", operation) == call("release-grant", operation, grant)
    assert json.loads(call("release-grant", operation, grant + 1)) == "Conflict"

    next_grant = rig.call(reader, acquire(11))["Granted"]["grant"]
    assert rig.call(reader, submit(2, next_grant, "HoldAndEnable"))["Submitted"]
    subprocess.run([tool, "--socket", rig.socket, "release-grant", "12", str(next_grant)],
                   stdout=subprocess.DEVNULL, check=True, timeout=3)
    recovered = json.loads(call("query-release", 12))
    assert recovered["Closed"]["handed_back"] and recovered["Closed"]["grant"] == next_grant
    assert rig.call(reader, release(12, "Grant", next_grant)) == recovered
    assert rig.writes() == [(42, 2048), (40, 1), (40, 0), (40, 1), (40, 0)]
    rig.crash()
    rig.start()
    assert json.loads(call("query-release", operation)) == original
    assert json.loads(call("query-release", 12)) == recovered
    assert query_acquire(9) == denied and query_acquire(7) == denied_boot
    assert rig.writes() == [(42, 2048), (40, 1), (40, 0), (40, 1), (40, 0)]
    return {"original_number": operation, "release": original,
            "absent_acquire_observation": missing,
            "expired_acquire": denied, "other_boot_acquire": denied_boot,
            "discarded_reply_recovered": recovered, "writes": rig.writes()}


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    operator = Path(sys.argv[2]).resolve()
    version = subprocess.check_output([operator, "--version"], timeout=3, text=True).strip()
    assert version == "onboard-robot-control-operator 1", version
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        print(json.dumps(exercise(rig, operator)))
