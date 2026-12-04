#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Drive the configured joint set through the packaged Runtime and SDK."""

from pathlib import Path
import sys
from contextlib import closing
import json
import subprocess
from tempfile import TemporaryDirectory
import time

from rig import Rig, acquire, await_result, deadline, query, release, submit
from hd1910_device import GOAL, TORQUE
from managed_fleet import AXES, ManagedRig


MODE = "joint-scope"


def writes(bus, first=0):
    return [(row["id"], row["register"], row["value"])
            for frame in bus.events[first:] for row in frame["writes"]]


def adopted(result, generation):
    receipt = result["Submitted"]
    assert receipt["transaction"]["generation"] == generation
    assert [(row["axis"], row["joint"], row["adoption"]) for row in receipt["axes"]] == [
        (22, "axis-5", "Adopted"), (35, "axis-18", "Adopted"),
    ], receipt


binaries = Path(sys.argv[1])

with TemporaryDirectory(prefix="joint-scope-") as directory, closing(ManagedRig(binaries, directory, MODE)) as rig, \
        closing(Rig(binaries, directory, ids=tuple(AXES)[11:])) as other:
    rig.split_bus(other, 11)
    mode = rig.settings["control"]["modes"][0]
    for resources in (["axis-5", "axis-5"], ["axis-5", "unknown"], ["axis-5"]):
        mode["scope"] = {"joints": {"resources": resources}}
        rig.config.write_text(json.dumps(rig.settings))
        invalid = subprocess.run(rig.command("serve"), capture_output=True, text=True, timeout=4)
        assert invalid.returncode and "incomplete or invalid run binding" in invalid.stderr, invalid
        assert not rig.events and not other.events

    mode["scope"] = {"joints": {"resources": ["axis-5", "axis-18"]}}
    rig.config.write_text(json.dumps(rig.settings))
    rig.start()
    client, observer = rig.client(), rig.client()
    before = len(rig.events), len(other.events)
    for number, resources in enumerate(
        (["axis-5"], ["axis-5", "axis-5"], ["axis-5", "axis-17"], ["axis-5", "unknown"]), 1
    ):
        request = acquire(number, MODE)
        request["Acquire"]["resources"] = resources
        assert "Denied" in rig.call(client, request)
    assert before == (len(rig.events), len(other.events))

    request = acquire(5, MODE)
    request["Acquire"]["resources"] = ["axis-18", "axis-5"]
    granted = rig.call(client, request)["Granted"]
    assert granted["resources"] == ["axis-18", "axis-5"]
    generation = granted["device_generation"]
    grant = granted["grant"]

    def positions(*names):
        return {"Positions": [{"joint": name, "rad": 0.125} for name in names]}

    adopted(rig.call(client, submit(1, grant, "HoldAndEnable")), generation)
    before = len(rig.events), len(other.events)
    for number, names in enumerate(
        (("axis-5",), ("axis-5", "axis-5"), ("axis-5", "axis-17")), 2
    ):
        assert "Denied" in rig.call(client, submit(number, grant, positions(*names)))
    assert before == (len(rig.events), len(other.events))
    move = submit(5, grant, positions("axis-18", "axis-5"))
    receipt = rig.call(client, move)
    adopted(receipt, generation)
    close = release(1, "Grant", grant)
    closed = rig.call(client, close)
    assert closed["Closed"]["handed_back"] and closed["Closed"]["device_generation"] == generation
    assert writes(rig) == [(22, GOAL, 2048), (22, TORQUE, 1), (22, GOAL, 2129), (22, TORQUE, 0)]
    assert writes(other) == [(35, GOAL, 2048), (35, TORQUE, 1), (35, GOAL, 2129), (35, TORQUE, 0)]
    before = len(rig.events), len(other.events)
    assert rig.call(observer, query("Acquire", 5)) == rig.call(client, close) == closed
    assert rig.call(observer, query("Submit", 5)) == rig.call(client, move) == receipt
    assert before == (len(rig.events), len(other.events))

    rig.stop()
    other.reset_pty()
    rig.start()
    assert len(writes(rig)) == len(writes(other)) == 4
    client, observer = rig.client(), rig.client()
    before = len(rig.events), len(other.events)
    assert rig.call(observer, query("Acquire", 5)) == rig.call(client, close) == closed
    assert rig.call(observer, query("Release", 1)) == closed
    assert rig.call(observer, query("Submit", 5)) == rig.call(client, move) == receipt
    assert before == (len(rig.events), len(other.events))

    request["Acquire"].update(number=6, until=deadline(10))
    successor = rig.call(client, request)["Granted"]
    assert successor["device_generation"] != generation
    before = len(rig.events), len(other.events)
    assert "Denied" in rig.call(client, submit(6, grant, positions("axis-5", "axis-18")))
    assert rig.call(client, release(2, "Grant", grant)) == closed
    assert before == (len(rig.events), len(other.events))
    fresh_hold = submit(7, successor["grant"], "HoldAndEnable")
    adopted(rig.call(client, fresh_hold), successor["device_generation"])
    client.stdin.close()
    client.stdin = None
    assert client.wait(timeout=4) == 0
    ended = await_result(rig, observer, query("Acquire", 6), time.monotonic() + 3)
    assert ended["Closed"]["handed_back"]
    for bus, axis in ((rig, 22), (other, 35)):
        assert writes(bus)[4:] == [(axis, GOAL, 2048), (axis, TORQUE, 1), (axis, TORQUE, 0)]
    print(json.dumps({"hold_generation": generation, "closed": closed, "receipt": receipt,
                      "disconnect": ended, "wire": [writes(rig), writes(other)]}))
    rig.stop()
