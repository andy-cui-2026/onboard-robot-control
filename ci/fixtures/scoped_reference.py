#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise scoped slot feedback, adoption and recovery through the packaged Runtime."""

from pathlib import Path
import sys
from contextlib import closing
import json
import subprocess
from tempfile import TemporaryDirectory
import time

from rig import Rig, acquire, await_result, query, submit
from hd1910_device import GOAL, TORQUE
from managed_fleet import AXES, ManagedRig, span


MODE = "scoped-reference"


def writes(*buses):
    return [[(row["id"], row["register"], row["value"])
             for event in bus.events for row in event["writes"]] for bus in buses]


def configure(rig, other):
    rig.split_bus(other, 11)
    mode = rig.settings["control"]["modes"][0]
    mode["scope"] = {"joints": {"resources": ["axis-18", "axis-5"]}}
    mode["tracking"] = {
        "slots": 4, "period": span(700), "startup_timeout": span(2500), "cycle_budget": span(450),
        "policy": {"layout": ["axis-5", "axis-18"], "prefix_joint": "axis-18",
                   "submission_budget": span(150)},
    }
    return mode["tracking"]["policy"]


def activate(rig):
    client = rig.client()
    request = acquire(1, MODE)
    request["Acquire"]["resources"] = ["axis-5", "axis-18"]
    granted = rig.call(client, request)["Granted"]
    enabled = rig.call(client, submit(1, granted["grant"], "HoldAndEnable"))
    assert [axis["adoption"] for axis in enabled["Submitted"]["axes"]] == ["Adopted", "Adopted"]
    return client, granted


def reference(number, grant, sequence, slots, positions):
    return submit(number, grant["grant"], {"Reference": {
        "sequence": sequence, "slots": slots,
        "positions": [{"joint": joint, "rad": rad} for joint, rad in positions],
    }})


def adopted(rig, inspector, number):
    result = await_result(rig, inspector, query({"Slot": 0}, number), time.monotonic() + 3)
    assert [(axis["axis"], axis["adoption"]) for axis in result["Submitted"]["axes"]] == [
        (22, "Adopted"), (35, "Adopted"),
    ], result
    return result


binaries = Path(sys.argv[1])

with TemporaryDirectory(prefix="s0-joint-set-") as directory, closing(ManagedRig(binaries, directory, MODE)) as rig, \
        closing(Rig(binaries, directory, ids=tuple(AXES)[11:])) as other:
    policy = configure(rig, other)
    layout = policy["layout"]
    policy["layout"] = list(reversed(layout))
    rig.config.write_text(json.dumps(rig.settings))
    wrong_order = subprocess.run(rig.command("serve"), capture_output=True, text=True, timeout=4)
    assert wrong_order.returncode and "fixture policy joint order differs" in wrong_order.stderr
    policy["layout"] = layout
    policy["prefix_joint"] = "axis-4"
    rig.config.write_text(json.dumps(rig.settings))
    unsafe_prefix = subprocess.run(rig.command("serve"), capture_output=True, text=True, timeout=4)
    assert unsafe_prefix.returncode and "invalid joint position prefix evidence" in unsafe_prefix.stderr
    assert not rig.events and not other.events

    policy["prefix_joint"] = "axis-18"
    rig.config.write_text(json.dumps(rig.settings))
    rig.start()
    client, grant = activate(rig)
    inspector = rig.client()
    events = len(rig.events), len(other.events)
    outside = [("axis-4", 0.125), ("axis-18", -0.125)]
    assert "Denied" in rig.call(client, reference(2, grant, 0, 1, outside))
    assert (len(rig.events), len(other.events)) == events

    requested = reference(3, grant, 0, 1, [("axis-18", -0.125), ("axis-5", 0.125)])
    scheduled = rig.call(client, requested)
    assert scheduled["Scheduled"]["slots"] == 1
    motion = adopted(rig, inspector, 3)
    assert motion["Submitted"]["transaction"] == scheduled["Scheduled"]["first"]
    no_candidate = reference(4, grant, 1, 1, [("axis-5", 0.0), ("axis-18", 0.0)])
    assert "Scheduled" in rig.call(client, no_candidate)
    held = adopted(rig, inspector, 4)
    closed = await_result(rig, inspector, query("Acquire", 1), time.monotonic() + 3)
    assert closed["Closed"]["handed_back"]
    observed = writes(rig, other)
    for frames, axis, target in zip(observed, (22, 35), (2129, 1967), strict=True):
        assert frames == [(axis, GOAL, 2048), (axis, TORQUE, 1), (axis, GOAL, target),
                          (axis, GOAL, 2048), (axis, TORQUE, 0)], frames
    events = (len(rig.events), len(other.events))
    assert rig.call(client, requested) == scheduled
    assert rig.call(inspector, query({"Slot": 0}, 3)) == motion
    assert (len(rig.events), len(other.events)) == events
    print(json.dumps({"applied": motion, "observed_hold": held, "missing_reference_close": closed,
                      "wire": observed}), flush=True)
    rig.stop()


with TemporaryDirectory(prefix="s0-joint-set-restart-") as directory, closing(ManagedRig(binaries, directory, MODE)) as rig, \
        closing(Rig(binaries, directory, ids=tuple(AXES)[11:])) as other:
    configure(rig, other)
    rig.config.write_text(json.dumps(rig.settings))
    rig.start()
    client, grant = activate(rig)
    request = reference(2, grant, 0, 2, [("axis-5", 0.125), ("axis-18", -0.125)])
    scheduled = rig.call(client, request)
    first = adopted(rig, rig.client(), 2)
    rig.crash()
    other.reset_pty()
    before = writes(rig, other)
    rig.start("NeedsSettlement")
    inspector = rig.client()
    assert rig.call(inspector, query({"Slot": 0}, 2)) == first
    unknown = rig.call(inspector, query({"Slot": 1}, 2))["Submitted"]
    tx = scheduled["Scheduled"]["first"]
    assert unknown["transaction"] == (tx | {"request": tx["request"] + 1})
    assert [(axis["axis"], axis["adoption"]) for axis in unknown["axes"]] == [
        (22, "Unknown"), (35, "Unknown"),
    ]
    assert rig.call(inspector, request) == scheduled
    assert writes(rig, other) == before
    print(json.dumps({"confirmed": first, "unconfirmed": unknown, "restart_device_writes": 0}))
