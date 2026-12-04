#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise single-joint grants through the installed runtime and public SDK."""

from pathlib import Path
from contextlib import closing
import json
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

from rig import await_result, query, release
from hd1910_device import GOAL, TORQUE
from managed_fleet import AXES, ManagedRig, query_mode, span


MODE = "joint-jog"


def request(number, resources, until):
    return {"Acquire": {"number": number, "binding": "fixture-binding", "mode": MODE,
                        "resources": resources, "until": until}}


def submit(number, grant, command):
    return {"Submit": {"number": number, "grant": grant["grant"], "command": command,
                       "until": grant["until"]}}


def grant_joint(rig, client, number, joint):
    cutoff = rig.call(client, query_mode(MODE))["Mode"]["joint_control"]["grant_until"]
    granted = rig.call(client, request(number, [joint], cutoff))["Granted"]
    assert granted["until"] == cutoff
    return granted


def operator_session(rig):
    client = subprocess.Popen([sys.argv[2], "--socket", rig.socket, "session"],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, text=True)
    rig.clients.append(client)
    return client


def wire(rig, first):
    return [(w["id"], w["register"], w["value"])
            for event in rig.events[first:] for w in event["writes"]]


def single_axis(receipt, axis, joint):
    axes = receipt["Submitted"]["axes"]
    assert [(row["axis"], row["joint"], row["adoption"]) for row in axes] == [(axis, joint, "Adopted")]


binaries = Path(sys.argv[1])

with TemporaryDirectory(prefix="joint-jog-") as directory, closing(ManagedRig(binaries, directory, MODE)) as rig:
    control = rig.settings["control"]
    control["modes"][0]["scope"] = "joint"
    control["modes"].append(control["modes"][0] | {"name": "hidden-jog"})
    control["max_grant"] = span(5000)
    motors = rig.settings["hardware"]["buses"][0]["read_groups"][0]["motors"]
    motors[5]["control_limits_rad"] = [-0.25, 0.375]
    rig.config.write_text(json.dumps(rig.settings))
    rig.start()
    owner, observer = operator_session(rig), rig.client()
    start = len(rig.events)
    before = time.monotonic_ns()
    mode = rig.call(owner, query_mode(MODE))["Mode"]
    limits = mode["joint_control"]["limits"]
    cutoff = mode["joint_control"]["grant_until"]
    assert before + 5_000_000_000 <= cutoff["ns"] <= time.monotonic_ns() + 5_000_000_000
    assert {row["joint"]: (row["min_rad"], row["max_rad"]) for row in limits} == {
        f"axis-{i}": (-0.25, 0.375) if i == 5 else (-0.5, 0.5) for i in range(len(AXES))
    }
    assert rig.call(owner, {"QueryMode": query_mode(MODE)["QueryMode"] | {"mode": "hidden-jog"}}) == "NotFound"
    assert rig.call(owner, {"QueryMode": query_mode(MODE)["QueryMode"] | {"binding": "other"}}) == "NotFound"
    for number, invalid_time in enumerate((cutoff | {"boot": "operator-clock"},
                                           cutoff | {"ns": 0},
                                           cutoff | {"ns": cutoff["ns"] + 60_000_000_000}), 20):
        assert "Denied" in rig.call(owner, request(number, ["axis-5"], invalid_time))
    for number, resources in enumerate(([], ["axis-5", "axis-6"], ["absent"]), 10):
        assert "Denied" in rig.call(owner, request(number, resources, cutoff))
    assert len(rig.events) == start

    grant = grant_joint(rig, owner, 1, "axis-5")
    assert grant["resources"] == ["axis-5"]
    grant_id = grant["grant"]
    assert "Denied" in rig.call(observer, request(2, ["axis-6"], cutoff))
    hold = submit(1, grant, "HoldAndEnable")
    held = rig.call(owner, hold)
    single_axis(held, 22, "axis-5")
    for number, joint, rad in ((2, "axis-6", 0.125), (3, "axis-5", 0.4)):
        invalid = submit(number, grant, {"Positions": [{"joint": joint, "rad": rad}]})
        assert "Denied" in rig.call(owner, invalid)
    move = submit(4, grant, {"Positions": [{"joint": "axis-5", "rad": 0.125}]})
    adopted = rig.call(owner, move)
    single_axis(adopted, 22, "axis-5")
    assert adopted["Submitted"]["transaction"]["generation"] == grant["device_generation"]
    assert rig.call(observer, query("Submit", 4)) == adopted
    closed_request = release(1, "Grant", grant_id)
    closed = rig.call(owner, closed_request)
    assert closed["Closed"]["handed_back"]
    assert closed["Closed"]["device_generation"] == grant["device_generation"]
    assert rig.call(observer, query("Acquire", 1)) == closed
    count = len(rig.events)
    assert rig.call(owner, move) == adopted
    assert rig.call(owner, closed_request) == closed
    assert len(rig.events) == count
    explicit = wire(rig, start)
    assert explicit == [(22, GOAL, 2048), (22, TORQUE, 1), (22, GOAL, 2129), (22, TORQUE, 0)], explicit

    disconnect_start = len(rig.events)
    other = operator_session(rig)
    new = grant_joint(rig, other, 3, "axis-6")
    assert new["device_generation"] != grant["device_generation"]
    single_axis(rig.call(other, submit(5, new, "HoldAndEnable")), 23, "axis-6")
    other.stdin.close()
    other.stdin = None
    assert other.wait(timeout=4) == 0
    ended = await_result(rig, observer, query("Acquire", 3), time.monotonic() + 3)
    assert ended["Closed"]["handed_back"] and ended["Closed"]["device_generation"] == new["device_generation"]
    disconnect = wire(rig, disconnect_start)
    assert disconnect == [(23, GOAL, 2048), (23, TORQUE, 1), (23, TORQUE, 0)], disconnect
    oversized_start = len(rig.events)
    oversized = operator_session(rig)
    oversized_grant = grant_joint(rig, oversized, 4, "axis-7")
    single_axis(rig.call(oversized, submit(6, oversized_grant, "HoldAndEnable")), 24, "axis-7")
    otherwise_valid = submit(7, oversized_grant, {"Positions": [{"joint": "axis-7", "rad": 0.125}]})
    try:
        oversized.stdin.write(" " * (1 << 20) + json.dumps(otherwise_valid) + "\n")
        oversized.stdin.flush()
    except BrokenPipeError:
        pass
    assert oversized.wait(timeout=4) != 0
    assert "request exceeds SDK wire limit" in oversized.stderr.read()
    try:
        oversized.stdin.close()
    except BrokenPipeError:
        pass
    oversized.stdin = None
    oversized_end = await_result(rig, observer, query("Acquire", 4), time.monotonic() + 3)
    assert oversized_end["Closed"]["handed_back"]
    oversized_wire = wire(rig, oversized_start)
    assert oversized_wire == [(24, GOAL, 2048), (24, TORQUE, 1), (24, TORQUE, 0)], oversized_wire
    assert rig.call(observer, query("Submit", 7)) == "NotFound"

    partial_start = len(rig.events)
    partial = operator_session(rig)
    partial_grant = grant_joint(rig, partial, 5, "axis-8")
    single_axis(rig.call(partial, submit(8, partial_grant, "HoldAndEnable")), 25, "axis-8")
    valid_json = submit(9, partial_grant, {"Positions": [{"joint": "axis-8", "rad": 0.125}]})
    partial.stdin.write(json.dumps(valid_json))
    partial.stdin.close()
    partial.stdin = None
    assert partial.wait(timeout=4) != 0
    assert "request ended before its newline" in partial.stderr.read()
    partial_end = await_result(rig, observer, query("Acquire", 5), time.monotonic() + 3)
    assert partial_end["Closed"]["handed_back"]
    partial_wire = wire(rig, partial_start)
    assert partial_wire == [(25, GOAL, 2048), (25, TORQUE, 1), (25, TORQUE, 0)], partial_wire
    assert rig.call(observer, query("Submit", 9)) == "NotFound"

    print(json.dumps({"mode": mode, "release": closed, "release_writes": explicit, "disconnect": ended,
                      "disconnect_writes": disconnect, "oversized_writes": oversized_wire,
                      "partial_frame_writes": partial_wire, "repeat_frames": 0}), flush=True)
    rig.stop()

with TemporaryDirectory(prefix="joint-jog-reclaim-") as directory, closing(ManagedRig(binaries, directory, MODE)) as rig:
    control = rig.settings["control"]
    control["modes"][0]["scope"] = "joint"
    control["reclaim_after"] = span(20_000)
    control["protection_budget"] = span(30_000)
    rig.config.write_text(json.dumps(rig.settings))
    rig.start()
    provider = operator_session(rig)
    start = len(rig.events)
    mode = rig.call(provider, query_mode(MODE))["Mode"]
    assert mode["joint_control"]["grant_until"] is None
    assert len(mode["joint_control"]["limits"]) == len(AXES)
    assert len(rig.events) == start
    print(json.dumps({"reclaim_reserve_exhausted": mode["joint_control"]["grant_until"] is None}), flush=True)
    rig.stop()
