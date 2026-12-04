#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Check authorized torque-off motion sampling through the managed endpoint."""

from pathlib import Path
from contextlib import closing
import json
import os
import select
import signal
import struct
import sys
from tempfile import TemporaryDirectory
import time

from rig import acquire, await_result, query, release, submit
from hd1910_device import GOAL, POSITION, TORQUE
from observation_stream import connect, frame
from managed_fleet import AXES, ManagedRig, span


MODE = "hand-teaching"


def sample(watch, grant):
    row = frame(watch)["TeachingFeedback"]
    assert row["grant"] == grant and row["binding"] == "fixture-binding"
    assert "transaction" not in row
    assert row["started_at"]["ns"] <= row["finished_at"]["ns"]
    assert [axis for axis, _, _ in row["samples"]] == list(AXES)
    for _, joint, observation in row["samples"]:
        measured = observation["Measured"]
        assert joint and not measured["torque_enabled"] and not measured["alarm"]
        assert row["started_at"]["ns"] <= measured["first_observed_at"]["ns"]
        assert measured["last_observed_at"]["ns"] <= row["finished_at"]["ns"]
    return row


binaries = Path(sys.argv[1])

with TemporaryDirectory(prefix="hand-teaching-") as directory, closing(ManagedRig(binaries, directory, MODE)) as rig:
    control = rig.settings["control"]
    control["modes"][0]["scope"] = {"teaching": {"period": span(500), "read_budget": span(450)}}
    observation = rig.directory / "run" / "teaching.sock"
    control["observation_readers"] = 1
    rig.settings["sockets"]["observations"] = [{
        "path": str(observation), "uid": os.getuid(), "feedback": True, "receipts": False,
        "capacity": 8, "check_period": span(10),
    }]
    rig.config.write_text(json.dumps(rig.settings))
    rig.start()
    with connect(sys.argv[2], observation) as watch:
        try:
            assert frame(watch)["Started"]["binding"] == "fixture-binding"
            owner = rig.client()
            mode = {"binding": "fixture-binding", "mode": MODE}
            first_wire = len(rig.events)
            assert rig.call(owner, {"QueryMode": mode | {"mode": "unavailable"}}) == "NotFound"
            assert rig.call(owner, {"QueryMode": mode | {"binding": "other"}}) == "NotFound"
            discovered = rig.call(owner, {"QueryMode": mode})["Mode"]["teaching_control"]
            assert discovered["kind"] == "Capture"
            assert set(discovered["resources"]) == {f"axis-{i}" for i, _ in enumerate(AXES)}
            assert len(discovered["resources"]) == len(AXES)
            assert len(rig.events) == first_wire
            request = acquire(1, MODE)
            request["Acquire"].update(resources=discovered["resources"], until=discovered["grant_until"])
            granted = rig.call(owner, request)["Granted"]
            assert granted["until"] == discovered["grant_until"]
            grant = granted["grant"]
            try:
                before = sample(watch, grant)
            except AssertionError as error:
                state = rig.call(owner, query("Acquire", 1))
                captured = rig.events[first_wire:]
                raise AssertionError(
                    f"teaching had no usable first frame: grant={state}, frames={len(captured)}, writes={rig.writes()}"
                ) from error
            assert "Denied" in rig.call(owner, submit(1, grant, "HoldAndEnable"))
            move = {"Positions": [{"joint": f"axis-{i}", "rad": 0.1} for i, _ in enumerate(AXES)]}
            assert "Denied" in rig.call(owner, submit(2, grant, move))
            struct.pack_into("<H", rig.registers[17], POSITION, 2112)
            struct.pack_into("<H", rig.registers[17], POSITION + 2, 5)
            after = sample(watch, grant)
            assert after["sequence"] == before["sequence"] + 1
            assert (before["sample_index"], after["sample_index"]) == (0, 1)
            assert after["started_at"]["ns"] > before["finished_at"]["ns"]
            a = before["samples"][0][2]["Measured"]["position_rad"]
            b = after["samples"][0][2]["Measured"]["position_rad"]
            assert b > a
            assert not any(event["writes"] for event in rig.events[first_wire:])

            struct.pack_into("<H", rig.registers[17], POSITION + 2, 0)
            last = sample(watch, grant)
            terminal = rig.call(owner, release(1, "Grant", grant))
            assert terminal["Closed"]["handed_back"]
            assert rig.call(owner, query("Release", 1)) == terminal
            end = frame(watch)["TeachingEnded"]
            assert (end["binding"], end["grant"]) == ("fixture-binding", grant)
            assert end["required_samples"] == last["sample_index"] + 1
            assert end["ended_at"]["ns"] >= last["finished_at"]["ns"]
            assert not select.select([watch.stdout], [], [], 0.7)[0]
            writes = [(w["id"], w["register"], w["value"]) for event in rig.events[first_wire:]
                      for w in event["writes"]]
            assert all(reg == TORQUE and raw == 0 for _, reg, raw in writes)
            assert not any(reg == GOAL for _, reg, _ in writes)
            print(json.dumps({"teaching_mode": discovered, "grant": granted,
                              "first": before["sequence"], "next": after["sequence"],
                              "measured_positions": [a, b], "capture_writes": 0,
                              "release_writes": writes, "handoff": terminal}), flush=True)

            request["Acquire"]["number"] = 2
            missed = rig.call(owner, request)["Granted"]
            initial = sample(watch, missed["grant"])
            cutoff = initial["started_at"]["ns"] + 950_000_000
            assert time.monotonic_ns() < initial["started_at"]["ns"] + 500_000_000
            rig.server.send_signal(signal.SIGSTOP)
            try:
                time.sleep(max(0, (cutoff + 20_000_000 - time.monotonic_ns()) / 1e9))
            finally:
                rig.server.send_signal(signal.SIGCONT)
            closed = await_result(rig, owner, query("Acquire", 2), time.monotonic() + 3)
            assert closed["Closed"]["handed_back"], closed
            gap = frame(watch)["TeachingEnded"]
            assert gap["grant"] == missed["grant"] and gap["ended_at"]["ns"] >= cutoff
            assert gap["required_samples"] > initial["sample_index"] + 1
            assert not select.select([watch.stdout], [], [], 0.7)[0]
            assert all(reg != GOAL for reg, _ in rig.writes())
            print(json.dumps({"missed_sampling_cutoff_ns": cutoff, "handoff": closed, "coverage": gap,
                              "resumed_sampling": False}), flush=True)
        finally:
            watch.terminate()
    rig.stop()
