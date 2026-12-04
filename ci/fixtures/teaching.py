#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Replay timed teaching input through the packaged SDK, Core and PTY."""

from pathlib import Path
import sys
import contextlib
import json
import struct
import tempfile
import time

from rig import Rig, acquire, await_result, query, reference, release, submit
from hd1910_device import GOAL, POSITION, TORQUE


def playback(number, grant, start=0.0):
    return submit(number, grant, {"Playback": {
        "sequence": number,
        "waypoints": [
            {"elapsed_ns": 0, "positions": [{"joint": "elbow", "rad": start}]},
            {"elapsed_ns": 250_000_000, "positions": [{"joint": "elbow", "rad": 0.125}]},
            {"elapsed_ns": 500_000_000, "positions": [{"joint": "elbow", "rad": 0.25}]},
        ],
    }})


def run(binaries, scenario):
    with tempfile.TemporaryDirectory() as work, contextlib.closing(Rig(binaries, work)) as rig:
        mode = "teaching-guard" if scenario == "external-guard" else "teaching"
        rig.start(mode)
        owner, observer = rig.client(), rig.client()
        request = acquire(71, mode)
        expected_mode = {"binding": request["Acquire"]["binding"], "mode": mode}
        discovered = rig.call(owner, {"QueryMode": expected_mode})["Mode"]["teaching_control"]
        assert discovered["kind"] == "Playback" and discovered["resources"] == ["elbow"]
        request["Acquire"].update(resources=discovered["resources"], until=discovered["grant_until"])
        granted = rig.call(owner, request)["Granted"]
        assert granted["until"] == discovered["grant_until"]
        grant = granted["grant"]

        if scenario != "disabled":
            held = rig.call(owner, submit(1, grant, "HoldAndEnable"))
            assert held["Submitted"]["axes"][0]["adoption"] == "Adopted"

        if scenario in ("complete", "pause"):
            def follow_targets(_, writes):
                for write in writes:
                    if write["register"] == GOAL:
                        struct.pack_into("<H", rig.registers[17], POSITION, write["value"])
                return False
            rig.trigger = follow_targets

        if scenario == "complete":
            wrong = rig.call(owner, reference(8, grant, 0, 1, 0.125))
            assert wrong == {"Denied": "reference does not match the active policy"}
            bad = playback(9, grant)
            bad["Submit"]["command"]["Playback"]["waypoints"][1]["elapsed_ns"] = 0
            denied = {"Denied": "teaching times must increase strictly"}
            assert rig.call(owner, bad) == rig.call(observer, query("Submit", 9)) == denied

        request = playback(10, grant, 0.125 if scenario == "entry" else 0.0)
        scheduled = rig.call(owner, request)
        count = scheduled["Scheduled"]["slots"]
        assert count == (4 if scenario == "entry" else 5)
        assert rig.call(owner, request) == scheduled
        if scenario == "complete":
            replacement = rig.call(owner, playback(11, grant))
            assert replacement == {"Denied": "a playback activation already has a trajectory"}

        def slot(offset):
            return await_result(rig, observer, query({"Slot": offset}, 10), time.monotonic() + 3)

        if scenario == "pause":
            first = slot(0)
            second = slot(1)
            stopped = rig.call(observer, release(1, "Grant", grant))
            if stopped == "Pending":
                stopped = await_result(rig, observer, query("Release", 1), time.monotonic() + 2)
            assert stopped["Closed"]["handed_back"]
            rows = [first, second] + [slot(i) for i in range(2, count)]
        else:
            rows = [slot(i) for i in range(count)]
        terminal = await_result(rig, observer, query("Acquire", 71), time.monotonic() + 3)
        assert terminal["Closed"]["handed_back"]
        assert rig.call(owner, request) == rig.call(observer, query("Submit", 10)) == scheduled

        adopted = {"complete": 5, "lag": 2, "pause": 2, "external-guard": 1}.get(scenario, 0)
        if scenario == "external-guard":
            assert rows[1] == {"Denied": "playback candidate outside motion bounds"}, rows
        first = scheduled["Scheduled"]["first"]
        for offset, row in enumerate(rows):
            if offset < adopted:
                result = row["Submitted"]
                assert result["transaction"] == dict(first, request=first["request"] + offset)
                assert result["axes"][0]["adoption"] == ("AlreadySatisfied" if offset == 0 else "Adopted")
            else:
                assert "Denied" in row, row
        expected = [(GOAL, 2048), (TORQUE, 1)] if scenario != "disabled" else []
        expected += [(GOAL, rad) for rad in [2089, 2129, 2170, 2211][:max(0, adopted - 1)]]
        expected.append((TORQUE, 0))
        assert rig.writes() == expected, rig.writes()
        continuation = None
        if scenario == "pause":
            until = time.monotonic() + 1
            application = 72
            while True:
                successor = rig.call(owner, acquire(application, "teaching"))
                if "Granted" in successor:
                    break
                assert successor == {"Denied": "previous policy still owns the computation slot"}
                assert time.monotonic() < until
                application += 1
                time.sleep(0.002)
            new_grant = successor["Granted"]["grant"]
            assert new_grant != grant
            assert rig.call(owner, submit(12, new_grant, "HoldAndEnable"))["Submitted"]["axes"][0]["adoption"] == "Adopted"
            rest = playback(13, new_grant, 0.0625)
            remaining = rig.call(owner, rest)["Scheduled"]
            assert remaining["slots"] == 4 and remaining["first"]["generation"] != first["generation"]
            continued = []
            for i in range(4):
                row = await_result(rig, observer, query({"Slot": i}, 13), time.monotonic() + 3)
                continued.append(row)
                result = row["Submitted"]
                assert result["transaction"] == dict(remaining["first"], request=remaining["first"]["request"] + i)
                assert result["axes"][0]["adoption"] == ("AlreadySatisfied" if i == 0 else "Adopted")
            resumed = await_result(rig, observer, query("Acquire", application), time.monotonic() + 3)
            assert resumed["Closed"]["handed_back"]
            assert [slot(i) for i in range(count)] == rows
            assert rig.writes() == expected + [(TORQUE, 1), (GOAL, 2129), (GOAL, 2170),
                                               (GOAL, 2211), (TORQUE, 0)], rig.writes()
            continuation = {"scheduled": remaining, "slots": continued, "closed": resumed}
        print(scenario, json.dumps({"teaching_mode": discovered, "scheduled": scheduled, "slots": rows,
                                    "closed": terminal, "continuation": continuation,
                                    "writes": rig.writes()}), flush=True)


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    for case in ("complete", "entry", "lag", "pause", "disabled", "external-guard"):
        run(binaries, case)
