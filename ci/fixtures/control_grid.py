#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise the fixed grid and missing input with a live SDK socket and PTY."""
from pathlib import Path
import sys
import contextlib
import json
import struct
import tempfile
import time

from hd1910_device import POSITION, TORQUE
from rig import Rig, acquire, await_result, deadline, query, reference, release, submit


def run(binaries, scenario):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        mode = {
            "prefix-adopted": "tracking-dependent",
            "prefix-missing": "tracking-missing-predecessor",
        }.get(scenario, "tracking")
        rig.start(mode)
        client = rig.client()
        granted = rig.call(client, acquire(71, mode))
        grant = granted["Granted"]["grant"]
        held = rig.call(client, submit(1, grant, "HoldAndEnable"))
        assert held["Submitted"]["axes"][0]["adoption"] == "Adopted"
        start = time.monotonic()
        slots = []
        if scenario == "infeasible":
            impossible = reference(10, grant, 0, 4, 0.25)
            impossible["Submit"]["until"] = deadline(0.3)
            expected = {"Denied": "reference cannot finish before its deadline"}
            assert rig.call(client, impossible) == expected
            assert rig.call(client, query("Submit", 10)) == expected
            assert rig.call(client, impossible) == expected

        if scenario != "missing-first":
            original = reference(11, grant, 1, 3 if scenario == "overlap" else 1, 0.125)
            original["Submit"]["until"] = deadline(3 if scenario == "overlap" else 1.4)
            scheduled = rig.call(client, original)["Scheduled"]
            slots.append(await_result(rig, client, query({"Slot": 0}, 11), start + 0.45))
            assert ("Submitted" in slots[0] and slots[0]["Submitted"]["axes"][0]["adoption"] == "Adopted"), slots[0]
            assert slots[0]["Submitted"]["transaction"] == scheduled["first"]

        if scenario == "overlap":
            newer = reference(12, grant, 2, 1, 0.25)
            latest = rig.call(client, newer)["Scheduled"]
            slots.append(await_result(rig, client, query({"Slot": 0}, 12), start + 0.95))
            assert slots[-1]["Submitted"]["transaction"] == latest["first"]
            assert slots[-1]["Submitted"]["axes"][0]["adoption"] == "Adopted"
            assert "Denied" in await_result(rig, client, query({"Slot": 1}, 11), start + 1.3)
            slots.append(await_result(rig, client, query({"Slot": 2}, 11), start + 1.45))
            assert slots[-1]["Submitted"]["axes"][0]["adoption"] == "Adopted"
            assert slots[-1]["Submitted"]["transaction"]["request"] == scheduled["first"]["request"] + 2
            assert rig.call(client, original) == {"Scheduled": scheduled}

        if scenario.startswith("prefix-"):
            assert "Denied" in rig.call(client, submit(2, grant, "HoldAndEnable"))
            next_reference = reference(12, grant, 2, 1, 0.25)
            next_range = rig.call(client, next_reference)["Scheduled"]
            second = await_result(rig, client, query({"Slot": 0}, 12), start + 1.05)
            if scenario == "prefix-adopted":
                assert second["Submitted"]["transaction"] == next_range["first"]
                assert second["Submitted"]["axes"][0]["adoption"] == "Adopted"
            else:
                assert second == {"Denied": "policy candidate has no confirmed predecessor"}
            slots.append(second)

        protection_bound = start + (1.25 if scenario in ("missing-next", "infeasible") else 2.2)
        closed = await_result(rig, client, query("Acquire", 71), protection_bound)
        assert closed["Closed"]["handed_back"] is True
        assert closed["Closed"]["device_generation"] == granted["Granted"]["device_generation"]
        assert "Denied" in rig.call(client, reference(13, grant, 3, 1, 0.375))
        expected = [(42, 2048), (40, 1)]
        if scenario in ("missing-next", "infeasible", "prefix-missing"):
            expected += [(42, 2129)]
        elif scenario == "prefix-adopted":
            expected += [(42, 2129), (42, 2211)]
        elif scenario == "overlap":
            expected += [(42, 2129), (42, 2211), (42, 2129)]
        assert rig.writes() == expected + [(40, 0)], rig.writes()
        print(scenario, json.dumps({"elapsed_s": time.monotonic() - start, "writes": rig.writes(),
                                    "slots": slots, "closed": closed}), flush=True)


def receipt_capacity(binaries):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        rig.start()
        owner, observer = rig.client(), rig.client()
        grant = rig.call(owner, acquire(1))["Granted"]["grant"]
        requests = [submit(1, grant, "HoldAndEnable")]
        for number, rad in enumerate((0.125, -0.125, 0.25, -0.25), 2):
            requests.append(submit(number, grant, {"Positions": [{"joint": "elbow", "rad": rad}]}))

        receipts = [rig.call(owner, request) for request in requests[:4]]
        for receipt in receipts:
            assert receipt["Submitted"]["axes"][0]["adoption"] == "Adopted"
        denied = {"Denied": "HD1910 fleet receipt capacity exhausted"}
        before = rig.writes()
        assert before == [(42, 2048), (40, 1), (42, 2129), (42, 1967), (42, 2211)]
        assert rig.call(owner, requests[4]) == denied

        closed = rig.call(observer, release(1, "Grant", grant))
        assert closed["Closed"]["handed_back"] is True
        assert rig.call(observer, query("Release", 1)) == closed
        assert rig.call(observer, acquire(2)) == denied
        for number, (request, outcome) in enumerate(zip(requests, receipts + [denied]), 1):
            assert rig.call(observer, query("Submit", number)) == outcome
            assert rig.call(owner, request) == outcome
        assert rig.writes() == before + [(40, 0)], rig.writes()
        print("receipt-capacity", json.dumps({"retained": len(receipts), "denied": denied,
                                               "closed": closed, "writes": rig.writes()}), flush=True)


def stop_readback(binaries, scenario):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        rig.start(observations="serve-skill")
        claim = rig.directory / "claim.json"
        claim.write_text(json.dumps({"run_binding": "fixture-binding", "execution": "fleet-stop",
                                     "step": "0", "target_revision": 1, "modes": ["discrete"],
                                     "until": deadline(30)}))
        owner, observer = rig.client(claim), rig.client(claim)
        granted = rig.call(owner, acquire(1))["Granted"]
        grant = granted["grant"]
        assert rig.call(owner, submit(1, grant, "HoldAndEnable"))["Submitted"]["axes"][0]["adoption"] == "Adopted"
        if scenario == "settles":
            handback = rig.client(claim)
            rig.send(handback, {"Wait": {"operation": {"kind": "Acquire", "number": 1},
                                        "condition": "Handback", "until": deadline(3)}})
        registers = rig.registers[17]
        samples = []

        def follow_torque_off(frame, writes):
            if any(write["register"] == TORQUE and write["value"] == 0 for write in writes):
                struct.pack_into("<Hh", registers, POSITION,
                                 4096 if scenario == "invalid" else 2048,
                                 0 if scenario == "rebound" else 50)
            elif registers[TORQUE] == 0 and frame[4] in (0x02, 0x82) and frame[5] == POSITION:
                samples.append(struct.unpack_from("<Hh", registers, POSITION))
                if scenario == "settles":
                    struct.pack_into("<h", registers, POSITION + 2, 0)
                elif scenario == "rebound":
                    struct.pack_into("<h", registers, POSITION + 2, 50)
            return False

        rig.trigger = follow_torque_off
        original = release(1, "Grant", grant)
        started = time.monotonic()
        closed = rig.call(observer, original)
        elapsed = time.monotonic() - started
        assert closed["Closed"]["device_generation"] == granted["device_generation"]
        assert closed["Closed"]["handed_back"] == (scenario == "settles"), closed
        if scenario == "settles":
            assert samples == [(2048, 50), (2048, 0), (2048, 0)], samples
            assert rig.receive(handback) == closed
        elif scenario == "invalid":
            assert samples == [(4096, 50)], samples
        else:
            assert 1 < len(samples) <= 5, len(samples)
            if scenario == "rebound":
                assert samples[0] == (2048, 0), samples
            moving = samples[1:] if scenario == "rebound" else samples
            assert all(sample == (2048, 50) for sample in moving), samples
            assert elapsed < 1.5, elapsed
        assert rig.call(observer, query("Acquire", 1)) == closed
        assert rig.call(observer, query("Release", 1)) == closed
        assert rig.call(observer, original) == closed
        assert rig.writes() == [(42, 2048), (40, 1), (40, 0)], rig.writes()
        print("fleet-stop-readback", json.dumps({"scenario": scenario, "elapsed_s": elapsed,
                                                  "reads": len(samples), "closed": closed,
                                                  "writes": rig.writes()}), flush=True)


def physical_prefix(binaries, case, mode, present, expected, speed=0):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        rig.start(mode)
        client = rig.client()
        grant = rig.call(client, acquire(71, mode))["Granted"]["grant"]
        assert rig.call(client, submit(1, grant, "HoldAndEnable"))["Submitted"]["axes"][0]["adoption"] == "Adopted"
        start = time.monotonic()
        first = reference(11, grant, 1, 1, 0.125)
        scheduled = rig.call(client, first)["Scheduled"]
        adopted = await_result(rig, client, query({"Slot": 0}, 11), start + 0.45)["Submitted"]
        assert adopted["transaction"] == scheduled["first"]
        assert adopted["axes"][0]["adoption"] == "Adopted"
        assert struct.unpack_from("<H", rig.registers[17], POSITION)[0] == 2048
        struct.pack_into("<Hh", rig.registers[17], POSITION, present, speed)

        if expected == "position unavailable" or speed:
            def restore_after_reply(frame, _):
                if frame[4:6] == bytes([2, POSITION]):
                    struct.pack_into("<Hh", rig.registers[17], POSITION, 2048, 0)
                    rig.trigger = None
                return False
            rig.trigger = restore_after_reply

        second = reference(12, grant, 2, 1, 0.25)
        recorded = rig.call(client, second)
        following = await_result(rig, client, query({"Slot": 0}, 12), start + 1.05)
        writes = [(42, 2048), (40, 1), (42, 2129)]
        if expected is None:
            assert following["Submitted"]["transaction"] == recorded["Scheduled"]["first"]
            assert following["Submitted"]["axes"][0]["adoption"] == "Adopted"
            writes.append((42, 2211))
        else:
            assert following == {"Denied": expected}, following
        closed = await_result(rig, client, query("Acquire", 71), start + 2.2)
        assert closed["Closed"]["handed_back"]
        assert rig.call(client, second) == recorded
        assert rig.call(client, query({"Slot": 0}, 12)) == following
        assert rig.writes() == writes + [(40, 0)], rig.writes()
        print(case, json.dumps({"present": present, "speed": speed, "first": adopted, "second": following,
                                "closed": closed, "writes": rig.writes()}), flush=True)


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    for name in ("missing-first", "missing-next", "infeasible", "overlap", "prefix-adopted", "prefix-missing"):
        run(binaries, name)
    unqualified = "physical prefix is not qualified through adoption"
    physical_prefix(binaries, "physical-unmet", "tracking-physical", 2048, unqualified)
    physical_prefix(binaries, "physical-expiry", "tracking-physical-expiry", 2129, unqualified)
    physical_prefix(binaries, "physical-drift", "tracking-physical", 2121, unqualified)
    physical_prefix(binaries, "physical-velocity", "tracking-physical", 2129, unqualified, speed=50)
    physical_prefix(binaries, "physical-missing", "tracking-physical", 4096, "position unavailable")
    physical_prefix(binaries, "physical-unbound", "tracking-observed-unbound", 2129, unqualified)
    physical_prefix(binaries, "physical-confirmed", "tracking-physical", 2129, None)
    physical_prefix(binaries, "physical-observed", "tracking-observed", 2129, None)
    receipt_capacity(binaries)
    for name in ("settles", "invalid", "still-moving", "rebound"):
        stop_readback(binaries, name)
