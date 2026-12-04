#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Replay overlapping policy fragments through the packaged SDK and HD1910 PTY."""
import sys
import contextlib
import json
import math
from pathlib import Path
import tempfile
import time

from rig import Rig, acquire, await_result, deadline, query, reference, release, submit


def wait_for(path, until):
    while not path.exists() and time.monotonic() < until:
        time.sleep(0.001)
    assert path.exists(), path


def allow(path, seq, until):
    (path / f"allow-{seq}").touch()
    wait_for(path / f"done-{seq}", until)


def run(binaries, order):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        work = Path(directory)
        if order == "nonfinite-action":
            (work / order).touch()
        rig.start("fragment-replay")
        client = rig.client()
        grant = rig.call(client, acquire(30, "fragment-replay"))["Granted"]["grant"]
        held = rig.call(client, submit(1, grant, "HoldAndEnable"))
        assert held["Submitted"]["axes"][0]["adoption"] == "Adopted"
        request = reference(31, grant, 1, 7, 0.1)
        request["Submit"]["until"] = deadline(4)
        scheduled = rig.call(client, request)
        first = scheduled["Scheduled"]["first"]
        stop = time.monotonic() + 3.85
        slots = []

        def read_slot(i):
            result = await_result(rig, client, query({"Slot": i}, 31), stop)["Submitted"]
            assert result["transaction"] == {**first, "request": first["request"] + i}
            assert result["axes"][0]["adoption"] in ("Adopted", "AlreadySatisfied")
            slots.append(result["axes"][0]["adoption"])
            return result

        wait_for(work / "started-0", stop)
        if order == "duplicate":
            allow(work, 0, stop)
            assert rig.call(client, request) == scheduled
            assert read_slot(0)["axes"][0]["adoption"] == "Adopted"
            wait_for(work / "started-1", stop)
            allow(work, 1, stop)
            read_slot(1)
            read_slot(2)
            read_slot(3)
            read_slot(4)
            angles = [0.08, 0.23, 0.29, 0.35, 0.0]
            actions = [[], [0, 0], [1, 0], [1, 1], [1, 2], []]
        else:
            assert read_slot(0)["axes"][0]["adoption"] == "AlreadySatisfied"
            wait_for(work / "started-1", stop)
            assert not (work / "done-0").exists()
            assert read_slot(1)["axes"][0]["adoption"] == "AlreadySatisfied"
            first_ready, second_ready = (1, 0) if order.startswith("B") else (0, 1)
            allow(work, first_ready, stop)
            if order.endswith("late"):
                read_slot(2)
                allow(work, second_ready, stop)
            else:
                allow(work, second_ready, stop)
                read_slot(2)
            assert (work / f"done-{first_ready}").stat().st_mtime_ns <= (
                work / f"done-{second_ready}").stat().st_mtime_ns
            read_slot(3)
            read_slot(4)
            angles = [0.14 if order == "A-late" else 0.29, 0.35, 0.0]
            actions = [[], [], [], [0, 2] if order == "A-late" else [1, 1], [1, 2], []]

        assert read_slot(5)["axes"][0]["adoption"] == "AlreadySatisfied"
        assert read_slot(6)["axes"][0]["adoption"] == "AlreadySatisfied"
        actions.append([] if order == "nonfinite-action" else [5, 0])

        closed = rig.call(client, release(1, "Grant", grant))["Closed"]
        assert closed["handed_back"] is True
        expected = [(42, 2048), (40, 1)]
        expected.extend((42, 2048 + round(angle * 4096 / (2 * math.pi))) for angle in angles)
        assert rig.writes() == expected + [(40, 0)], (order, rig.writes())
        assert sorted(p.name for p in work.glob("advance-*")) == [f"advance-{i}" for i in range(7)]
        observed_actions = [json.loads((work / f"advance-{i}").read_text()) for i in range(7)]
        assert observed_actions == actions, (order, observed_actions)
        print(order, json.dumps({"adoption": slots, "previous_actions": observed_actions,
                                 "writes": rig.writes()}), flush=True)


def revoke_in_flight(binaries):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        work = Path(directory)
        rig.start("fragment-replay")
        client = rig.client()
        grant = rig.call(client, acquire(30, "fragment-replay"))["Granted"]["grant"]
        rig.call(client, submit(1, grant, "HoldAndEnable"))
        request = reference(31, grant, 1, 5, 0.1)
        request["Submit"]["until"] = deadline(4)
        assert "Scheduled" in rig.call(client, request)
        stop = time.monotonic() + 3
        wait_for(work / "started-0", stop)
        closed = rig.call(client, release(1, "Grant", grant))["Closed"]
        assert closed["handed_back"] is True
        assert "previous policy" in rig.call(client, acquire(41, "fragment-replay"))["Denied"]
        allow(work, 0, stop)
        for number in range(42, 542):
            result = rig.call(client, acquire(number, "fragment-replay"))
            if "Granted" in result:
                assert result["Granted"]["device_generation"] != closed["device_generation"]
                break
            assert "previous policy" in result["Denied"]
            assert time.monotonic() < stop
            time.sleep(0.002)
        else:
            raise AssertionError("closed policy worker did not return its computation budget")
        assert [(reg, value) for reg, value in rig.writes() if reg == 42] == [(42, 2048)]
        print("revoked-fragment", json.dumps({"handoff": closed, "writes": rig.writes()}), flush=True)


def across_references(binaries):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        work = Path(directory)
        rig.start("fragment-replay")
        client = rig.client()
        grant = rig.call(client, acquire(30, "fragment-replay"))["Granted"]["grant"]
        rig.call(client, submit(1, grant, "HoldAndEnable"))
        a = rig.call(client, reference(31, grant, 1, 3, 0.1))["Scheduled"]["first"]
        stop = time.monotonic() + 2
        wait_for(work / "started-0", stop)
        allow(work, 0, stop)
        first = await_result(rig, client, query({"Slot": 0}, 31), stop)["Submitted"]
        assert first["transaction"] == a and first["axes"][0]["adoption"] == "Adopted"

        b = rig.call(client, reference(32, grant, 2, 1, 0.25))["Scheduled"]["first"]
        wait_for(work / "started-1", stop)
        middle = await_result(rig, client, query({"Slot": 0}, 32), stop)["Submitted"]
        assert middle["transaction"] == b and middle["axes"][0]["adoption"] == "Adopted"
        assert "Denied" in await_result(rig, client, query({"Slot": 1}, 31), stop)
        last = await_result(rig, client, query({"Slot": 2}, 31), stop)["Submitted"]
        assert last["transaction"] == {**a, "request": a["request"] + 2}
        assert last["axes"][0]["adoption"] == "Adopted"
        assert not (work / "done-1").exists()
        assert json.loads((work / "advance-2").read_text()) == [0, 1]

        assert rig.call(client, release(1, "Grant", grant))["Closed"]["handed_back"]
        assert rig.writes() == [(42, 2048), (40, 1), (42, 2100), (42, 2120), (42, 2139), (40, 0)]
        print("across-references", json.dumps({"original_transactions": [a, b], "writes": rig.writes()}),
              flush=True)


def slot_rejection(binaries, case, reason):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        work = Path(directory)
        (work / "slot-rejection").write_text(case)
        rig.start("fragment-replay")
        client = rig.client()
        granted = rig.call(client, acquire(30, "fragment-replay"))["Granted"]
        grant = granted["grant"]
        held = rig.call(client, submit(1, grant, "HoldAndEnable"))
        assert held["Submitted"]["axes"][0]["adoption"] == "Adopted"

        offset = int(case.startswith("older-"))
        original = reference(31, grant, 1, offset + 1, 0.1)
        scheduled = rig.call(client, original)
        assert "Scheduled" in scheduled
        stop = time.monotonic() + 2.7
        if offset:
            adopted = await_result(rig, client, query({"Slot": 0}, 31), stop)["Submitted"]
            assert adopted["transaction"] == scheduled["Scheduled"]["first"]
            assert adopted["axes"][0]["adoption"] == "Adopted"
        original_slot = query({"Slot": offset}, 31)
        rejected = {"Denied": reason}
        assert (actual := await_result(rig, client, original_slot, stop)) == rejected, (case, actual)
        if case == "late":
            wait_for(work / "late-error", stop)
        closed = await_result(rig, client, query("Acquire", 30), stop)["Closed"]
        assert closed["device_generation"] == granted["device_generation"] and closed["handed_back"]
        assert rig.call(client, original) == scheduled
        assert rig.call(client, original_slot) == rejected
        writes = [(42, 2048), (40, 1)] + ([(42, 2100)] if offset else []) + [(40, 0)]
        assert rig.writes() == writes, (case, rig.writes())
        print(case, json.dumps({"slot": original_slot, "outcome": rejected, "closed": closed,
                                "writes": writes}), flush=True)


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    for vector in ("AB", "BA", "A-late", "B-late", "duplicate", "nonfinite-action"):
        run(binaries, vector)
    across_references(binaries)
    revoke_in_flight(binaries)
    no_candidate = "no qualified policy candidate at the cutoff"
    evaluation_failed = "policy evaluation failed for the slot"
    for case, reason in (
        ("state", "policy state preparation failed for the slot"),
        ("evaluation", evaluation_failed),
        ("range", "policy candidate position is outside the bound joint range"),
        ("action", "policy candidate action is not finite"),
        ("late", no_candidate),
        ("older-range", no_candidate),
        ("older-prefix", evaluation_failed),
    ):
        slot_rejection(binaries, case, reason)
