#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise configured stopped handoff through the packaged SDK and HD1910 backend."""

from pathlib import Path
import sys
import contextlib
import json
import sqlite3
import struct
import tempfile
import time

from hd1910_device import POSITION, TORQUE
from rig import Rig, acquire, await_result, deadline, query, release, submit


def run(binaries, scenario):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        rig.start("routine")
        owner, successor, observer = (rig.client() for _ in range(3))
        old = rig.call(owner, acquire(10, "routine"))["Granted"]
        old_grant = old["grant"]
        hold = submit(1, old_grant, "HoldAndEnable")
        held = rig.call(owner, hold)
        assert held["Submitted"]["axes"][0]["adoption"] == "Adopted"

        assert rig.call(observer, acquire(11, "unrelated")) == {"Denied": "physical scope is occupied"}
        short = acquire(12, "takeover")
        short["Acquire"]["until"] = deadline(0.3)
        assert rig.call(observer, short) == {"Denied": "application has insufficient time for stopped handoff"}
        assert rig.call(observer, query("Acquire", 10)) == {"Granted": old}
        assert rig.writes() == [(42, 2048), (40, 1)]

        takeover = acquire(13, "takeover")
        withdrawal = None
        expiry = scenario == "expires-while-stopping"
        if scenario == "unconfirmed":
            def starts_moving(_, writes):
                if any(w["register"] == 40 and w["value"] == 0 for w in writes):
                    struct.pack_into("<H", rig.registers[17], 58, 50)
                return False

            rig.trigger = starts_moving
        elif expiry or scenario.startswith("withdraw-"):
            after_off = False
            during_opening = scenario == "withdraw-while-opening"

            def pause_after_disable(frame, writes):
                nonlocal after_off
                after_off |= any(w["register"] == TORQUE and w["value"] == 0 for w in writes)
                if not after_off or frame[4:6] != bytes([2, POSITION]):
                    return False
                if not during_opening:
                    return True
                # The last stop sample still belongs to the predecessor. The
                # next owner's reads start after durable handback.
                prior = rig.call(observer, query("Acquire", 10))
                return isinstance(prior, dict) and prior.get("Closed", {}).get("handed_back", False)

            rig.trigger = pause_after_disable
            if expiry:
                takeover["Acquire"]["until"] = deadline(1.3)
            rig.send(successor, takeover)
            try:
                assert rig.reached.wait(1.5), scenario
                assert rig.call(observer, query("Acquire", 13)) == "Pending"
                if expiry:
                    with contextlib.closing(sqlite3.connect(rig.directory / "control.sqlite")) as writer:
                        writer.execute("BEGIN IMMEDIATE")
                        rig.done.set()
                        remaining = takeover["Acquire"]["until"]["ns"] - time.monotonic_ns()
                        time.sleep(max(0, remaining / 1e9) + 0.025)
                        assert rig.call(observer, query("Acquire", 13)) == "Pending"
                        writer.rollback()
                else:
                    withdrawal = release(1, "Application", 13)
                    withdrawal_result = rig.call(observer, withdrawal)
                    if during_opening:
                        assert withdrawal_result == "Pending", (scenario, withdrawal_result)
                    else:
                        assert "Closed" in withdrawal_result, (scenario, withdrawal_result)
                        assert withdrawal_result["Closed"]["device_generation"] is None
            finally:
                rig.done.set()
            result = rig.receive(successor)

        if withdrawal is None and not expiry:
            result = rig.call(successor, takeover)
        closed = rig.call(observer, query("Acquire", 10))["Closed"]
        assert closed["grant"] == old_grant
        assert closed["device_generation"] == old["device_generation"]
        assert rig.call(observer, query("Submit", 1)) == held
        stale = submit(2, old_grant, {"Positions": [{"joint": "elbow", "rad": 0.125}]})
        assert "Denied" in rig.call(owner, stale)
        assert rig.call(successor, takeover) == result
        assert rig.call(observer, query("Acquire", 13)) == result
        stopped = [(42, 2048), (40, 1), (40, 0)]
        assert rig.writes() == stopped, rig.writes()

        if scenario == "unconfirmed":
            assert not closed["handed_back"]
            assert result == {"Denied": "predecessor handoff could not be confirmed"}
            assert rig.call(observer, acquire(14, "takeover")) == {"Denied": "physical scope is occupied"}
            rig.trigger = None
            struct.pack_into("<H", rig.registers[17], 58, 0)
            retry = rig.call(observer, release(2, "Grant", old_grant))["Closed"]
            assert retry["handed_back"] and rig.writes() == stopped
        elif expiry:
            assert closed["handed_back"] and result == {"Denied": "timed out"}
            assert "Granted" in rig.call(observer, acquire(14, "takeover"))
        elif withdrawal is not None:
            assert closed["handed_back"] and result["Closed"]["handed_back"]
            assert result["Closed"]["device_generation"] is None
            assert rig.call(observer, query("Release", 1)) == result
            assert rig.call(observer, withdrawal) == result
            assert "Granted" in rig.call(observer, acquire(14, "takeover"))
            assert rig.writes() == stopped
        else:
            assert closed["handed_back"]
            new = result["Granted"]
            assert new["device_generation"] != old["device_generation"]
            assert rig.call(owner, acquire(15, "routine")) == {"Denied": "physical scope is occupied"}
            new_hold = rig.call(successor, submit(3, new["grant"], "HoldAndEnable"))
            assert new_hold["Submitted"]["transaction"]["generation"] == new["device_generation"]
            assert new_hold["Submitted"]["axes"][0]["adoption"] == "Adopted"
            assert rig.call(observer, release(3, "Grant", new["grant"]))["Closed"]["handed_back"]
            assert rig.writes() == stopped + [(40, 1), (40, 0)], rig.writes()
        print("preemption-" + scenario, json.dumps({"old": closed, "successor": result, "writes": rig.writes()}), flush=True)


def release_and_disconnect(binaries, release_first):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        rig.start("discrete")
        owner, releaser, reader = (rig.client() for _ in range(3))
        active = rig.call(owner, acquire(10))["Granted"]
        hold = rig.call(owner, submit(1, active["grant"], "HoldAndEnable"))
        assert hold["Submitted"]["axes"][0]["adoption"] == "Adopted"
        mark = len(rig.events)
        relinquish = release(1, "Grant", active["grant"])
        # Keep the real backend's revoke in progress until the other caller arrives.
        rig.trigger = lambda frame, _: (
            (TORQUE, 0) in rig.writes() and frame[4:7] == bytes([2, TORQUE, 1])
        )

        def disconnect():
            owner.kill()
            owner.communicate(timeout=1)

        if release_first:
            rig.send(releaser, relinquish)
        else:
            disconnect()
        try:
            assert rig.reached.wait(.5), rig.events[mark:]
            assert "Granted" in rig.call(reader, query("Acquire", 10))
            if release_first:
                disconnect()
            else:
                assert rig.call(releaser, relinquish) == "Pending"
                assert rig.call(reader, query("Release", 1)) == "Pending"
        finally:
            rig.done.set()

        if release_first:
            first_reply = rig.receive(releaser)
            assert "Closed" in first_reply, first_reply
        else:
            first_reply = "Pending"
        closed = await_result(rig, reader, query("Acquire", 10), time.monotonic() + 1.5)
        handback = await_result(rig, reader, query("Release", 1), time.monotonic() + 1.5)
        assert closed == handback and closed["Closed"]["handed_back"], (closed, handback)
        assert closed["Closed"]["device_generation"] == active["device_generation"], closed
        assert first_reply in ("Pending", handback), first_reply
        assert rig.call(reader, query("Submit", 1)) == hold
        stop = [(w["register"], w["value"]) for frame in rig.events[mark:] for w in frame["writes"]]
        assert stop == [(TORQUE, 0)], stop
        after = len(rig.events)
        assert rig.call(releaser, relinquish) == handback and len(rig.events) == after
        with contextlib.closing(sqlite3.connect(rig.directory / "control.sqlite")) as ledger:
            saved = {kind: json.loads(outcome) for kind, outcome in ledger.execute(
                "SELECT kind,outcome FROM operations WHERE kind IN ('acquire','release')"
            )}
        assert saved == {"acquire": closed, "release": handback}, saved
        print("release-disconnect", json.dumps({"release_first": release_first, "first_reply": first_reply,
                                                "durable": saved, "wire": rig.events[mark:],
                                                "replay_frames": 0}), flush=True)


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    for case in ("granted", "unconfirmed", "withdraw-while-stopping", "withdraw-while-opening",
                 "expires-while-stopping"):
        run(binaries, case)
    for first in (True, False):
        release_and_disconnect(binaries, first)
