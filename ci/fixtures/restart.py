#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only
"""Drive packaged Core with SDK peers, a persistent PTY and controlled crashes."""
import sys
import contextlib
import json
from pathlib import Path
import sqlite3
import struct
import tempfile
import time

from rig import Rig, acquire, query, release, submit

def handoff(rig, case, original, hold, hold_receipt, client):
    grant = original["Granted"]["grant"]
    request = release(2, "Grant", grant)

    def still_moving(_, writes):
        if any(w["register"] == 40 and w["value"] == 0 for w in writes):
            struct.pack_into("<H", rig.registers[17], 58, 50)
        return False

    rig.trigger = still_moving
    initial = rig.call(client, request)
    assert initial["Closed"]["handed_back"] is False
    assert "Denied" in rig.call(client, acquire(11))
    stopped_writes = rig.writes()
    assert stopped_writes == [(42, 2048), (40, 1), (40, 0)]
    rig.trigger = None

    rebound = case == "restart-changed-binding"
    if case != "restart-moving":
        struct.pack_into("<H", rig.registers[17], 58, 0)
    frame_count = len(rig.events)
    if case != "handoff":
        rig.crash()
        rig.start(rebound=rebound)
        client = rig.client()
    first_readback = rig.call(client, query("Acquire", 10))
    if rebound:
        assert first_readback["Closed"]["handed_back"] is False
        assert "another run binding" in first_readback["Closed"]["evidence"]
        changed = acquire(12)
        changed["Acquire"]["binding"] = "fixture-replacement"
        assert rig.call(client, changed) == {"Denied": "physical scope is occupied"}
        assert rig.call(client, request) == initial
        assert rig.writes() == stopped_writes
        rig.crash()
        rig.start()
        client = rig.client()
    elif case == "restart-moving":
        assert first_readback["Closed"]["handed_back"] is False
        assert rig.call(client, acquire(12)) == {"Denied": "physical scope is occupied"}
        struct.pack_into("<H", rig.registers[17], 58, 0)

    startup = rig.call(client, query("Acquire", 10))
    assert startup["Closed"]["handed_back"] == (case in ("restart-stopped", "restart-changed-binding"))
    second = rig.call(client, release(3, "Application", 10))
    assert second["Closed"]["handed_back"] is True
    assert second["Closed"]["device_generation"] == original["Granted"]["device_generation"]
    assert len(rig.events) > frame_count and rig.writes() == stopped_writes
    assert rig.call(client, query("Submit", 1)) == hold_receipt
    assert rig.call(client, hold) == hold_receipt
    assert rig.call(client, query("Release", 2)) == initial
    assert rig.call(client, request) == initial
    assert rig.call(client, query("Acquire", 10)) == second
    assert rig.call(client, query("Release", 3)) == second
    successor = rig.call(client, acquire(13))["Granted"]
    assert successor["device_generation"] != second["Closed"]["device_generation"]
    assert rig.writes() == stopped_writes
    return dict(while_moving=initial, first_readback=first_readback, after_stop=second, writes=stopped_writes)


def run(binaries, case):
    with tempfile.TemporaryDirectory() as directory:
        with contextlib.closing(Rig(binaries, directory)) as rig:
            rig.start()
            first = rig.client()
            early = release(1, "Application", 10)
            assert rig.call(first, early) == "NotFound"
            acq = acquire(10)
            owner = rig.call(first, acq)
            grant = owner["Granted"]["grant"]
            assert rig.call(first, early) == "NotFound"
            hold = submit(1, grant, "HoldAndEnable")
            receipt = rig.call(first, hold)
            assert receipt["Submitted"]["axes"][0]["adoption"] == "Adopted"
            assert rig.writes() == [(42, 2048), (40, 1)]
            protect = rig.client()
            requested = release(2, "Grant", grant)
            if case == "handoff" or case.startswith("restart-"):
                return handoff(rig, case, owner, hold, receipt, protect)
            if case == "blocked":
                with contextlib.closing(sqlite3.connect(rig.directory/"control.sqlite")) as writer:
                    writer.execute("BEGIN IMMEDIATE")
                    probe = rig.call(protect, query("Acquire", 10))
                    assert probe == owner
                    start = time.monotonic()
                    rig.send(protect, requested)
                    # The test assembly's protection bound is one second.
                    fenced = False
                    while time.monotonic() - start < 1.25:
                        if (40, 0) in rig.writes():
                            fenced = True
                            break
                        time.sleep(.005)
                    blocked_writes = rig.writes()
                    pending_release = rig.call(first, query("Release", 2))
                    assert pending_release == "Pending"
                    blocked_s = time.monotonic() - start
                    writer.rollback()
                result = rig.receive(protect)
                assert result["Closed"]["handed_back"]
                assert rig.call(first, query("Release", 2)) == result
                next_owner = rig.call(first, acquire(11))["Granted"]
                assert next_owner["grant"] != grant
                old_retry = rig.call(protect, requested)
                old_grant = rig.call(protect, release(3, "Grant", grant))
                old_app = rig.call(protect, release(4, "Application", 10))
                still_granted = rig.call(first, query("Acquire", 11))
                assert still_granted["Granted"] == next_owner
                return dict(fenced_by_bound=fenced, blocked_s=blocked_s, blocked_writes=blocked_writes,
                            pending_release=pending_release, writes_after_unlock=rig.writes(),
                            old_request=old_retry, old_grant=old_grant,
                            old_application=old_app)
            move = submit(2, grant, {"Positions": [{"joint": "elbow", "rad": .125}]})
            before_crash = None
            if case == "unproven-stop":
                rig.crash()
                rig.registers[17][40] = 0
            elif case == "before-register":
                with contextlib.closing(sqlite3.connect(rig.directory/"control.sqlite")) as writer:
                    writer.execute("BEGIN IMMEDIATE")
                    rig.send(first, move)
                    time.sleep(.2)
                    rig.crash()
                    writer.rollback()
            elif case in ("registered", "after-write"):
                if case == "registered":
                    rig.trigger = lambda frame, _: frame[4:6] == bytes([2,30])
                else:
                    rig.trigger = lambda frame, _: frame[4:7] == bytes([2,42,2])
                rig.send(first, move)
                assert rig.reached.wait(3)
                with contextlib.closing(sqlite3.connect(rig.directory/"control.sqlite")) as reader:
                    identity = reader.execute("SELECT outcome FROM operations WHERE kind='submit' AND number='2'").fetchone()
                    before_crash = json.loads(identity[0])
                rig.crash()
            else:
                raise ValueError(case)
            last = len(rig.writes())
            rig.start()
            q = rig.client()
            original = rig.call(q, query("Submit", 2))
            original_hold = rig.call(q, query("Submit", 1))
            closed = rig.call(q, query("Acquire", 10))
            assert original_hold == receipt
            assert closed["Closed"]["handed_back"] is False
            assert "Denied" in rig.call(q, acquire(12))
            if case in ("registered", "after-write"):
                assert rig.call(q, move) == original
            if case == "unproven-stop":
                assert rig.call(q, release(3, "Grant", grant))["Closed"]["handed_back"] is False
                assert rig.registers[17][40] == 0
            still = len(rig.writes())
            assert still == last
            return dict(before_crash=before_crash, query=original, occupied=closed, held_receipt_retained=True,
                        torque_after_restart=rig.registers[17][40], writes_before_crash=last, writes_after_restart=still)

def scope_coverage(binaries):
    joints = ("elbow", "wrist")
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory, ids=(17, 18))) as rig:
        rig.start(joints=joints)
        client = rig.client()
        frames = len(rig.events)
        denied = {"Denied": "scope, mode, binding or time budget exceeds permission"}
        for number, resources in enumerate((["elbow", "elbow"], ["elbow"], ["elbow", "unknown"]), 1):
            request = acquire(number)
            request["Acquire"]["resources"] = resources
            assert rig.call(client, request) == rig.call(client, query("Acquire", number)) == denied
        assert len(rig.events) == frames

        request = acquire(4)
        request["Acquire"]["resources"] = list(reversed(joints))
        original = rig.call(client, request)["Granted"]
        struct.pack_into("<H", rig.registers[17], 58, 50)
        close = rig.call(client, release(1, "Application", 4))
        assert close["Closed"]["handed_back"] is False
        writes = rig.writes()
        struct.pack_into("<H", rig.registers[17], 58, 0)
        rig.crash()

        rig.start(joints=joints)
        client = rig.client()
        restored = rig.call(client, query("Acquire", 4))
        assert restored["Closed"]["handed_back"] is True
        assert restored["Closed"]["device_generation"] == original["device_generation"]
        assert rig.call(client, request) == restored
        assert rig.call(client, query("Release", 1)) == close
        ordered = acquire(5)
        ordered["Acquire"]["resources"] = list(joints)
        assert "Granted" in rig.call(client, ordered)
        assert rig.writes() == writes
        return dict(denied_resources=3, reversed_grant=original, restored=restored,
                    original_release=close, ordered_granted=True, writes=writes)


def pending_release_history(binaries):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        ledger = rig.directory / "control.sqlite"
        rig.start()
        old = release(1, "Application", 9)
        assert rig.call(rig.client(), old) == "NotFound"
        rig.crash()

        insert = "INSERT INTO operations(source,kind,number,request,outcome) VALUES(?,'release',?,?,?)"
        pending = b'"Pending"'
        with contextlib.closing(sqlite3.connect(ledger)) as db, db:
            source, = db.execute("SELECT source FROM operations WHERE kind='release'").fetchone()
            db.execute("DROP INDEX IF EXISTS pending_release_by_source")
            db.executemany(insert, ((source, str(n), json.dumps(release(n, "Application", 9)).encode(),
                                     b'"NotFound"') for n in range(100, 4196)))
        rig.start()
        client = rig.client()
        app = 2**64 - 1
        grant = rig.call(client, acquire(app))["Granted"]["grant"]
        assert rig.call(client, submit(1, grant, "HoldAndEnable"))["Submitted"]["axes"][0]["adoption"] == "Adopted"
        requests = (release(2, "Grant", grant), release(3, "Application", app),
                    release(4, "Application", app - 1), release(5, "Grant", grant))
        with contextlib.closing(sqlite3.connect(ledger)) as db, db:
            index, = db.execute("SELECT sql FROM sqlite_schema WHERE name='pending_release_by_source'").fetchone()
            assert db.execute("PRAGMA user_version").fetchone() == (1,)
            predicate = index.split(" WHERE ", 1)[1]
            plan = db.execute(
                "EXPLAIN QUERY PLAN SELECT id,request FROM operations INDEXED BY pending_release_by_source"
                f" WHERE source=? AND {predicate} ORDER BY number", (source,)
            ).fetchall()
            assert len(plan) == 1 and "USING INDEX pending_release_by_source" in plan[0][3], plan
            for i, request in enumerate(requests):
                db.execute(insert, (source if i < 3 else source + "-other", str(i + 2),
                                    json.dumps(request, separators=(",", ":")).encode(), pending))
        assert rig.call(client, query("Release", 2)) == rig.call(client, query("Release", 3)) == "Pending"
        stop = rig.call(client, release(6, "Grant", grant))
        assert stop["Closed"]["handed_back"] is True
        writes = rig.writes()
        assert writes == [(42, 2048), (40, 1), (40, 0)]
        rig.crash()
        rig.start()
        client = rig.client()
        for number in (2, 3, 6):
            assert rig.call(client, query("Release", number)) == stop
        assert rig.call(client, requests[0]) == rig.call(client, requests[1]) == stop
        assert rig.call(client, query("Acquire", app)) == stop
        assert rig.call(client, query("Release", 1)) == rig.call(client, query("Release", 4195)) == "NotFound"
        assert rig.call(client, query("Release", 4)) == "Pending"
        assert rig.call(client, query("Release", 5)) == "NotFound"
        with contextlib.closing(sqlite3.connect(ledger)) as db:
            assert db.execute("SELECT number FROM operations WHERE kind='release' AND outcome=? ORDER BY number",
                              (pending,)).fetchall() == [("4",), ("5",)]
        assert rig.call(client, acquire(10))["Granted"]["grant"] != grant
        assert rig.writes() == writes
        return dict(query_plan=plan, archived=4097, settled=[2, 3, 6], unrelated_pending=[4, 5],
                    original=stop, writes=writes)


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    print("scope-coverage", json.dumps(scope_coverage(binaries)), flush=True)
    print("pending-release-history", json.dumps(pending_release_history(binaries)), flush=True)
    for name in ["blocked", "handoff", "restart-stopped", "restart-moving", "restart-changed-binding",
                 "unproven-stop", "before-register", "registered", "after-write"]:
        result = run(binaries, name)
        print(name, json.dumps(result), flush=True)
        if name == "blocked":
            assert result["fenced_by_bound"]
            assert result["old_request"] == result["old_grant"] == result["old_application"]
        elif name == "before-register":
            assert result["query"] == "NotFound"
        elif name == "registered":
            assert "Denied" in result["query"]
        elif name == "after-write":
            axis, = result["query"]["Submitted"]["axes"]
            assert (axis["axis"],axis["transmission"],axis["adoption"],axis["observed"]) == (17,"PartialOrUnknown","Unknown",None)
            assert result["occupied"]["Closed"]["device_generation"] == result["query"]["Submitted"]["transaction"]["generation"]
