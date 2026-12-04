#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise public submissions at write-ahead log boundaries."""

import contextlib
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import tempfile
import time

from rig import Rig, acquire, await_file, await_result, deadline, query, reference, release, submit


def wait_for(predicate):
    end = time.monotonic() + 1.5
    while not predicate():
        assert time.monotonic() < end, "reference WAL witness did not arrive"
        time.sleep(0.002)


def run(binaries, phase):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        arm = Path(directory) / "armed"
        disconnect = phase.startswith("hold-disconnect")
        env = dict(os.environ, LD_PRELOAD=sys.argv[2], REFERENCE_WAL_ARM=str(arm),
                   REFERENCE_WAL_PHASE="hold-disconnect" if disconnect else phase)
        log = Path(directory) / "wal.log"
        mode = "walk" if phase == "hold-withdrawn" else "tracking"
        with log.open("wb") as errors:
            rig.start(mode, env=env, stderr=errors)
        client = rig.client()
        granted = rig.call(client, acquire(10, mode))["Granted"]
        grant = granted["grant"]
        marker = f"REFERENCE_WAL_PAUSED {phase}"
        if disconnect:
            reader = rig.client()
            request = submit(1, grant, "HoldAndEnable")
            request["Submit"]["until"] = deadline(.49)
            arm.touch()
            rig.send(client, request)
            wait_for(lambda: "FLEET_PRELOAD_PAUSED" in log.read_text())
            assert rig.writes() == []
            blocked_writer = phase != "hold-disconnect"
            late_feedback = phase == "hold-disconnect-late-feedback"
            stopped_reads = []

            def observe(frame, writes):
                # Protection only reads torque. A later read of any other
                # register belongs to the independent stop check.
                if frame[4] not in (0x02, 0x82) or frame[5] == 40 or (40, 0) not in rig.writes():
                    return False
                stopped_reads.append(time.monotonic_ns())
                return late_feedback

            with contextlib.closing(sqlite3.connect(rig.directory / "control.sqlite")) as db:
                if blocked_writer:
                    db.execute("BEGIN IMMEDIATE")
                    rig.trigger = observe
                client.kill()
                disconnected = time.monotonic_ns()
                client.communicate(timeout=1)
                if blocked_writer:
                    try:
                        wait_for(lambda: stopped_reads)
                    except AssertionError as error:
                        raise AssertionError(rig.events) from error
                    # Keep the writer until the fixture's one-second protection
                    # budget has elapsed. The stop read must start while it is held.
                    duration = 1_100_000_000
                    time.sleep(max(0, (disconnected + duration - time.monotonic_ns()) / 1e9))
                    assert 0 < stopped_reads[0] - disconnected < 1_000_000_000, stopped_reads
                    assert "Granted" in rig.call(reader, query("Acquire", 10))
                    rig.done.set()
                    db.commit()
                    writer_released = time.monotonic_ns()
            closed = await_result(rig, reader, query("Acquire", 10), time.monotonic() + 2)["Closed"]
            original = rig.call(reader, query("Submit", 1))
            axis, = original["Submitted"]["axes"]
            generation = granted["device_generation"]
            assert closed["handed_back"] is not late_feedback and closed["device_generation"] == generation, closed
            assert original["Submitted"]["transaction"]["generation"] == generation, original
            assert (axis["transmission"], axis["adoption"]) == ("Sent", "Unknown"), axis
            assert rig.writes() == [(42, 2048), (40, 0)], rig.writes()
            after_protection = len(rig.events)
            assert rig.call(reader, request) == original and len(rig.events) == after_protection
            evidence = {"original": original, "handback": closed, "writes": rig.writes()}
            if blocked_writer:
                evidence.update(peer_closed=disconnected, first_stop_read=stopped_reads[0],
                                writer_released=writer_released)
            print(phase, json.dumps(evidence), flush=True)
            return
        if phase == "hold-withdrawn":
            body_source = rig.directory / "body-source"
            body_published = rig.directory / "body-published"
            request = submit(1, grant, "HoldAndEnable")
            started = time.monotonic()
            arm.touch()
            rig.send(client, request)
            wait_for(lambda: marker in log.read_text())
            body_source.write_text("absent")
            await_file(body_published, "absent")
            denied = rig.receive(client)
            assert denied == {"Denied": "body observation withdrawn before dispatch"}, denied
            before_replay = len(rig.events)
            assert rig.call(client, request) == rig.call(client, query("Submit", 1)) == denied
            assert len(rig.events) == before_replay
            assert rig.writes() == []
            arm.unlink()
            body_source.write_text("fresh")
            await_file(body_published, "fresh")
            retry = submit(2, grant, "HoldAndEnable")
            retry["Submit"]["until"] = request["Submit"]["until"]
            # The retry must arrive before the old prepared batch could expire.
            assert time.monotonic() < started + .45
            held = rig.call(client, retry)["Submitted"]
            assert held["transaction"]["generation"] == granted["device_generation"]
            assert held["axes"][0]["adoption"] == "Adopted", held
            closed = rig.call(client, release(1, "Grant", grant))["Closed"]
            assert closed["handed_back"]
            assert rig.writes() == [(42, 2048), (40, 1), (40, 0)]
            print("hold-withdrawn", json.dumps({"original": denied, "retry": held,
                                                "handback": closed, "writes": rig.writes()}), flush=True)
            return

        hold = rig.call(client, submit(1, grant, "HoldAndEnable"))
        request = reference(11, grant, 1, 1, 0.125)
        if phase == "delay":
            request["Submit"]["until"] = deadline(0.7)
            arm.touch()
            denied = {"Denied": "reference cannot finish before its deadline"}
            assert rig.call(client, request) == denied
            assert marker in log.read_text()
            assert rig.call(client, query("Submit", 11)) == rig.call(client, request) == denied
            assert rig.call(client, query({"Slot": 0}, 11)) == "NotFound"
            assert rig.writes() == [(42, 2048), (40, 1)]
            assert "Scheduled" in rig.call(client, reference(12, grant, 2, 1, 0.25))
            next_slot = await_result(rig, client, query({"Slot": 0}, 12), time.monotonic() + 1)
            assert next_slot["Submitted"]["axes"][0]["adoption"] == "Adopted"
            assert rig.call(client, release(1, "Grant", grant))["Closed"]["handed_back"]
            print("reference-delay", json.dumps({"original": denied, "next_slot": next_slot,
                                                  "writes": rig.writes()}), flush=True)
            return

        arm.touch()
        rig.send(client, request)
        wait_for(lambda: marker in log.read_text())
        if phase == "published":
            wait_for(lambda: (42, 2129) in rig.writes())
        rig.crash()
        wire_before = rig.writes()
        with contextlib.closing(sqlite3.connect(rig.directory / "control.sqlite")) as db:
            encoded, = db.execute("SELECT outcome FROM operations WHERE kind='submit' AND number='11'").fetchone()
            persisted = json.loads(encoded)
            assert db.execute("PRAGMA user_version").fetchone() == (1,)
        rig.start("tracking")
        client = rig.client()
        original = rig.call(client, query("Submit", 11))
        slot = rig.call(client, query({"Slot": 0}, 11))
        assert rig.call(client, request) == original
        assert rig.call(client, query("Submit", 1)) == hold
        assert rig.writes() == wire_before
        if phase == "registered":
            assert persisted == "Pending" and original == {"Denied": "interrupted before dispatch"}
            assert slot == "NotFound"
        else:
            assert original == persisted and "ReferenceUnconfirmed" in original
            result = slot["Submitted"]
            assert result["transaction"] == original["ReferenceUnconfirmed"]["first"]
            assert result["axes"][0]["adoption"] == "Unknown"
        expected = [(42, 2048), (40, 1)] + ([(42, 2129)] if phase == "published" else [])
        assert wire_before == expected, wire_before
        print("reference-crash-" + phase, json.dumps({"persisted": persisted, "original": original,
                                                       "slot": slot, "writes": wire_before}), flush=True)


def reject_draft(binaries):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        db = rig.directory / "control.sqlite"
        wal = db.with_name("control.sqlite-wal")
        # Leave a draft schema in the WAL by ending the writer before SQLite can checkpoint it.
        subprocess.run([sys.executable, "-c", """
import os, sqlite3, sys
db = sqlite3.connect(sys.argv[1])
db.execute('PRAGMA journal_mode=WAL')
db.execute('CREATE TABLE operations (draft TEXT)')
db.execute("INSERT INTO operations VALUES ('retained')")
db.commit()
os._exit(0)
""", db], check=True)
        initial = db.read_bytes(), wal.read_bytes()
        with tempfile.TemporaryFile() as errors:
            try:
                rig.start(stderr=errors)
            except ValueError:
                pass
            assert rig.server.poll() == 1
            errors.seek(0)
            assert b"unsupported control ledger schema" in errors.read()
        assert (db.read_bytes(), wal.read_bytes()) == initial
        assert rig.writes() == []
        print("reference-draft-ledger rejected with database and WAL unchanged", flush=True)


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    for case in ("registered", "intent", "published", "delay", "hold-withdrawn", "hold-disconnect",
                 "hold-disconnect-writer", "hold-disconnect-late-feedback"):
        run(binaries, case)
    reject_draft(binaries)
