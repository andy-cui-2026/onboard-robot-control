#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Control publication and cutoff ordering in a packaged release consumer."""

import sys
import contextlib
import json
import os
from pathlib import Path
import queue
import re
import select
import subprocess
import tempfile
import threading
import time

from rig import Rig, acquire, await_file, await_result, deadline, query, reference, release, submit, velocity

BREAKPOINT = """
import gdb
class TrackingWait(gdb.Breakpoint):
    def stop(self):
        caller = gdb.newest_frame().older()
        return caller is not None and "policy::Tracking::evaluate" in (caller.name() or "")
TrackingWait("std::thread::functions::park_timeout")
"""

PUBLICATION = """
class PublicationTime(gdb.Breakpoint):
    def stop(self):
        caller = gdb.newest_frame().older()
        return caller is not None and "policy::publish_result" in (caller.name() or "")
PublicationTime("std::time::Instant::now")
"""

REFERENCE = """
import gdb
class PublishingReference(gdb.Breakpoint):
    def stop(self):
        caller = gdb.newest_frame().older()
        return caller is not None and "tracking::Scheduler::publish" in (caller.name() or "")
PublishingReference("onboard_robot_control_core::tracking::Scheduler::placement")
"""


class Debugger:
    def __init__(self, rig, mode="walk"):
        self.process = subprocess.Popen(
            ["gdb", "--nx", "--quiet", "--interpreter=mi3", "--args",
             rig.binaries.resolve() / "test-assembly", "serve", os.ttyname(rig.slave),
             rig.directory, "elbow", mode, "17", "0.5", "1"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )
        self.responses = queue.Queue()
        self.token = 0
        self.reader = threading.Thread(target=self.read)
        self.reader.start()

    def read(self):
        for line in self.process.stdout:
            self.responses.put(line.rstrip())
        self.responses.put(None)

    def receive(self, predicate):
        end = time.monotonic() + 5
        while time.monotonic() < end:
            line = self.responses.get(timeout=max(0, end - time.monotonic()))
            if line is None:
                raise RuntimeError("GDB exited")
            if predicate(line):
                return line
        raise TimeoutError("Missing GDB event")

    def call(self, command):
        self.token += 1
        self.process.stdin.write(f"{self.token}{command}\n")
        self.process.stdin.flush()
        response = self.receive(lambda line: line.startswith(f"{self.token}^"))
        assert not response.startswith(f"{self.token}^error"), response
        return response

    def stopped(self, breakpoint):
        stopped = self.receive(lambda line: line.startswith('*stopped,reason="breakpoint-hit",')
                               and f'bkptno="{breakpoint}"' in line)
        return re.search(r'thread-id="([0-9]+)"', stopped).group(1)

    def start(self, barrier, disabled=""):
        self.call("-gdb-set mi-async on")
        self.call("-gdb-set non-stop on")
        self.call("-gdb-set disable-randomization off")
        self.call(f'-interpreter-exec console "source {barrier}"')
        if disabled:
            self.call(f"-break-disable {disabled}")
        self.call("-exec-run")

    def close(self):
        if self.process.poll() is None:
            self.process.stdin.write("-gdb-exit\n")
            self.process.stdin.flush()
            self.process.wait(timeout=5)
        self.reader.join(timeout=5)


def replay(binaries, early):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        work = Path(directory)
        barrier = work / "barrier.py"
        barrier.write_text(BREAKPOINT)
        with contextlib.closing(Debugger(rig)) as gdb:
            gdb.start(barrier)
            pid = re.search(r'pid="([0-9]+)"', gdb.call("-list-thread-groups")).group(1)
            await_file(rig.socket)
            owner, observer = rig.client(), rig.client()
            grant = rig.call(owner, acquire(41, "walk"))["Granted"]["grant"]
            held = rig.call(owner, submit(1, grant, "HoldAndEnable"))
            assert held["Submitted"]["axes"][0]["adoption"] == "Adopted"
            hold = work / "hold-policy"
            hold.touch()
            start = time.monotonic()
            reference = velocity(4, grant)
            scheduled = rig.call(owner, reference)
            first = scheduled["Scheduled"]["first"]
            tracking = gdb.stopped(1)
            await_file(work / "walk-policy-entered")
            if early:
                hold.unlink()
            # The fixture has no futex wait inside the policy callback. While
            # hold-policy exists it sleeps until the actual policy cutoff.
            worker, = [task for task in Path(f"/proc/{pid}/task").iterdir()
                       if (task / "comm").read_text().strip() == "control-policy"]
            while True:
                posted_by = time.monotonic() - start
                assert posted_by < (0.150 if early else 0.243), posted_by
                if "futex" in (worker / "wchan").read_text():
                    break
                time.sleep(0.001)
            # Walk's approximately 225 ms cutoff leaves 220 ms for submission.
            # Resume after the cutoff with the backend's verification budget intact.
            time.sleep(max(0, start + 0.234 - time.monotonic()))
            before = [(42, 2048), (40, 1)]
            assert rig.writes() == before, rig.writes()
            gdb.call("-break-disable 1")
            resumed = time.monotonic() - start
            assert 0.232 <= resumed < 0.248, resumed
            gdb.call(f"-exec-continue --thread {tracking}")
            slot = await_result(rig, observer, query({"Slot": 0}, 4), time.monotonic() + 2)
            if early:
                assert "Submitted" in slot, slot
                assert slot["Submitted"]["transaction"] == first
                assert slot["Submitted"]["axes"][0]["adoption"] == "Adopted", slot
                before.append((42, 2129))
            else:
                assert slot == {"Denied": "no qualified policy candidate at the cutoff"}, slot
            close = await_result(rig, observer, query("Acquire", 41), time.monotonic() + 2)
            assert close["Closed"]["handed_back"], close
            assert rig.call(owner, reference) == scheduled
            assert rig.writes() == before + [(40, 0)], rig.writes()
            print(json.dumps({"before_cutoff": early, "posted_by_ms": 1000 * posted_by,
                              "resumed_ms": 1000 * resumed, "slot": slot,
                              "handoff": close, "writes": rig.writes()}), flush=True)


def competing_publication(binaries):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        work = Path(directory)
        barrier = work / "barrier.py"
        barrier.write_text(BREAKPOINT + PUBLICATION)
        with contextlib.closing(Debugger(rig, "fragment-replay")) as gdb:
            gdb.start(barrier, "1 2")
            pid = re.search(r'pid="([0-9]+)"', gdb.call("-list-thread-groups")).group(1)
            await_file(rig.socket)
            owner, observer = rig.client(), rig.client()
            grant = rig.call(owner, acquire(41, "fragment-replay"))["Granted"]["grant"]
            held = rig.call(owner, submit(1, grant, "HoldAndEnable"))
            assert held["Submitted"]["axes"][0]["adoption"] == "Adopted"
            request = reference(4, grant, 1, 5, 0.1)
            request["Submit"]["until"] = deadline(4)
            start = time.monotonic()
            scheduled = rig.call(owner, request)
            first = scheduled["Scheduled"]["first"]
            stop = start + 3.5

            def slot(offset):
                row = await_result(rig, observer, query({"Slot": offset}, 4), stop)["Submitted"]
                assert row["transaction"] == {**first, "request": first["request"] + offset}, row
                return row["axes"][0]["adoption"]

            await_file(work / "started-0")
            await_file(work / "started-1")
            assert [slot(0), slot(1)] == ["AlreadySatisfied", "AlreadySatisfied"]
            gdb.call("-break-enable 1 2")
            tracking = gdb.stopped(1)
            gdb.call("-break-disable 1")
            (work / "allow-0").touch()
            a = gdb.stopped(2)
            info = gdb.call(f"-thread-info {a}")
            lwp = re.search(r'LWP ([0-9]+)', info).group(1)
            gdb.call(f"-exec-continue --thread {a}")
            while True:
                a_accepted_by = time.monotonic() - start
                assert a_accepted_by < 1.18, a_accepted_by
                if "futex" in Path(f"/proc/{pid}/task/{lwp}/wchan").read_text():
                    break
                time.sleep(0.001)

            (work / "allow-1").touch()
            b = gdb.stopped(2)
            assert a != b
            b_paused = time.monotonic() - start
            assert b_paused < 1.22, b_paused
            gdb.call("-break-disable 2")
            # The third slot's cutoff is about 1.225 s after publication.
            # A is already accepted; B is suspended inside its publication.
            time.sleep(max(0, start + 1.236 - time.monotonic()))
            resumed = time.monotonic() - start
            gdb.call(f"-exec-continue --thread {tracking}")
            third = slot(2)
            third_writes = rig.writes()
            gdb.call(f"-exec-continue --thread {b}")
            fourth = slot(3)
            closed = rig.call(owner, release(2, "Grant", grant))["Closed"]
            assert closed["handed_back"], closed
            assert rig.call(owner, request) == scheduled
            print(json.dumps({"a_accepted_by_ms": 1000 * a_accepted_by,
                              "b_paused_ms": 1000 * b_paused, "resumed_ms": 1000 * resumed,
                              "third_adoption": third, "fourth_adoption": fourth,
                              "third_writes": third_writes, "handoff": closed,
                              "writes": rig.writes()}), flush=True)
            assert third == fourth == "Adopted"
            assert third_writes == [(42, 2048), (40, 1), (42, 2139)]
            assert rig.writes() == third_writes + [(42, 2276), (40, 0)]


def release_during_publication(binaries):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        barrier = Path(directory) / "barrier.py"
        barrier.write_text(REFERENCE)
        with contextlib.closing(Debugger(rig, "tracking")) as gdb:
            gdb.start(barrier)
            await_file(rig.socket)
            owner, observer = rig.client(), rig.client()
            grant = rig.call(owner, acquire(41, "tracking"))["Granted"]["grant"]
            held = rig.call(owner, submit(1, grant, "HoldAndEnable"))
            assert held["Submitted"]["axes"][0]["adoption"] == "Adopted"
            request = reference(4, grant, 1, 1, 0.125)
            rig.send(owner, request)
            publisher = gdb.stopped(1)
            intent = rig.call(observer, query("Submit", 4))["ReferenceUnconfirmed"]
            assert intent["grant"] == grant and intent["slots"] == 1
            start = time.monotonic()
            rig.send(observer, release(2, "Grant", grant))
            # Keep the grid locked through the fixture's protection budget.
            ready = bool(select.select([observer.stdout], [], [], 1.20)[0])
            elapsed = time.monotonic() - start
            paused_writes = rig.writes()
            closed = rig.receive(observer) if ready else None
            gdb.call(f"-exec-continue --thread {publisher}")
            if closed is None:
                closed = rig.receive(observer)
            response = rig.receive(owner)
            print(json.dumps({"while_publisher_paused_ms": 1000 * elapsed,
                              "release_before_resume": ready,
                              "paused_writes": paused_writes, "intent": intent,
                              "reference": response, "handoff": closed,
                              "writes": rig.writes()}), flush=True)
            assert paused_writes == [(42, 2048), (40, 1), (40, 0)], paused_writes
            assert ready and elapsed < 1.0, elapsed
            assert closed["Closed"]["handed_back"], closed
            assert response == {"Denied": "activation closed before scheduling"}, response
            assert rig.call(observer, query("Release", 2)) == closed
            assert rig.call(owner, request) == response
            assert rig.call(observer, query("Submit", 4)) == response
            assert rig.call(observer, query({"Slot": 0}, 4)) == "NotFound"
            assert rig.call(observer, query("Acquire", 41)) == closed
            assert rig.writes() == paused_writes


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    replay(binaries, True)
    replay(binaries, False)
    competing_publication(binaries)
    release_during_publication(binaries)
