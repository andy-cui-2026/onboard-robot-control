#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Use the packaged observation operator and the normal control SDK together."""

from contextlib import closing
import json
from pathlib import Path
import os
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory

from observation_stream import IncompleteObservations, Observations, connect
from rig import Rig, acquire, query, release, submit


def exercise(rig, operator):
    rig.start(observations="serve-observations")
    endpoint = rig.directory / "observations.sock"
    with connect(operator, endpoint) as watch:
        try:
            observations = Observations(watch)
            owner = rig.client()
            grant = rig.call(owner, acquire(1))["Granted"]["grant"]
            held = rig.call(owner, submit(1, grant, "HoldAndEnable"))
            observations.feedback(held)
            observations.receipt("Submit", 1, held)
            assert held == rig.call(owner, query("Submit", 1))

            watch.send_signal(signal.SIGSTOP)
            try:
                target = rig.call(owner, submit(2, grant, {"Positions": [{"joint": "elbow", "rad": 0.125}]}))
                close = rig.call(owner, release(2**64 - 1, "Grant", grant))
            finally:
                watch.send_signal(signal.SIGCONT)
            assert close["Closed"]["handed_back"] is True
            assert target == rig.call(owner, query("Submit", 2))
            assert close == rig.call(owner, query("Release", 2**64 - 1))
            assert rig.writes() == [(42, 2048), (40, 1), (42, 2129), (40, 0)]
            observations.feedback(target)
            observations.receipt("Submit", 2, target)
            observations.receipt("Release", 2**64 - 1, close)
            observations.read()
            events = observations.received
            if 0 in events:
                feedback = events[0]
                identifier, joint, reading = feedback["samples"][0]
                assert (identifier, joint) == (17, "elbow")
                measured = reading["Measured"]
                assert measured["position_rad"] == 0.0 and measured["torque_enabled"] is False
                assert feedback["started_at"]["ns"] <= measured["first_observed_at"]["ns"]
                assert measured["last_observed_at"]["ns"] <= feedback["finished_at"]["ns"]
            if 1 in events:
                assert json.loads(events[1]["source"]) == ["fixture-operator", os.getuid(), 1]
            print(json.dumps({"feedback": events.get(0), "submission": events.get(1),
                              "handoff": events.get(4), "coverage": observations.coverage(),
                              "writes": rig.writes()}))
            observations.require_complete()
        finally:
            watch.terminate()


def concurrent_readers(rig, operator):
    rig.start(observations="serve-observations")
    feedback_socket = rig.directory / "observations.sock"
    receipt_socket = rig.directory / "receipts.sock"
    with connect(operator, feedback_socket) as console, connect(operator, receipt_socket) as recorder:
        try:
            console_feed = Observations(console)
            recorder_feed = Observations(recorder)
            third = subprocess.run([operator, "--socket", receipt_socket, "watch"],
                                   capture_output=True, timeout=4)
            assert third.returncode != 0 and not third.stdout, third
            owner = rig.client()
            grant = rig.call(owner, acquire(1))["Granted"]["grant"]
            held = rig.call(owner, submit(1, grant, "HoldAndEnable"))
            console_feed.feedback(held)
            console_feed.receipt("Submit", 1, held)
            console_feed.read()
            recorder_feed.receipt("Submit", 1, held)
            recorder_feed.read()
            console.send_signal(signal.SIGSTOP)
            target = rig.call(owner, submit(2, grant, {"Positions": [{"joint": "elbow", "rad": 0.125}]}))
            recorder_feed.receipt("Submit", 2, target)
            stopped = rig.call(owner, release(3, "Grant", grant))
            assert stopped["Closed"]["handed_back"] is True
            recorder_feed.receipt("Release", 3, stopped)
            recorder_feed.read(0)
            for number in range(4, 192):
                assert rig.call(owner, release(number, "Grant", grant)) == stopped
                recorder_feed.receipt("Release", number, stopped)
                recorder_feed.read(0)
            recorder_feed.read()
            assert rig.call(owner, query("Submit", 1)) == held
            assert rig.call(owner, query("Submit", 2)) == target
            assert rig.call(owner, query("Release", 3)) == stopped
            assert rig.writes() == [(42, 2048), (40, 1), (42, 2129), (40, 0)]
            with connect(operator, receipt_socket) as replacement:
                try:
                    resumed = Observations(replacement)
                    for number in range(192, 195):
                        assert rig.call(owner, release(number, "Grant", grant)) == stopped
                        recorder_feed.receipt("Release", number, stopped)
                        resumed.receipt("Release", number, stopped)
                    recorder_feed.read()
                    resumed.read()
                finally:
                    replacement.terminate()
            print(json.dumps({"independent_receipts": len(recorder_feed.received),
                              "console_coverage": console_feed.coverage(),
                              "recorder_coverage": recorder_feed.coverage(),
                              "replacement_coverage": resumed.coverage(),
                              "stalled_reader_replaced": True, "original_release": stopped,
                              "writes": rig.writes()}))
            recorder_feed.require_complete()
            console_feed.require_complete()
            resumed.require_complete()
        finally:
            console.send_signal(signal.SIGCONT)
            console.terminate()
            recorder.terminate()


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    operator = Path(sys.argv[2]).resolve()
    for case in (exercise, concurrent_readers):
        for attempt in range(3):
            try:
                with TemporaryDirectory() as directory, closing(Rig(binaries, directory)) as rig:
                    case(rig, operator)
            except IncompleteObservations:
                if attempt == 2:
                    raise
            else:
                break
    with TemporaryDirectory() as directory, closing(Rig(binaries, directory)) as rig:
        rig.start(observations="serve-observations-denied")
        rejected = subprocess.run([operator, "--socket", rig.directory / "observations.sock", "watch"],
                                  capture_output=True, timeout=4)
        assert rejected.returncode != 0 and not rejected.stdout, rejected
        assert not rig.writes()
