#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Read the shared Operator observation stream and check original-number coverage."""

import json
import select
import subprocess
import time


def frame(watch):
    assert select.select([watch.stdout], [], [], 4)[0], "observation frame timed out"
    return json.loads(watch.stdout.readline())


def connect(operator, endpoint):
    return subprocess.Popen([operator, "--socket", endpoint, "watch"],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)


class IncompleteObservations(AssertionError):
    """A fresh attempt may obtain the witnesses missing from this stream."""


class Observations:
    """Match frames to the fixture's original operations, including across loss."""

    def __init__(self, watch):
        self.watch = watch
        start = frame(watch)["Started"]
        assert start["binding"] == "fixture-binding", start
        self.start = self.next_sequence = start["next_sequence"]
        self.expected = []
        self.received = {}
        self.gaps = []

    def feedback(self, outcome):
        self.expected.append(("Feedback", {"transaction": outcome["Submitted"]["transaction"]}))

    def receipt(self, kind, number, outcome):
        self.expected.append(("Receipt", {"operation": {"kind": kind, "number": number},
                                          "outcome": outcome}))

    def read(self, timeout=4):
        end = self.start + len(self.expected)
        cutoff = time.monotonic() + timeout
        while self.next_sequence < end:
            if not select.select([self.watch.stdout], [], [], max(0, cutoff - time.monotonic()))[0]:
                break
            (kind, value), = json.loads(self.watch.stdout.readline()).items()
            sequence = value["sequence"]
            assert self.next_sequence <= sequence < end, (self.next_sequence, end, value)
            offset = sequence - self.start
            expected_kind, fields = self.expected[offset]
            assert kind == expected_kind and all(value[key] == v for key, v in fields.items()), value
            if sequence > self.next_sequence:
                # Only a later observation proves a gap. Silence leaves an unknown tail.
                self.gaps.append([self.next_sequence, sequence])
            self.received[offset] = value
            self.next_sequence = sequence + 1

    def coverage(self):
        return {"gaps": self.gaps.copy(), "unseen_tail": self.start + len(self.expected) - self.next_sequence}

    def require_complete(self):
        if len(self.received) != len(self.expected):
            raise IncompleteObservations(
                f"Observed {len(self.received)} of {len(self.expected)} frames: {self.coverage()}"
            )
