#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Drive a Walk reference and qualified body feedback through packaged interfaces."""

import sys
import contextlib
import json
import signal
import tempfile
import time
from pathlib import Path

from rig import Rig, acquire, await_file, await_result, deadline, query, reference, release, submit, velocity


def plan_request(number, grant):
    segments = [
        {"slots": 2, "velocity": {"forward_m_per_s": forward, "lateral_m_per_s": 0.0,
                                  "yaw_rad_per_s": 0.0}}
        for forward in (0.13, 0.0)
    ]
    return submit(number, grant, {"WalkPlan": {"sequence": number, "segments": segments}})


def retained_capacity(binaries):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        rig.start("walk")
        client = rig.client()
        first = rig.call(client, acquire(31, "walk"))["Granted"]["grant"]
        assert "Submitted" in rig.call(client, submit(1, first, "HoldAndEnable"))
        assert "Scheduled" in rig.call(client, velocity(2, first))
        assert "Submitted" in await_result(rig, client, query({"Slot": 0}, 2), time.monotonic() + 2)
        assert rig.call(client, release(1, "Grant", first))["Closed"]["handed_back"]
        reply = rig.call(client, acquire(32, "walk"))
        assert "Granted" in reply, reply
        second = reply["Granted"]["grant"]
        assert "Submitted" in rig.call(client, submit(3, second, "HoldAndEnable"))
        before = rig.writes()
        original = plan_request(4, second)
        denied = rig.call(client, original)
        assert "capacity" in denied["Denied"], denied
        assert rig.call(client, original) == rig.call(client, query("Submit", 4)) == denied
        assert rig.call(client, query({"Slot": 0}, 4)) == "NotFound"
        assert rig.writes() == before
        closed = rig.call(client, release(2, "Grant", second))
        assert closed["Closed"]["handed_back"]
        assert rig.writes() == before + [(40, 0)]
        print("plan capacity", json.dumps({"before": before, "original": denied,
                                            "closed": closed, "writes": rig.writes()}), flush=True)


def walk_plan(binaries, case):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        claim = rig.directory / "execution.json"
        claim.write_text(json.dumps({"run_binding": "fixture-binding", "execution": "walk-plan", "step": "0",
                                     "target_revision": 1, "modes": ["walk"], "until": deadline(30)}))
        action = "serve-skill"
        rig.start("walk", observations=action)
        client = rig.client(claim)
        grant = rig.call(client, acquire(41, "walk"))["Granted"]
        grant_id = grant["grant"]
        assert "Submitted" in rig.call(client, submit(1, grant_id, "HoldAndEnable"))
        limit = plan_request(2, grant_id)
        limit["Submit"]["until"] = deadline(1.975)
        assert rig.call(client, limit) == {"Denied": "reference cannot finish before its deadline"}
        writes_at = []

        def stamp_writes(_, writes):
            writes_at.extend((w["register"], w["value"], time.monotonic_ns()) for w in writes)
            return any(w["register"] == 40 and w["value"] == 0 for w in writes)

        rig.trigger = stamp_writes
        request = plan_request(3, grant_id)
        def waiting(condition):
            return {"Wait": {"operation": {"kind": "Submit", "number": 3},
                             "condition": condition, "until": request["Submit"]["until"]}}

        first_grid = rig.client(claim)
        completion = rig.client(claim)
        rig.send(first_grid, waiting("Receipt"))
        rig.send(completion, waiting("WalkFinished"))
        grid = rig.call(client, request)["WalkPlanScheduled"]
        assert rig.receive(first_grid) == {"WalkPlanScheduled": grid}
        assert (grid["grant"], grid["slots"], grid["period_ns"]) == (grant_id, 4, 500_000_000)
        start = grid["started_at"]["ns"]
        grid_end = start + grid["slots"] * grid["period_ns"]
        original = await_result(rig, client, query({"Slot": 0}, 3), time.monotonic() + 2)
        assert original["Submitted"]["transaction"] == grid["first"]
        if case == "complete":
            writes_before = rig.writes()
            assert "Denied" in rig.call(client, submit(5, grant_id, "HoldAndEnable"))
            assert "Denied" in rig.call(client, velocity(6, grant_id))
            positions = {"Positions": [{"joint": "elbow", "rad": 0.0}]}
            assert "Denied" in rig.call(client, submit(7, grant_id, positions))
            assert rig.writes() == writes_before
        if case == "interrupted-after-adoption":
            last = await_result(rig, client, query({"Slot": 3}, 3), time.monotonic() + 2)
            assert last["Submitted"]["transaction"]["request"] == grid["first"]["request"] + 3
            assert rig.call(client, query("Submit", 3)) == {"WalkPlanScheduled": grid}
            assert time.monotonic_ns() < grid_end
            assert not any(reg == 40 for reg, _, _ in writes_at)
            rig.crash()
            rig.start("walk", observations=action)
            restarted = rig.client(claim)
            unknown = {"WalkPlanUnconfirmed": grid}
            assert rig.call(restarted, query("Submit", 3)) == rig.call(restarted, request) == unknown
            assert rig.call(rig.client(claim), waiting("Receipt")) == unknown
            assert rig.call(rig.client(claim), waiting("WalkFinished")) == unknown
            assert rig.call(restarted, query({"Slot": 3}, 3)) == last
            assert [value for reg, value in rig.writes() if reg == 42] == [2048, 2129, 2170, 2148, 2137]
            print("plan", case, json.dumps({"original": unknown, "wait_receipt": True,
                                            "wait_finished": True, "last_slot": last,
                                            "writes": writes_at}), flush=True)
            return
        if case in ("cancel", "miss", "protected"):
            cutoff = start + grid["period_ns"]
            assert time.monotonic_ns() < cutoff, "first-slot witness arrived after the second slot"
        if case == "cancel":
            releasing = rig.client(claim)
            rig.send(releasing, release(4, "Grant", grant_id))
        if case == "protected":
            (rig.directory / "body-source").write_text("absent")
            await_file(rig.directory / "body-published", "absent")
        if case == "miss":
            rig.server.send_signal(signal.SIGSTOP)
            try:
                time.sleep(max(0, (cutoff + 465_000_000 - time.monotonic_ns()) / 1e9))
            finally:
                rig.server.send_signal(signal.SIGCONT)

        try:
            outcome = rig.receive(completion)
            assert rig.reached.wait(0.3), "protection did not send torque off"
            before_handback = rig.call(client, query("Acquire", 41))
            assert before_handback == "Pending" or "Granted" in before_handback, before_handback
            assert rig.call(client, query("Submit", 3)) == outcome
        finally:
            rig.done.set()
        if case == "cancel":
            assert rig.receive(releasing)["Closed"]["handed_back"]
        finished = outcome["WalkPlanFinished"]
        assert finished["grid"] == grid and finished["ended_at"]["boot"] == grid["started_at"]["boot"]
        reason = {"complete": "Completed", "cancel": "Cancelled",
                  "miss": "MissingSlot", "protected": "Protected"}[case]
        adopted = grid["slots"] if case == "complete" else 1
        assert (finished["reason"], finished["adopted_slots"]) == (reason, adopted), finished
        slots = [rig.call(client, query({"Slot": i}, 3)) for i in range(grid["slots"])]
        assert all("Submitted" in slot for slot in slots[:adopted])
        assert all("Denied" in slot for slot in slots[adopted:])
        if case == "protected":
            assert slots[1] == {"Denied": "body observation unavailable"}, slots
        closed = await_result(rig, client, query("Acquire", 41), time.monotonic() + 2)
        assert closed["Closed"]["handed_back"], closed
        assert writes_at[-1][:2] == (40, 0)
        goals = [w for w in writes_at if w[0] == 42]
        assert len(goals) == adopted, writes_at
        if case == "complete":
            assert [raw for _, raw, _ in goals] == [2129, 2170, 2148, 2137], goals
            assert goals[-1][2] < grid_end <= finished["ended_at"]["ns"]
            assert writes_at[-1][2] >= grid_end
        elif case == "cancel":
            assert finished["ended_at"]["ns"] < cutoff
        else:
            assert finished["ended_at"]["ns"] < grid_end
        assert rig.call(client, request) == outcome
        rig.crash()
        rig.start("walk", observations=action)
        restarted = rig.client(claim)
        assert rig.call(restarted, request) == rig.call(restarted, query("Submit", 3)) == outcome
        assert rig.call(restarted, query("Acquire", 41)) == closed
        assert [rig.call(restarted, query({"Slot": i}, 3)) for i in range(grid["slots"])] == slots
        if case == "cancel":
            assert rig.call(restarted, query("Release", 4)) == closed
        assert rig.writes() == [(42, 2048), (40, 1)] + [(reg, raw) for reg, raw, _ in writes_at]
        print("plan", case, json.dumps({"original": finished, "slots": slots,
                                        "closed": closed, "before_handback": before_handback,
                                        "writes": writes_at}), flush=True)


def run(binaries, case):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        work = Path(directory)
        command, acknowledgment = work / "body-source", work / "body-published"
        if case == "no-admission-body":
            command.write_text("absent")
        elif case == "skew":
            command.write_text("skew")
        rig.start("walk")
        client = rig.client()
        offered = acquire(41, "walk")
        granted = rig.call(client, offered)
        if case in ("no-admission-body", "skew"):
            reason = "body observation unavailable" if case == "no-admission-body" else "body and joint observations are not coherent"
            assert granted == {"Denied": reason}
            assert rig.call(client, offered) == granted == rig.call(client, query("Acquire", 41))
            assert rig.writes() == []
            print(case, json.dumps({"admission": granted, "writes": rig.writes()}), flush=True)
            return
        grant = granted["Granted"]["grant"]
        if case != "disabled":
            hold = rig.call(client, submit(1, grant, "HoldAndEnable"))["Submitted"]
            assert hold["axes"][0]["adoption"] == "Adopted"

        if case == "normal":
            wrong = rig.call(client, reference(2, grant, 1, 1, 0.125))
            assert wrong == {"Denied": "reference does not match the active policy"}
            high = velocity(3, grant, forward=0.4001)
            rejected = rig.call(client, high)
            assert rejected == {"Denied": "walk velocity outside binding"}
            assert rig.call(client, high) == rejected == rig.call(client, query("Submit", 3))
        elif case in ("short", "invalid"):
            command.write_text(case)
            await_file(acknowledgment, case)
        elif case in ("withdraw", "release"):
            waiting = work / "hold-policy"
            waiting.touch()

        observer = rig.client() if case == "release" else client
        count = 2 if case == "normal" else 1
        request = velocity(4, grant, slots=count)
        opened = rig.call(client, request)
        assert opened["Scheduled"]["slots"] == count
        if case == "withdraw":
            await_file(work / "walk-policy-entered")
            command.write_text("absent")
            await_file(acknowledgment, "absent")
            command.write_text("fresh")
            await_file(acknowledgment, "fresh")
            waiting.unlink()
        if case == "release":
            await_file(work / "walk-policy-entered")
            revoked = rig.call(observer, release(5, "Grant", grant))
            assert revoked["Closed"]["handed_back"]
            assert rig.call(observer, query("Release", 5)) == revoked

        rows = []
        first = opened["Scheduled"]["first"]
        for i in range(count):
            result = await_result(rig, observer, query({"Slot": i}, 4), time.monotonic() + 2)
            rows.append(result)
            if case == "normal":
                assert result["Submitted"]["transaction"] == dict(first, request=first["request"] + i)
                assert result["Submitted"]["axes"][0]["adoption"] == "Adopted"
            else:
                reason = {"short": "body observation expires before adoption",
                          "invalid": "body observation unavailable",
                          "withdraw": "body observation withdrawn before dispatch",
                          "release": "activation closed before policy selection",
                          "disabled": "walk requires enabled joints"}[case]
                assert result == {"Denied": reason}, result
        closed = await_result(rig, client, query("Acquire", 41), time.monotonic() + 2)
        assert closed["Closed"]["handed_back"]
        assert rig.call(client, request) == opened == rig.call(client, query("Submit", 4))
        expected = [] if case == "disabled" else [(42, 2048), (40, 1)]
        if case == "normal":
            expected += [(42, 2129), (42, 2170)]
        assert rig.writes() == expected + [(40, 0)], rig.writes()
        print(case, json.dumps({"scheduled": opened, "slots": rows,
                                "closed": closed, "writes": rig.writes()}), flush=True)


def latest_velocity(binaries, case):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(Rig(binaries, directory)) as rig:
        rig.start("walk")
        owner, observer = rig.client(), rig.client()
        acquired = rig.call(owner, acquire(51, "walk"))["Granted"]
        grant = acquired["grant"]
        hold = rig.call(owner, submit(1, grant, "HoldAndEnable"))
        assert hold["Submitted"]["axes"][0]["adoption"] == "Adopted"
        older = velocity(2, grant, slots=3)
        before_publish = time.monotonic_ns()
        original = rig.call(owner, older)
        after_publish = time.monotonic_ns()
        first = await_result(rig, observer, query({"Slot": 0}, 2), time.monotonic() + 2)
        assert first["Submitted"]["transaction"] == original["Scheduled"]["first"]
        assert first["Submitted"]["axes"][0]["adoption"] == "Adopted"

        # The fixture has a 500 ms period and a 450 ms slot budget. Bracket
        # the first grid instant with the original Submit call. The new
        # deadline covers its second tick and expires before the third tick.
        latest_new_cutoff = after_publish + 950_000_000
        earliest_old_resume = before_publish + 1_000_000_000
        assert latest_new_cutoff < earliest_old_resume
        newer = velocity(3, grant, forward=-0.13)
        newer["Submit"]["until"]["ns"] = (latest_new_cutoff + earliest_old_resume) // 2
        replacement = rig.call(owner, newer)
        second = await_result(rig, observer, query({"Slot": 0}, 3), time.monotonic() + 2)
        assert second["Submitted"]["transaction"] == replacement["Scheduled"]["first"]
        assert second["Submitted"]["axes"][0]["adoption"] == "Adopted"
        assert time.monotonic_ns() < newer["Submit"]["until"]["ns"]

        delayed = velocity(4, grant)
        older_sequence = older["Submit"]["command"]["Walk"]["sequence"]
        delayed["Submit"]["command"]["Walk"]["sequence"] = older_sequence
        denied = rig.call(owner, delayed)
        assert denied == {"Denied": "reference sequence is out of order"}
        assert rig.call(owner, older) == original
        assert rig.call(owner, newer) == replacement
        assert rig.writes() == [(42, 2048), (40, 1), (42, 2129), (42, 2085)]
        if case == "disconnect":
            owner.stdin.close()
            owner.stdin = None
            assert owner.wait(timeout=2) == 0
        closed = await_result(rig, observer, query("Acquire", 51), time.monotonic() + 2)
        assert closed["Closed"]["handed_back"]
        assert closed["Closed"]["device_generation"] == acquired["device_generation"]
        slots = [await_result(rig, observer, query({"Slot": i}, 2), time.monotonic() + 2)
                 for i in (1, 2)]
        writes = rig.writes()
        print("latest velocity", case, json.dumps({"older": original, "newer": replacement,
                                                   "older_first": first, "newer_slot": second,
                                                   "old_tail": slots, "closed": closed,
                                                   "newer_until_ns": newer["Submit"]["until"]["ns"],
                                                   "earliest_old_resume_ns": earliest_old_resume,
                                                   "delayed": denied, "writes": writes}), flush=True)
        assert slots == [{"Denied": "reference did not win this slot or activation closed"}] * 2
        assert writes == [(42, 2048), (40, 1), (42, 2129), (42, 2085), (40, 0)]
        if case == "expire":
            assert time.monotonic_ns() >= earliest_old_resume

        rig.crash()
        rig.start("walk")
        reader = rig.client()
        assert rig.call(reader, query("Acquire", 51)) == closed
        for command, response in ((older, original), (newer, replacement), (delayed, denied)):
            assert rig.call(reader, query("Submit", command["Submit"]["number"])) == response
            assert rig.call(reader, command) == response
        assert rig.call(reader, query({"Slot": 0}, 3)) == second
        assert [rig.call(reader, query({"Slot": i}, 2)) for i in (0, 1, 2)] == [first, *slots]
        assert rig.writes() == writes
        print("latest velocity restart", case,
              json.dumps({"same_original_receipts": True, "new_device_writes": 0}), flush=True)


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    for scenario in ("normal", "no-admission-body", "skew", "short", "invalid", "withdraw", "release", "disabled"):
        run(binaries, scenario)
    for scenario in ("expire", "disconnect"):
        latest_velocity(binaries, scenario)
    for scenario in ("complete", "cancel", "miss", "protected", "interrupted-after-adoption"):
        walk_plan(binaries, scenario)
    retained_capacity(binaries)
