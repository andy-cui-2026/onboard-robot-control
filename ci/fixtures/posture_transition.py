#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise the mode-bound transition through the packaged Fleet and SDK."""

from contextlib import ExitStack, closing
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import time

from hd1910_device import GOAL, POSITION, TORQUE
from managed_fleet import AXES, ManagedRig, query_mode, span
from rig import Rig, acquire, await_file, await_result, deadline, query, release, submit, velocity
from walk_model import fixture_policy, fixture_walk_setup


class GroupedReplies:
    def write_replies(self, replies):
        if replies:
            os.write(self.master, b"".join(replies))


class TransitionBus(GroupedReplies, Rig):
    pass


class TransitionRig(GroupedReplies, ManagedRig):
    @property
    def socket(self):
        return Path(self.settings["sockets"]["skill"])


def drive(binaries, runtime, records, mode, run_to_end):
    record = records[mode]
    model = Path(record["model"])
    manifest = Path(record["manifest"])
    options = record["posture"]
    bank = json.loads(Path(options["reference"]).read_text())
    actor = json.loads(manifest.read_text())
    reverse = mode == "quadrupedal_to_bipedal"
    pose = bank["poses"][int(reverse)]
    joints = actor["action_joints"]
    with ExitStack() as stack:
        directory = stack.enter_context(TemporaryDirectory(prefix="rc-trans-"))
        rig = stack.enter_context(closing(TransitionRig(binaries, directory, mode)))
        first = rig.settings["hardware"]["buses"][0]
        motors = first["read_groups"][0]["motors"][:]
        devices = [rig]
        for axes in (AXES[8:16], AXES[16:]):
            devices.append(stack.enter_context(closing(TransitionBus(binaries, directory, tuple(axes)))))
        buses = []
        for index, device in enumerate(devices):
            bus = deepcopy(first)
            bus["endpoint"] = os.ttyname(device.slave)
            bus["qualification"] = {
                "baud": 1_000_000, "reply_bound": span(3), "adoption_bound": span(2),
            }
            bus["read_groups"][0]["motors"] = motors[8 * index:8 * (index + 1)]
            for motor in bus["read_groups"][0]["motors"]:
                motor["control_limits_rad"] = motor["calibrated_limits_rad"] = [-2.6, 2.6]
                axis_index = AXES.index(motor["id"])
                raw = round(2048 + pose["joint_positions"][joints[axis_index]] * 4096 / math.tau)
                struct.pack_into("<H", device.registers[motor["id"]], POSITION, raw)
            buses.append(bus)
        rig.settings["hardware"]["buses"] = buses
        rig.settings["hardware"]["receipt_capacity"] = record["slots"] + 2
        rig.settings["control"]["device"]["policy_setup"] = fixture_walk_setup(rig.directory, runtime)
        policy = fixture_policy(model, manifest, joints)
        policy.pop("entry")
        policy.update(transition=options, submission_budget=span(4))
        rig.settings["control"]["sources"][0]["role"] = "skill_runtime"
        rig.settings["control"]["device"]["adoption_margin"] = span(2)
        rig.settings["control"]["modes"][0]["tracking"] = {
            "slots": record["slots"], "period": span(20), "startup_timeout": span(2500),
            "cycle_budget": span(19), "policy": policy,
        }
        rig.config.write_text(json.dumps(rig.settings))
        source = rig.directory / "body-source"
        source.write_text("pitch:-1")
        rig.start()
        claim = rig.directory / "execution.json"
        claim.write_text(json.dumps({
            "run_binding": "fixture-binding", "execution": mode, "step": "0",
            "target_revision": 1, "modes": [mode], "until": deadline(30),
        }))
        client = rig.client(claim)
        identity = rig.call(client, query_mode(mode))
        assert identity["Mode"]["model_sha256"] == actor["sha256"], identity

        def writes():
            return sum((device.writes() for device in devices), [])

        def requesting(number):
            request = acquire(number, mode)
            request["Acquire"]["resources"] = [motor["joint"] for motor in motors]
            request["Acquire"]["until"] = deadline(10)
            return request

        denied = rig.call(client, requesting(90))
        assert "transition body feedback" in denied["Denied"] and not writes(), denied
        pitch = f"pitch:{pose['pitch_rad']}"
        source.write_text(pitch)
        await_file(rig.directory / "body-published", pitch)
        sample = devices[0].registers[motors[0]["id"]]
        moving_reason = f"Fleet joint {motors[0]['joint']} exceeds stopped velocity: "
        struct.pack_into("<H", sample, POSITION + 2, 100)
        denied_acquire = rig.call(client, requesting(91))
        assert denied_acquire["Denied"].startswith(moving_reason) and not writes(), denied_acquire
        struct.pack_into("<H", sample, POSITION + 2, 0)
        assert rig.call(client, query("Acquire", 91)) == denied_acquire and not writes()
        acquire_number = 92
        grant = rig.call(client, requesting(acquire_number))["Granted"]["grant"]
        source.write_text("pitch:-1")
        await_file(rig.directory / "body-published", "pitch:-1")
        denied = rig.call(client, submit(1, grant, "HoldAndEnable"))
        assert "transition body feedback" in denied["Denied"] and not writes(), denied
        source.write_text(pitch)
        await_file(rig.directory / "body-published", pitch)

        # Preserve the approved stationary threshold, pose and grant. Change
        # only one axis's measured velocity after Acquire.
        struct.pack_into("<H", sample, POSITION + 2, 100)
        moving = submit(5, grant, "HoldAndEnable")
        moving["Submit"]["until"] = deadline(0.4)
        rejected_motion = rig.call(client, moving)
        assert rejected_motion["Denied"].startswith(moving_reason) and not writes(), rejected_motion
        struct.pack_into("<H", sample, POSITION + 2, 0)
        before = sum(len(device.events) for device in devices)
        assert rig.call(client, moving) == rig.call(client, query("Submit", 5)) == rejected_motion
        assert sum(len(device.events) for device in devices) == before
        stationary = submit(6, grant, "HoldAndEnable")
        stationary["Submit"]["until"] = moving["Submit"]["until"]
        markers = [len(device.events) for device in devices]
        scoped_registers = [
            {motor["id"]: device.registers[motor["id"]]
             for motor in bus["read_groups"][0]["motors"]}
            for device, bus in zip(devices, buses, strict=True)
        ]
        expected_preloads = [
            {axis: position for axis, regs in registers.items()
             if (position := struct.unpack_from("<H", regs, POSITION)[0])
             != struct.unpack_from("<H", regs, GOAL)[0]}
            for registers in scoped_registers
        ]
        hold_retry_at = time.monotonic_ns()
        held = rig.call(client, stationary)
        assert "Submitted" in held, held
        held = held["Submitted"]
        assert all(row["adoption"] in ("Adopted", "AlreadySatisfied") for row in held["axes"]), held
        hold_wire = []
        for device, marker, expected, registers in zip(
            devices, markers, expected_preloads, scoped_registers, strict=True
        ):
            events = device.events[marker:]
            first_write = next(i for i, event in enumerate(events) if event["writes"])
            reads = [bytes.fromhex(event["tx"]) for event in events[:first_write]]
            assert sum(frame[4] in (0x02, 0x82) and frame[5] == POSITION for frame in reads) == 1, events
            assert [(row["id"], row["register"], row["value"])
                    for event in events for row in event["writes"]] == [
                (axis, GOAL, value) for axis, value in expected.items()
            ] + [(axis, TORQUE, 1) for axis in registers], events
            hold_wire.append(events)
        count = len(writes())
        wrong = rig.call(client, velocity(2, grant))
        assert "does not match" in wrong["Denied"] and len(writes()) == count, wrong
        too_short = submit(3, grant, {"Transition": {"sequence": 3}})
        too_short["Submit"]["until"] = deadline(0.2)
        denied = rig.call(client, too_short)
        assert "cannot finish" in denied["Denied"] and len(writes()) == count, denied
        request = submit(4, grant, {"Transition": {"sequence": 4}})
        request["Submit"]["until"] = deadline(8)
        rig.send(client, request)
        receipts = rig.client(claim)
        initial = rig.call(receipts, {"Wait": {
            "operation": {"kind": "Submit", "number": 4},
            "condition": "Receipt", "until": request["Submit"]["until"],
        }})
        assert rig.receive(client) == initial
        grid = initial["WalkPlanScheduled"]
        assert grid["period_ns"] == 20_000_000 and grid["slots"] == record["slots"], grid
        first_slot = await_result(rig, client, query({"Slot": 0}, 4), time.monotonic() + 2)
        assert "Submitted" in first_slot, first_slot
        assert first_slot["Submitted"]["transaction"] == grid["first"], first_slot
        assert all(row["adoption"] in ("Adopted", "AlreadySatisfied")
                   for row in first_slot["Submitted"]["axes"]), first_slot
        if not run_to_end:
            release_out = rig.call(client, release(1, "Grant", grant))
            assert release_out["Closed"]["handed_back"], release_out
        final = "Pending"
        until = time.monotonic() + 8
        while time.monotonic() < until:
            final = rig.call(client, query("Submit", 4))
            if "WalkPlanFinished" in final:
                break
            time.sleep(.010)
        outcome = final["WalkPlanFinished"]
        assert outcome["grid"] == grid, outcome
        if run_to_end and outcome["reason"] != "Completed":
            index = min(outcome["adopted_slots"], grid["slots"] - 1)
            print(json.dumps(dict(mode=mode, plan=outcome, first_non_adopted=index,
                                  slot=rig.call(client, query({"Slot": index}, 4)),
                                  acquire=rig.call(client, query("Acquire", acquire_number)),
                                  recent_frames=[dev.events[-15:] for dev in devices])), flush=True)
        if run_to_end:
            assert outcome["reason"] == "Completed" and outcome["adopted_slots"] == grid["slots"], outcome
        else:
            assert outcome["reason"] == "Cancelled" and 1 <= outcome["adopted_slots"] < grid["slots"], outcome
        closed = await_result(rig, client, query("Acquire", acquire_number), time.monotonic() + 2)
        assert closed["Closed"]["handed_back"], closed
        before = writes()
        assert rig.call(client, request) == final and writes() == before
        rig.stop()
        for device in devices[1:]:
            device.reset_pty()
        rig.start()
        restarted = rig.client(claim)
        assert rig.call(restarted, query("Submit", 4)) == final
        assert rig.call(restarted, query({"Slot": 0}, 4)) == first_slot
        assert rig.call(restarted, query("Acquire", acquire_number)) == closed and writes() == before
        rig.stop()
        print(json.dumps(dict(mode=mode, run_to_end=run_to_end, plan=outcome,
                              moving_axis=motors[0]["id"], moving_acquire=denied_acquire, moving_hold=rejected_motion,
                              hold_retry_at=hold_retry_at, stationary_hold=held, hold_wire=hold_wire,
                              first_slot=first_slot, handback=closed, replays_without_new_writes=True)),
              flush=True)


if __name__ == "__main__":
    bins, ort, inputs = map(Path, sys.argv[1:4])
    records = json.loads(inputs.read_text())
    for chosen in records:
        drive(bins, ort, records, chosen, "complete" in sys.argv[4:])
