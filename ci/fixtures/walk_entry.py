#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise posture admission for two actual velocity models through the packaged provider."""

from contextlib import closing
from copy import deepcopy
import json
import math
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory

from hd1910_device import GOAL, POSITION, TORQUE
from managed_fleet import AXES, ManagedRig, span
import onnx
from rig import acquire, await_file, query, release, submit
from walk_model import fixture_policy, fixture_walk_setup


def model_home(directory):
    model = directory / "walk.onnx"
    metadata = {p.key: p.value for p in onnx.load(model).metadata_props}
    names = metadata["joint_names"].split(",")
    home = dict(zip(names, map(float, metadata["default_joint_pos"].split(",")), strict=True))
    q = [float(value) for value in metadata["default_root_quat"].split(",")]
    assert q[1] == q[3] == 0, "fixture requires pure pitch HOME"
    return home, 2 * math.atan2(q[2], q[0])


def exercise(binaries, runtime, bipedal, quadrupedal, bank):
    inputs = {"bipedal_walk": bipedal, "quadrupedal_walk": quadrupedal}
    homes = {name: model_home(path) for name, path in inputs.items()}
    poses = json.loads(bank.read_text())["poses"]
    mode = "quadrupedal_walk"
    with TemporaryDirectory(prefix="rc-walk-entry-") as directory, closing(ManagedRig(binaries, directory, mode)) as rig:
        bus = rig.settings["hardware"]["buses"][0]
        axes = bus["read_groups"][0]["motors"]
        bus["qualification"] = {"baud": 1_000_000, "reply_bound": span(200), "adoption_bound": span(15)}
        for motor in axes:
            motor["control_limits_rad"] = motor["calibrated_limits_rad"] = [-2.6, 2.6]
        rig.settings["control"]["device"]["policy_setup"] = fixture_walk_setup(rig.directory, runtime)
        base = rig.settings["control"]["modes"][0]
        modes = []
        for name, inputs in inputs.items():
            row = deepcopy(base)
            row["name"] = name
            manifest = inputs / "manifest.json"
            joints = json.loads(manifest.read_text())["action_joints"]
            policy = fixture_policy(inputs / "walk.onnx", manifest, joints)
            _, pitch = homes[name]
            policy["entry"] = {"projected_gravity": [math.sin(pitch), 0, -math.cos(pitch)],
                               "gravity_error_rad": .18, "joint_error_rad": .20,
                               "angular_speed_rad_per_s": .3}
            row["tracking"] = {"slots": 4, "period": span(500), "startup_timeout": span(1200),
                               "cycle_budget": span(450), "policy": policy}
            modes.append(row)
        rig.settings["control"]["modes"] = modes
        rig.settings["control"]["sources"][0]["modes"] = [row["name"] for row in modes]
        rig.config.write_text(json.dumps(rig.settings))
        joints = [joint["model_joint"] for joint in modes[1]["tracking"]["policy"]["joints"]]
        source = rig.directory / "body-source"

        def positions(home):
            for axis, joint in zip(AXES, joints, strict=True):
                raw = round(2048 + home[joint] * 4096 / math.tau)
                struct.pack_into("<H", rig.registers[axis], POSITION, raw)

        def set_pitch(pitch):
            state = "absent" if pitch is None else f"pitch:{pitch}"
            source.write_text(state)
            await_file(rig.directory / "body-published", state)

        def asking(number):
            request = acquire(number, mode)
            request["Acquire"]["resources"] = [motor["joint"] for motor in axes]
            return request

        def ordinary_writes():
            return [row for event in rig.events for row in event["writes"]
                    if row["register"] == GOAL or (row["register"] == TORQUE and row["value"] == 1)]

        home, pitch = homes["bipedal_walk"]
        positions(home)
        source.write_text(f"pitch:{pitch}")
        rig.start()
        client = rig.client()
        denied_pose = rig.call(client, asking(1))
        assert "body feedback" in denied_pose["Denied"] and not ordinary_writes(), denied_pose
        home, pitch = homes[mode]
        set_pitch(pitch)
        denied_joints = rig.call(client, asking(2))
        assert "entry joints" in denied_joints["Denied"] and not ordinary_writes(), denied_joints
        positions(home)
        opening = rig.call(client, asking(3))
        assert "Granted" in opening, opening
        granted = opening["Granted"]["grant"]
        set_pitch(None)
        denied_evidence = rig.call(client, submit(1, granted, "HoldAndEnable"))
        assert "observation unavailable" in denied_evidence["Denied"] and not ordinary_writes(), denied_evidence
        assert rig.call(client, release(1, "Grant", granted))["Closed"]["handed_back"]

        end = poses[1]
        positions(end["joint_positions"])
        set_pitch(end["pitch_rad"])
        opening = rig.call(client, asking(4))
        assert "Granted" in opening, opening
        grant = opening["Granted"]["grant"]
        adopted = rig.call(client, submit(2, grant, "HoldAndEnable"))
        assert len(adopted["Submitted"]["axes"]) == len(AXES), adopted
        assert all(row["adoption"] == "Adopted" for row in adopted["Submitted"]["axes"]), adopted
        handback = rig.call(client, release(2, "Grant", grant))
        assert handback["Closed"]["handed_back"] and rig.call(client, query("Release", 2)) == handback
        rig.stop()
        print(json.dumps(dict(wrong_body=denied_pose, wrong_joints=denied_joints, withdrawn=denied_evidence,
                              ordinary_writes_before_qualification=0, endpoint_enable=adopted,
                              handback=handback)), flush=True)


if __name__ == "__main__":
    exercise(*map(Path, sys.argv[1:6]))
