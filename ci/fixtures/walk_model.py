#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Install and select Walk ONNX fixtures through the packaged assembly and SDK."""

import contextlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time

from hd1910_device import GOAL, POSITION, TORQUE
from managed_fleet import AXES, ManagedRig, query_mode, span
from rig import acquire, await_file, await_result, query, submit, velocity

MODE = "walk-model"
QUERY = query_mode(MODE)


def fixture_walk_setup(directory, runtime):
    return {"walk": {"runtime": str(runtime), "sample_directory": str(directory),
                     "gravity_norm_tolerance": 0.001}}


def fixture_policy(model, manifest, model_joints=None):
    fleet_names = [f"axis-{i}" for i, _ in enumerate(AXES)]
    mapping = fleet_names if model_joints is None else model_joints
    return {
        "model": str(model), "manifest": str(manifest),
        "entry": {"projected_gravity": [0, .6, -.8], "gravity_error_rad": .3,
                  "joint_error_rad": .6, "angular_speed_rad_per_s": 1},
        "joints": [dict(model_joint=model_joint, fleet_joint=fleet_joint)
                   for model_joint, fleet_joint in zip(mapping, fleet_names, strict=True)],
        "inference_threads": 1,
        "forward_m_per_s": [-0.4, 0.4], "lateral_m_per_s": [-0.2, 0.2],
        "yaw_rad_per_s": [-0.3, 0.3], "max_observation_age": span(540),
        "max_observation_span": span(200), "submission_budget": span(220),
    }


def configure(rig, model, manifest, runtime, model_joints=None):
    rig.settings["control"]["device"]["policy_setup"] = fixture_walk_setup(rig.directory, runtime)
    rig.settings["control"]["modes"][0]["tracking"] = {
        "slots": 4, "period": span(500), "startup_timeout": span(1500), "cycle_budget": span(450),
        "policy": fixture_policy(model, manifest, model_joints),
    }
    rig.config.write_text(json.dumps(rig.settings))


def start_case(rig, number):
    client = rig.client()
    request = acquire(number, MODE)
    request["Acquire"]["resources"] = [f"axis-{i}" for i, _ in enumerate(AXES)]
    return client, rig.call(client, request)


def change_feedback(rig, writes):
    for write in writes:
        if write["id"] == 17 and write["register"] == GOAL:
            if write["value"] == 2133:
                struct.pack_into("<H", rig.registers[24], POSITION + 2, 25)
                struct.pack_into("<H", rig.registers[26], POSITION, 2248)
            elif write["value"] == 2175:
                struct.pack_into("<H", rig.registers[24], POSITION + 2, 0)
                struct.pack_into("<H", rig.registers[26], POSITION, 2048)
    return False


def exercise(rig, number, model, digest, expected, *, split=False):
    rig.start()
    read_only = rig.client()
    status = rig.call(read_only, QUERY)
    assert status == {"Mode": {"binding": "fixture-binding", "mode": MODE, "model_sha256": digest,
                               "walk_control": {"forward_m_per_s": [-0.4, 0.4],
                                                "lateral_m_per_s": [-0.2, 0.2],
                                                "yaw_rad_per_s": [-0.3, 0.3]}}}, status
    client, granted = start_case(rig, number)
    grant = granted["Granted"]["grant"]
    held = rig.call(client, submit(number, grant, "HoldAndEnable"))["Submitted"]
    assert len(held["axes"]) == len(AXES) and all(axis["adoption"] == "Adopted" for axis in held["axes"])
    if model == "linear":
        rig.trigger = lambda _, writes: change_feedback(rig, writes)
    marker = len(rig.events)
    counts = (1, len(expected) - 1) if split else (len(expected) or 1,)
    operations = []
    for operation, count in enumerate(counts, number + 1):
        request = velocity(operation, grant, slots=count)
        scheduled = rig.call(client, request)["Scheduled"]
        operations.append((operation, request, scheduled))
    for operation, _, scheduled in operations:
        for offset in range(scheduled["slots"]):
            row = await_result(rig, client, query({"Slot": offset}, operation), time.monotonic() + 3)
            if expected:
                result = row["Submitted"]
                assert result["transaction"] == dict(scheduled["first"],
                                                     request=scheduled["first"]["request"] + offset)
                assert len(result["axes"]) == len(AXES)
                assert all(axis["adoption"] in ("Adopted", "AlreadySatisfied") for axis in result["axes"])
            else:
                assert row == {"Denied": "policy evaluation failed for the slot"}, row
    closed = await_result(rig, client, query("Acquire", number), time.monotonic() + 3)
    assert closed["Closed"]["handed_back"], closed
    targets = [[(w["id"], w["value"]) for w in event["writes"] if w["register"] == GOAL]
               for event in rig.events[marker:] if any(w["register"] == GOAL for w in event["writes"])]
    assert targets == expected, (model, targets)
    assert [w["id"] for event in rig.events[marker:] for w in event["writes"]
            if w["register"] == TORQUE and w["value"] == 0] == list(AXES)
    for operation, request, scheduled in operations:
        assert rig.call(client, request) == rig.call(client, query("Submit", operation)) == {"Scheduled": scheduled}
    print(json.dumps({"model": model, "query": status, "targets": targets,
                      "operations": [row for _, _, row in operations], "handoff": closed}), flush=True)
    rig.trigger = None
    rig.stop()


def reject_start(binaries, model, files, runtime, expected):
    with tempfile.TemporaryDirectory() as directory, contextlib.closing(ManagedRig(binaries, directory, MODE)) as rig:
        manifest_file = rig.directory / "manifest.json"
        manifest = json.loads((files / "manifest.json").read_text())
        if model == "bad-version":
            manifest["contract"] = "m3-walk-78x23-v0"
        if model == "bad-digest":
            manifest["sha256"] = "0" * 64
        manifest_file.write_text(json.dumps(manifest))
        configure(rig, files / "model.onnx", manifest_file, runtime)
        if model == "configured-fleet-order":
            first, second, *_ = rig.settings["control"]["modes"][0]["tracking"]["policy"]["joints"]
            first["fleet_joint"], second["fleet_joint"] = second["fleet_joint"], first["fleet_joint"]
            rig.config.write_text(json.dumps(rig.settings))
        result = subprocess.run(rig.command("serve"), capture_output=True, text=True, timeout=8)
        assert result.returncode and not result.stdout and expected in result.stderr, (model, result.stderr)
        assert not rig.socket.exists() and rig.events == []
        print(json.dumps({"model": model, "startup_rejection": result.stderr.strip()}), flush=True)


if __name__ == "__main__":
    binaries = Path(sys.argv[1])
    runtime, models, *wrong_runtime = (Path(arg).resolve() for arg in sys.argv[2:])
    for model, error in [
        ("bad-order", "semantic metadata differs"),
        ("bad-shape", "tensor contract differs"),
        ("bad-version", "unsupported Walk manifest contract"),
        ("bad-digest", "SHA-256 differs"),
        ("configured-fleet-order", "velocity Walk goal range differs from the calibrated binding"),
        *[(name, "Walk ONNX requires one mg_command_semantics property")
          for name in ("missing-command", "empty-command", "reordered-command", "transition-command", "duplicate-command")],
        ("missing-home", "invalid or missing Walk ONNX metadata default_joint_pos"),
        ("zero-scale", "Walk model action scale contains zero"),
        ("bad-bounds", "invalid Walk model position target bounds"),
        ("empty-bounds", "invalid Walk model position target bounds"),
        ("unsupported", "UnknownWalkKernel"),
        ("external", "external"),
    ]:
        reject_start(binaries, model, models / (model if (models / model).exists() else "linear"), runtime, error)

    if wrong_runtime:
        with runtime.open("rb") as native, wrong_runtime[0].open("rb") as foreign:
            assert native.read(20)[18:20] != foreign.read(20)[18:20]
        reject_start(binaries, "wrong-runtime-architecture", models / "linear", wrong_runtime[0], str(wrong_runtime[0]))

    with tempfile.TemporaryDirectory() as directory, contextlib.closing(ManagedRig(binaries, directory, MODE)) as rig:
        linear = [[(17, 2133), (21, 2087)], [(17, 2175), (23, 2148)], [(17, 2196), (19, 2173), (23, 2048)]]
        for number, model, expected in [
            (100, "linear", linear),
            (200, "selection", [[(17, 2027)]]),
            (300, "linear", linear),
            (400, "nonfinite", []),
            (500, "over-limit", [[(17, 2374), (21, 2087)]]),
            # Three different outputs prove the action transform, model clamp
            # and observation home respectively, in fleet order.
            (700, "calibrated", [[(17, 2244), (21, 2081), (23, 1996)]]),
        ]:
            files = models / model
            manifest = files / "manifest.json"
            digest = json.loads(manifest.read_text())["sha256"]
            configure(rig, files / "model.onnx", manifest, runtime)
            exercise(rig, number, model, digest, expected, split=number == 300)
        configure(rig, models / "linear/model.onnx", models / "linear/manifest.json", runtime)
        rig.start()
        (rig.directory / "body-source").write_text("absent")
        await_file(rig.directory / "body-published", "absent")
        _, rejected = start_case(rig, 600)
        assert rejected == {"Denied": "body observation unavailable"}, rejected
        print(json.dumps({"model": "linear", "admission": rejected}), flush=True)
        rig.stop()
