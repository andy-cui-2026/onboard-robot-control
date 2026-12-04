#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Export deterministic, software-only actors for the Walk installation probe."""

import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

OBSERVATIONS, ACTIONS = 78, 23
AXES = [f"axis-{index}" for index in range(ACTIONS)]
POSITIONS = AXES[::-1]
VELOCITIES = AXES[11:] + AXES[:11]
OUTPUTS = AXES[::2] + AXES[1::2]
TERMS = "base_ang_vel,projected_gravity,joint_pos,joint_vel,actions,command"


def linear_actor(output_width=ACTIONS, gain=1.0):
    weights = np.zeros((OBSERVATIONS, output_width), dtype=np.float32)
    weights[75, 0] = gain
    weights[52, 0] = 0.5
    weights[29 + VELOCITIES.index("axis-7"), 1] = 0.1
    weights[2, 2] = 0.5
    weights[6 + POSITIONS.index("axis-9"), 3] = 0.5
    return [helper.make_node("MatMul", ["observation", "matrix"], ["action"])], [
        numpy_helper.from_array(weights, name="matrix")]


def selection_actor():
    indices = np.array([75] + [3] * (ACTIONS - 1), dtype=np.int64)
    scale = np.array([-0.5] + [0] * (ACTIONS - 1), dtype=np.float32)
    return [helper.make_node("Gather", ["observation", "indices"], ["selected"], axis=1),
            helper.make_node("Mul", ["selected", "scale"], ["action"])], [
        numpy_helper.from_array(indices, name="indices"),
        numpy_helper.from_array(scale, name="scale")]


def singular_actor():
    nodes, constants = selection_actor()
    nodes = nodes[:1] + [helper.make_node("Sub", ["limit", "selected"], ["distance"]),
                         helper.make_node("Div", ["selected", "distance"], ["action"])]
    return nodes, [constants[0], numpy_helper.from_array(np.float32(0.13), name="limit")]


def export(directory, nodes, constants, *, width=ACTIONS, external=False, wrong_order=False,
           transform=None, duplicate_command=False):
    directory.mkdir()
    source = helper.make_tensor_value_info("observation", TensorProto.FLOAT, [1, OBSERVATIONS])
    target = helper.make_tensor_value_info("action", TensorProto.FLOAT, [1, width])
    graph = helper.make_graph(nodes, directory.name, [source], [target], constants)
    model = helper.make_model(graph, producer_name="mimicverse Walk qualification fixture",
                              ir_version=10, opset_imports=[helper.make_opsetid("", 17)])
    properties = {
        "observation_names": TERMS,
        "mg_command_semantics": "forward_m_per_s,lateral_m_per_s,yaw_rad_per_s",
        "joint_pos_names": ",".join(POSITIONS),
        "joint_vel_names": ",".join(VELOCITIES),
        "joint_names": ",".join(OUTPUTS),
        "default_joint_pos": ",".join(["0"] * ACTIONS),
        "action_offset": ",".join(["0"] * ACTIONS),
        "action_scale": ",".join(["1"] * ACTIONS),
    }
    if transform is not None:
        for key, value in transform.items():
            if value is None:
                del properties[key]
            else:
                properties[key] = value
    helper.set_model_props(model, properties)
    if duplicate_command:
        model.metadata_props.add(key="mg_command_semantics", value="phase,target_pitch_rad,target_height_m")
    path = directory / "model.onnx"
    if external:
        onnx.save_model(model, path, save_as_external_data=True, location="weights.bin",
                        size_threshold=0)
    else:
        onnx.save_model(model, path)
    manifest = {
        "contract": "m3-walk-78x23-v1",
        "model_version": directory.name,
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "input": {"name": "observation", "dtype": "float32", "shape": [1, OBSERVATIONS]},
        "output": {"name": "action", "dtype": "float32", "shape": [1, ACTIONS]},
        "observation_terms": TERMS,
        "observation_units": ["rad/s", "unit", "rad", "rad/s", "unit", "m/s,m/s,rad/s"],
        "position_joints": sorted(POSITIONS) if wrong_order else POSITIONS,
        "velocity_joints": VELOCITIES,
        "action_joints": OUTPUTS,
        "reset": "zero_action_current_velocity_then_previous",
    }
    (directory / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


if __name__ == "__main__":
    output = Path(sys.argv[1])
    output.mkdir()
    export(output / "linear", *linear_actor())
    export(output / "selection", *selection_actor(), transform={"action_scale": "0.5"})
    export(output / "calibrated", *linear_actor(), transform={
        "default_joint_pos": ",".join("0.16" if axis == "axis-9" else "0" for axis in OUTPUTS),
        "action_offset": ",".join("0.203" if axis == "axis-0" else "0" for axis in OUTPUTS),
        "action_scale": ",".join("0.75" if axis == "axis-0" else "1" for axis in OUTPUTS),
        "position_target_limits_rad": '{"axis-4":[-0.05,0.05]}',
    })
    export(output / "missing-home", *linear_actor(), transform={"default_joint_pos": None})
    for name, value in (
        ("missing-command", None),
        ("empty-command", ""),
        ("reordered-command", "lateral_m_per_s,forward_m_per_s,yaw_rad_per_s"),
        ("transition-command", "phase,target_pitch_rad,target_height_m"),
    ):
        export(output / name, *linear_actor(), transform={"mg_command_semantics": value})
    export(output / "duplicate-command", *linear_actor(), duplicate_command=True)
    export(output / "zero-scale", *linear_actor(), transform={"action_scale": "0"})
    export(output / "bad-bounds", *linear_actor(),
           transform={"position_target_limits_rad": '{"unknown":[-0.05,0.05]}'})
    export(output / "empty-bounds", *linear_actor(), transform={"position_target_limits_rad": ""})
    export(output / "bad-order", *linear_actor(), wrong_order=True)
    export(output / "bad-shape", *linear_actor(ACTIONS + 1), width=ACTIONS + 1)
    export(output / "external", *linear_actor(), external=True)
    export(output / "unsupported",
           [helper.make_node("UnknownWalkKernel", ["observation"], ["action"])], [])
    export(output / "nonfinite", *singular_actor())
    export(output / "over-limit", *linear_actor(gain=5.0))
