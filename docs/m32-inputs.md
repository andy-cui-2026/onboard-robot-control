<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# M3.2 mode inputs

Skill Development publishes the four byte-identical upstream ONNX inputs and
their SHA-256 values in one [protected source inventory](https://github.com/mimicverse/skill-development/blob/b8ef4082421dd6de9258ca4e494486513660522e/README.md).
That inventory pins the original mg-infer-python commit and the shared
transition reference. Use the stable IDs below in approved modes and Skill
bindings. Onboard supplies the calibrated mapping, reference files, selected
model and manifest digests, physical limits and control budgets.

| Skill ID | Display name | Control policy contract |
| --- | --- | --- |
| `bipedal_walk` | Bipedal Walk | Body velocity |
| `quadrupedal_walk` | Quadrupedal Walk | Body velocity |
| `bipedal_to_quadrupedal` | Bipedal to Quadrupedal Transition | Forward posture reference, checkpoint 449 |
| `quadrupedal_to_bipedal` | Quadrupedal to Bipedal Transition | Reverse posture reference, checkpoint 400 |

The two velocity software witnesses have qualified metadata and each has a
separate manifest that binds its actual bytes. Both match the complete
non-metadata ONNX of their protected source input.

| Skill ID | Velocity software ONNX SHA-256 | Manifest SHA-256 |
| --- | --- | --- |
| `bipedal_walk` | `643022de47a710f632dc5c1c3de55216688d2d1fe9de473442a5df1f806807ac` | `18b4cc56ce5967261c72b85fce3de176daacb7ae9673b0ed52205422c8d0014c` |
| `quadrupedal_walk` | `375643c7e09badc547e12fd402d6ce04ec3329a8cbd7972d4f6c29f557b2658d` | `4318cd48558e2d80ef9a716e0d4c1d4636af62d7c0680272f17d90ce50cbd0e6` |

The two transition manifests bind the original ONNX bytes. The shared
`reference.1130.json` SHA-256 is
`f5d3629aaf18550d2e25ea87788641626c1ef6727b3a691a960eb8806ebb7a3f`.
Forward uses the 201 samples in that reference. Reverse uses its measured
endpoints. Each uses the timing metadata of its own actor.
See [model and manifest qualification](walk-model.md).

Each approved Onboard mode records the actual selected input digests and the
device or simulation qualification. Gimbal following and teaching playback
use their own assembled inputs.
