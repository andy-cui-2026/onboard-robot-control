# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""MuJoCo plant used by the in-process Hardware Interface backend."""

from fractions import Fraction
from hashlib import sha256
import json
from pathlib import Path

import mujoco
import numpy as np

from .scene_assets import read_scene, read_simulation_settings
from .world import World


def checked_pose_input(path: Path, digest: str):
    data = path.read_bytes()
    if sha256(data).hexdigest() != digest:
        raise ValueError("The simulation initial pose input SHA-256 differs from the Profile")
    return data


def root_pose(xyz, quat):
    xyz, quat = np.asarray(xyz), np.asarray(quat)
    norm = np.linalg.norm(quat)
    if (xyz.shape != (3,) or quat.shape != (4,) or not np.isfinite(xyz).all()
            or not np.isfinite(norm) or norm <= 0):
        raise ValueError("An initial pose requires a finite translation and nonzero quaternion")
    return xyz, quat / norm


def initial_pose(path: Path, digest: str, joints: tuple[str, ...]):
    fields = {"joint_positions_rad", "root_position_m", "root_orientation_wxyz"}

    def object_from(pairs):
        value = dict(pairs)
        if len(pairs) != len(value):
            raise ValueError("A frozen pose requires distinct field and joint names")
        return value

    pose = json.loads(checked_pose_input(path, digest), object_pairs_hook=object_from)
    if not isinstance(pose, dict) or pose.keys() != fields:
        raise ValueError("Invalid frozen pose fields")
    positions = pose["joint_positions_rad"]
    if not isinstance(positions, dict) or positions.keys() != set(joints):
        raise ValueError("A frozen pose must define the complete scene fleet")
    home = [positions[name] for name in joints]
    xyz, quat = pose["root_position_m"], pose["root_orientation_wxyz"]
    if (not isinstance(xyz, list) or not isinstance(quat, list)
            or not all(type(value) in (int, float) for value in (*home, *xyz, *quat))):
        raise ValueError("A frozen pose requires numeric joint and root vectors")
    xyz, quat = root_pose(xyz, quat)
    return joints, np.asarray(home, dtype=np.float64), xyz, quat


def physics_grid(simulation: dict, period_ns: int) -> tuple[int, int]:
    quantum = Fraction(str(simulation["physics_dt"])) * 1_000_000_000
    substeps = simulation["decimation"]
    if (quantum.denominator != 1 or quantum <= 0
            or type(substeps) is not int or substeps <= 0 or period_ns != quantum * substeps):
        raise ValueError("The Control period does not match the frozen physics grid")
    return int(quantum), substeps


def frozen_timestep_ns(scene_path: str, scene_sha256: str, period_ns: int) -> int:
    settings = read_simulation_settings(Path(scene_path), scene_sha256)
    return physics_grid(settings, period_ns)[0]


class Plant:
    """One physical model. Robot Control owns admission and calls the ticks."""

    def __init__(
        self, scene_path: str, scene_sha256: str, period_ns: int,
        scenario_json: str, pose_path: str, pose_sha256: str,
        head_json: str | None = None,
    ):
        if mujoco.mj_versionString() != "4.0.1":
            raise RuntimeError("Simulation requires MuJoCo 4.0.1")
        scene = read_scene(Path(scene_path), scene_sha256)
        sim = scene.simulation
        self.timestep_ns, self.substeps = physics_grid(sim, period_ns)
        head_names = tuple(sim.get("gimbal_joints", ())) if head_json is not None else ()
        spec = scene.spec(enable_gimbal=head_json is not None)
        fleet_joints, home, xyz, quat = initial_pose(Path(pose_path), pose_sha256, scene.joint_order)
        scenario = json.loads(scenario_json)
        expected = {"actuator", "support_geoms", "self_collision", "actuation_delay_steps"}
        if not isinstance(scenario, dict) or scenario.keys() != expected:
            raise ValueError("Invalid simulation scenario fields")
        delay_steps = scenario["actuation_delay_steps"]
        if type(delay_steps) is not int or not 0 <= delay_steps <= sim["decimation"]:
            raise ValueError("Actuation delay must be within one Control period")
        self._configure_contacts(spec, scenario["support_geoms"], scenario["self_collision"])
        world = self._world = World(
            spec, fleet_joints, home, xyz, quat,
            scene.actuator_parameters, scenario["actuator"], delay_steps, head_names,
            None if head_json is None else json.loads(head_json),
        )
        if Fraction(str(world.timestep)) * 1_000_000_000 != self.timestep_ns:
            raise ValueError("The MuJoCo model timestep differs from the frozen physics grid")
        self.joints = world.joints
        self._locomotion_scope = list(range(len(fleet_joints)))
        self.joint_limits_rad = world.joint_limits_rad
        self._off = np.ones(len(self.joints), dtype=bool)
        self._target = world.snapshot().joint_positions_rad.copy()

    @staticmethod
    def _configure_contacts(spec, support_geoms, self_collision):
        if (not isinstance(support_geoms, list) or not support_geoms
                or not all(isinstance(name, str) for name in support_geoms)
                or len(set(support_geoms)) != len(support_geoms)
                or type(self_collision) is not bool):
            raise ValueError("Scenario contact settings are invalid")
        floor = spec.geom("floor")
        active = {geom.name: geom for geom in spec.geoms if geom.name != floor.name
                  and (geom.contype or geom.conaffinity)}
        if not set(support_geoms) <= active.keys():
            raise ValueError("Scenario support geometry is absent or inactive")
        for geom in active.values():
            geom.conaffinity = 3 if self_collision else 1
            geom.condim = 1
        for name in support_geoms:
            geom = active[name]
            geom.condim = 3
            geom.priority = floor.priority + 1
            geom.friction = floor.friction

    def ground_plane(self, name: str) -> tuple[list[float], list[float]]:
        return self._world.ground_plane(name)

    def hold(self, indices: list[int], positions: list[float]) -> None:
        self._target[indices] = positions
        self._world.prime(self._target)
        self._off[indices] = False

    def set_target(self, indices: list[int], positions: list[float]) -> None:
        if self._off[indices].any():
            raise RuntimeError("A position target requires an enabled actuator")
        self._target[indices] = positions

    def tick(self, tracking_indices: list[int] | None = None) -> None:
        self._world.advance(self._target, self._off, tracking_indices == self._locomotion_scope)

    def return_to_stand(self) -> None:
        if not self._off.all():
            raise RuntimeError("The simulation can return to its stand only with torque off")
        self._target[:] = self._world.return_to_stand()

    def disable(self) -> None:
        self._off[:] = True
        self._world.disable_torque(self._off)

    def sample(self):
        snapshot = self._world.snapshot()
        return (
            snapshot.sampled_ns,
            snapshot.sampled_at_boottime_ms,
            snapshot.step,
            snapshot.joint_positions_rad.tolist(),
            snapshot.joint_velocities_rad_s.tolist(),
            np.logical_not(self._off).tolist(),
            snapshot.angular_velocity_rad_s.tolist(),
            snapshot.projected_gravity.tolist(),
            snapshot.body_position_m.tolist(),
            snapshot.body_velocity_world_m_s.tolist(),
            snapshot.forward_world.tolist(),
            snapshot.root_orientation_wxyz.tolist(),
        )
