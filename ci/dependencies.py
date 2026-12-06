#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Check product dependency boundaries and the software acceptance environment."""
import fcntl
from hashlib import file_digest
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import tomllib


HARDWARE_SDK = "onboard-hardware-sdk"
SDK_ROOT = Path("target/inputs") / HARDWARE_SDK
HARDWARE_PIN = Path("inputs/hardware-sdk.sha256")
SKILL_PIN = Path("simulation/inputs/skill-sdk.sha256")
SKILL_SDK = "onboard-skill-execution-sdk"
TASK_API = "onboard-task-api"


def cargo_graph(directory):
    return json.loads(subprocess.check_output([
        "cargo", "metadata", "--format-version", "1", "--locked", "--all-features",
        "--filter-platform", "aarch64-unknown-linux-gnu",
        "--filter-platform", "x86_64-unknown-linux-gnu",
    ], cwd=directory))


def archive_matches(source, stem, root):
    if not root.is_dir() or root.resolve() != root.absolute():
        return False

    expected = {}
    for member in source.getmembers():
        if not (member.isfile() or member.isdir()):
            return False
        name = Path(member.name).relative_to(stem)
        if name != Path("."):
            expected[name] = member if member.isfile() else None
        for parent in name.parents:
            if parent != Path("."):
                expected.setdefault(parent, None)

    live = {entry.relative_to(root): entry for entry in root.rglob("*")}
    if live.keys() != expected.keys():
        return False
    for name, entry in live.items():
        if entry.is_symlink():
            return False
        member = expected[name]
        if member is None:
            if not entry.is_dir():
                return False
        elif not entry.is_file() or entry.read_bytes() != source.extractfile(member).read():
            return False
    return True


def sdk_archives(pin):
    location = os.environ.get("ONBOARD_SDK_DIR")
    if not location or not Path(location).is_absolute():
        sys.exit("Set ONBOARD_SDK_DIR to the absolute path of the release SDK directory")
    archives = []
    for line in pin.read_text().splitlines():
        checksum, name = line.split()
        archive = Path(location) / name
        if Path(name).name != name or not archive.is_file():
            sys.exit(f"Missing release SDK: {name}")
        with archive.open("rb") as stream:
            if file_digest(stream, "sha256").hexdigest() != checksum:
                sys.exit(f"SDK archive digest mismatch: {name}")
        archives.append(archive)
    return archives


def prepare_sdk_archives(pin):
    archives = sdk_archives(pin)
    for archive in archives:
        prepare_archive(archive)
    return archives


def prepare_archive(archive):
    name, _ = archive.stem.rsplit("-", 1)
    parent = SDK_ROOT.parent.absolute()
    root = parent / name
    parent.mkdir(parents=True, exist_ok=True)
    if parent.resolve() != parent:
        sys.exit("The SDK input directory must not be a symlink")
    # Writers repair invalid inputs under one lock. Healthy trees stay in place
    # for Cargo readers, and the prepared replacement appears in one rename.
    with (parent / ".sdk.lock").open("a") as lock, tarfile.open(archive) as source:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if archive_matches(source, archive.stem, root):
            return
        with tempfile.TemporaryDirectory(dir=parent) as temporary:
            stage = Path(temporary)
            source.extractall(stage, filter="data")
            prepared = stage / archive.stem
            if not archive_matches(source, archive.stem, prepared):
                sys.exit(f"Prepared SDK differs from the verified archive: {archive}")
            if root.exists() or root.is_symlink():
                root.rename(stage / "previous")
            prepared.rename(root)


def prepare_reference(sdk_archive, product_archives, consumer):
    shutil.copytree("ci/consumer", consumer, dirs_exist_ok=True)
    packages = consumer / "packages"
    packages.mkdir()
    for directory in ("assembly", "board-control", "board-io"):
        crate = packages / directory
        shutil.copytree(Path(directory) / "src", crate / "src")
        shutil.copyfile(Path(directory) / "Cargo.toml", crate / "Cargo.toml")
    with (consumer / "Cargo.toml").open("a") as manifest:
        for section in re.split(r"(?m)(?=^\[)", Path("Cargo.toml").read_text()):
            if section.startswith(("[workspace.package]", "[workspace.dependencies]")):
                manifest.write("\n" + section)
    skill_archives = sdk_archives(SKILL_PIN)
    for archive in (sdk_archive, *skill_archives,
                    *sorted(product_archives.glob("onboard-robot-control-*.crate"))):
        with tarfile.open(archive) as source:
            manifest = source.extractfile(f"{archive.stem}/Cargo.toml")
            package = tomllib.loads(manifest.read().decode())["package"]
            directory = (
                "hardware-sdk" if archive == sdk_archive
                else package["name"].removeprefix("onboard-robot-control-")
            )
            source.extractall(packages, filter="data")
        (packages / archive.stem).rename(packages / directory)


def verify_archive(graph, name, label, archive, expected_root):
    expected_root = expected_root.absolute()
    manifests = [Path(package["manifest_path"]) for package in graph["packages"]
                 if package["name"] == name]
    if manifests != [expected_root / "Cargo.toml"]:
        sys.exit(f"Cargo must use the {label} from the verified archive")
    with tarfile.open(archive) as source:
        if not archive_matches(source, archive.stem, expected_root):
            sys.exit(f"Cargo {label} differs from the verified archive")


if sys.argv[1:] in (["--prepare-sdk"], ["--prepare-sdk", "--all"]):
    hardware = prepare_sdk_archives(HARDWARE_PIN)
    skill = prepare_sdk_archives(SKILL_PIN)
    print(*(hardware + skill if sys.argv[-1] == "--all" else hardware), sep="\n")
    sys.exit(0)

if sys.argv[1:2] == ["--prepare-reference"]:
    prepare_reference(*map(Path, sys.argv[2:]))
    sys.exit(0)

if sys.argv[1:2] == ["--reference"]:
    sdk_archive, runtime_archive, consumer = map(Path, sys.argv[2:])
    graph = cargo_graph(consumer)
    inputs = consumer / "packages"
    verify_archive(graph, HARDWARE_SDK, "Hardware Interface SDK", sdk_archive, inputs / "hardware-sdk")
    verify_archive(graph, "onboard-robot-control-runtime", "managed runtime host",
                   runtime_archive, inputs / "runtime")
    for archive in sdk_archives(SKILL_PIN):
        name = archive.stem.rsplit("-", 1)[0]
        verify_archive(graph, name, name, archive, inputs / name)
    manifests = [Path(package["manifest_path"]) for package in graph["packages"]
                 if package["name"] == "onboard-board-control"]
    if manifests != [inputs.absolute() / "board-control" / "Cargo.toml"]:
        sys.exit("The PTY reference assembly must use the local Control board driver")
    onboard_packages = {package["name"] for package in graph["packages"]
                       if package["name"].startswith("onboard-")}
    allowed = {path.name for path in consumer.joinpath("packages").iterdir()}
    # Reference inputs include scoped product archives and the three verified SDKs.
    allowed_onboard = {tomllib.loads((inputs / path / "Cargo.toml").read_text())["package"]["name"]
                       for path in allowed}
    if not onboard_packages <= allowed_onboard:
        sys.exit("The reference assembly uses an unselected first-party dependency")
    print("Cargo reference assembly inputs verified")
    sys.exit(0)

# M3 Part I excludes ROS from products, tools, test fixtures and native linking.
ros = re.compile(
    r"^(?:ros(?:1|2)?(?:[-_]|$)|ros(?:bag|core|cpp|graph|launch|lib|msg|pack|param|"
    r"py|rust|service|topic|wire|idl)|rcl(?:cpp|py|rs|c)?(?:[-_]|$)|r2r(?:[-_]|$)|"
    r"rmw(?:[-_]|$)|ament|catkin|colcon|fastdds|fastrtps|cyclonedds|tf2(?:[-_]|$)|.*_msgs$)"
)


def verify_host_inventory():
    for key in os.environ:
        if key.startswith(("ROS_", "AMENT_", "COLCON_")):
            sys.exit(f"ROS environment active during acceptance: {key}")
    for command in ("roscore", "ros2", "rospack", "catkin_make", "colcon"):
        if shutil.which(command):
            sys.exit(f"Acceptance toolchain includes {command}")
    if Path("/opt/ros").is_dir() and any(Path("/opt/ros").iterdir()):
        sys.exit("ROS distribution installed in acceptance environment")
    if shutil.which("dpkg-query"):
        # Debian also distributes ROS clients as native library and Python packages.
        # Some shared libraries have a SONAME suffix while their source uses the ROS name.
        inventory = subprocess.check_output(
            ["dpkg-query", "-W", "-f", "${binary:Package}\\t${source:Package}\\t${db:Status-Status}\\n"],
            text=True,
        )
        for row in inventory.splitlines():
            binary, source, status = row.split("\t")
            if status != "installed":
                continue
            for name in (binary.partition(":")[0], source):
                component = name.removeprefix("python3-").removeprefix("lib")
                if ros.search(component.replace("-", "_")) or ros.search(name):
                    sys.exit(f"Acceptance environment includes {binary} (source {source})")


if sys.argv[1:] == ["--inventory"]:
    verify_host_inventory()
    sys.exit(0)

for lock in (Path("Cargo.lock"), Path("ci/consumer/Cargo.lock")):
    packages = tomllib.loads(lock.read_text())["package"]
    excluded = [pkg["name"] for pkg in packages if ros.search(pkg["name"])]
    if excluded:
        sys.exit(f"{lock} contains excluded dependencies: {excluded}")
    print(f"{lock}: checked {len(packages)} packages")
verify_host_inventory()
archive = Path(sys.argv[1])

# Check Cargo's product graph, including declarations for inactive target features.
graph = cargo_graph(Path.cwd())
verify_archive(graph, HARDWARE_SDK, "Hardware Interface SDK", archive, SDK_ROOT)
for skill_archive in sdk_archives(SKILL_PIN):
    name = skill_archive.stem.rsplit("-", 1)[0]
    verify_archive(graph, name, name, skill_archive, SDK_ROOT.parent / name)
sdk = "onboard-robot-control-sdk"
core = "onboard-robot-control-core"
locomotion = "onboard-robot-control-locomotion"
runtime = "onboard-robot-control-runtime"
teaching = "onboard-robot-control-teaching"
assembly = "onboard-robot-control-assembly"
board_io = "onboard-robot-control-board-io"
inputs = {
    sdk: set(),
    core: {sdk, HARDWARE_SDK},
    runtime: {core, sdk, HARDWARE_SDK},
    "onboard-robot-control-operator": {sdk},
    teaching: {sdk},
    locomotion: {sdk, "ort", "ort-sys"},
    assembly: {locomotion, runtime, core, sdk, HARDWARE_SDK, SKILL_SDK, TASK_API, "ort", "ort-sys"},
    board_io: {HARDWARE_SDK},
    "onboard-board-control": {board_io, assembly, locomotion, runtime, teaching, core, sdk,
                              HARDWARE_SDK, SKILL_SDK, TASK_API, "ort", "ort-sys"},
    "onboard-gimbal-control": {board_io, runtime, core, sdk, HARDWARE_SDK},
}
packages = {package["id"]: package for package in graph["packages"]}
restricted_inputs = {"ort", "ort-sys"} | {
    package["name"] for package in packages.values()
    if "github.com/mimicverse/" in (package["repository"] or "")
}
edges = {node["id"]: node["dependencies"] for node in graph["resolve"]["nodes"]}
for member in graph["workspace_members"]:
    product = packages[member]["name"]
    pending = [member]
    seen = set()
    while pending:
        package_id = pending.pop()
        if package_id in seen:
            continue
        seen.add(package_id)
        for dependency in packages[package_id]["dependencies"]:
            name = dependency["name"]
            restricted = name.startswith("onboard-") or name in restricted_inputs
            if restricted and name not in inputs[product]:
                sys.exit(f"{product} product depends on forbidden package {name}")
        pending.extend(edges[package_id])
print("Cargo product dependency boundaries verified")
