#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Build the Linux simulation Control provider and its installed runtime files."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
import tarfile
from tempfile import TemporaryDirectory
import tomllib


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "simulation/control/Cargo.toml"
# A caller's Git environment can redirect Git away from the files being built.
CHECKOUT_ENV = {name: value for name, value in os.environ.items() if not name.startswith("GIT_")}
SDK_REPOSITORY = "mimicverse/onboard-robot-control"
ORIGIN_PREFIXES = ("https://github.com/", "ssh://git@github.com/", "git@github.com:")
ROLE = "onboard-simulation-control"
TARGET = "x86_64-unknown-linux-gnu"
PLATFORM = "linux-x86_64"
RUNTIME = Path("simulation/mujoco")
MODULES = ("gimbal", "plant", "scene_assets", "world")
REQUIREMENTS = RUNTIME / "requirements-linux-x86_64-cp312.txt"


def output(*args, env=None):
    return subprocess.check_output(args, cwd=ROOT, env=env, text=True).strip()


def git(*args):
    return subprocess.check_output(
        ["git", "--no-replace-objects", *args], cwd=ROOT, env=CHECKOUT_ENV,
        text=True, stderr=subprocess.PIPE,
    )


def checkout():
    if Path(git("rev-parse", "--show-toplevel").removesuffix("\n")).resolve() != ROOT:
        raise ValueError("Simulation Control supply must run from the root of its Git checkout")
    if git("status", "--porcelain"):
        raise ValueError("Simulation Control supply requires a clean checkout")
    try:
        origins = git("config", "--local", "--null", "--get-all", "remote.origin.url").split("\0")
    except subprocess.CalledProcessError:
        raise ValueError("Simulation Control supply requires one configured origin URL") from None
    if len(origins) != 2 or origins[1]:
        raise ValueError("Simulation Control supply requires one configured origin URL")
    origin = origins[0]
    repository = next(
        (origin.removeprefix(prefix).removesuffix(".git")
         for prefix in ORIGIN_PREFIXES if origin.startswith(prefix)), "",
    )
    if repository != SDK_REPOSITORY:
        raise ValueError("Simulation Control origin must be a recognized Robot Control GitHub repository")
    commit, tree = git("rev-parse", "HEAD", "HEAD^{tree}").splitlines()
    return {"repository": repository, "source_commit": commit, "source_tree": tree}


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def save(file, data):
    file.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")


def sdk_pin(archive, workspace=False):
    with tarfile.open(archive) as package:
        prefix = archive.stem
        manifest = tomllib.loads(package.extractfile(f"{prefix}/Cargo.toml").read().decode())["package"]
        if manifest["name"] == "onboard-hardware-sdk" and not workspace:
            if archive.name != f'{manifest["name"]}-{manifest["version"]}.crate':
                raise ValueError("Hardware SDK filename differs from its manifest")
            return manifest["name"], {"version": manifest["version"], "sha256": digest(archive)}
        vcs = json.load(package.extractfile(f"{prefix}/.cargo_vcs_info.json"))
        if vcs["git"].get("dirty"):
            raise ValueError(f"SDK was built from a dirty checkout: {archive}")
        if workspace:
            members = {
                member.name.removeprefix(f"{prefix}/"): member for member in package.getmembers()
                if member.isfile() and member.name.startswith(f"{prefix}/")
            }
            tracked = git("ls-files", "sdk").splitlines()
            expected = {Path(file).relative_to("sdk").as_posix(): ROOT / file for file in tracked}
            expected["Cargo.toml.orig"] = expected.pop("Cargo.toml")
            expected["LICENSE"] = ROOT / "LICENSE"
            for name, local in expected.items():
                if name not in members or package.extractfile(members[name]).read() != local.read_bytes():
                    raise ValueError(f"Published Control SDK differs from workspace: {name}")
            if any(name.startswith(("src/", "tests/")) and name not in expected for name in members):
                raise ValueError("Published Control SDK contains additional source files")
    return manifest["name"], {
        "repository": manifest["repository"].removeprefix("https://github.com/"),
        "source_commit": vcs["git"]["sha1"],
        "sha256": digest(archive),
        "version": manifest["version"],
    }


def build(args):
    identity = checkout()
    implementation, version, magic = output(
        args.python, "-I", "-c",
        "import importlib.util, sys; "
        "print(sys.implementation.name, sys.version.split()[0], importlib.util.MAGIC_NUMBER.hex())",
    ).split()
    if (implementation != "cpython" or not version.startswith("3.12.")
            or os.uname().sysname != "Linux" or os.uname().machine != "x86_64"):
        raise ValueError("Simulation Control supply requires Linux x86-64 CPython 3.12")
    archives = output("ci/prepare.sh", "--all").splitlines()
    pins = dict(sdk_pin(ROOT / archive) for archive in archives)
    sdk_name, control = sdk_pin(args.control_sdk, workspace=True)
    if sdk_name != "onboard-robot-control-sdk" or control["repository"] != SDK_REPOSITORY:
        raise ValueError("The published Control SDK must come from Robot Control")
    pins[sdk_name] = control
    env = CHECKOUT_ENV | {
        "PYO3_PYTHON": str(args.python),
        "CARGO_INCREMENTAL": "0",
        "CARGO_NET_OFFLINE": "true",
        "CARGO_TARGET_DIR": str(args.target_dir),
        "ROBOT_CONTROL_TARGET": TARGET,
        "ROBOT_CONTROL_SOURCE_MAP": f"{ROOT}=/robot-control",
        "ROBOT_CONTROL_REGISTRY_MAP": f"{Path(os.environ.get('CARGO_HOME') or Path.home() / '.cargo').resolve() / 'registry'}=/cargo-registry",
        "RUSTC_WRAPPER": str(ROOT / "ci/remap_rustc.sh"),
    }
    cargo = ("--locked", "--offline", "--target", TARGET, "--manifest-path", MANIFEST)
    graph = output("cargo", "tree", *cargo, "-e", "normal,build", "--prefix", "none",
                   "--format", "{p}", env=env)
    graph_packages = {line.split()[0] for line in graph.splitlines()}
    internal = {ROLE, *("onboard-robot-control-" + name for name in ("assembly", "core", "locomotion", "runtime"))}
    if {name for name in graph_packages if name.startswith("onboard-")} != pins.keys() | internal:
        raise ValueError("Unexpected first-party Simulation Control dependency")
    subprocess.run(["cargo", "build", *cargo, "--release", "--bin", ROLE], cwd=ROOT, env=env, check=True)
    if checkout() != identity:
        raise ValueError("Simulation Control source changed during the build")

    with TemporaryDirectory(prefix="simulation-control-", dir=args.destination.parent) as directory:
        staged = Path(directory) / ROLE
        binaries = staged / "bin"
        binaries.mkdir(parents=True)
        binary = binaries / ROLE
        shutil.copy2(args.target_dir / TARGET / "release" / ROLE, binary)
        abi = output("readelf", "-h", "-l", "-d", "--version-info", binary)
        if "Advanced Micro Devices X86-64" not in abi or "ELF64" not in abi or "[libpython3.12.so.1.0]" not in abi:
            raise ValueError("Unexpected Simulation Control ELF or CPython ABI")
        if "(RPATH)" in abi or "(RUNPATH)" in abi:
            raise ValueError("Simulation Control ELF must use the installed Python library path")
        (staged / RUNTIME).mkdir(parents=True)
        sources = [RUNTIME / f"{module}.py" for module in MODULES]
        for source in sources:
            shutil.copyfile(ROOT / source, staged / source)
        subprocess.run([args.python, "-I", "-B", "-m", "compileall", "-b", "-f", "-q",
                        "--invalidation-mode", "unchecked-hash", "-s", staged, "-p", "/onboard",
                        *(staged / source for source in sources)], check=True)
        for source in sources:
            (staged / source).unlink()
        shutil.copyfile(ROOT / REQUIREMENTS, staged / REQUIREMENTS)
        runtime = [source.with_suffix(".pyc") for source in sources] + [REQUIREMENTS]
        runtime_files = {file.as_posix(): digest(staged / file) for file in runtime}
        shutil.copyfile(ROOT / "LICENSE", staged / "LICENSE")
        subprocess.run([args.python, "-m", "pip", "--isolated", "--disable-pip-version-check",
                        "download", "--no-index", "--no-cache-dir", "--find-links", args.wheelhouse,
                        "--only-binary=:all:", "--require-hashes", "-r", staged / REQUIREMENTS,
                        "--dest", staged / "wheelhouse"],
                       env=env | {"PIP_CONFIG_FILE": os.devnull}, check=True)
        package_version = tomllib.loads(MANIFEST.read_text())["package"]["version"]
        build_record = binaries / "build.json"
        graph_file = staged / "cargo-tree.txt"
        graph_file.write_text(graph.replace(str(ROOT), "/robot-control") + "\n")
        (staged / "readelf.txt").write_text(abi + "\n")
        artifact = digest(binary)
        save(build_record, identity | {
            "schema_version": 1, "role": ROLE, "target": TARGET, "version": package_version,
            "python": {"version": version, "bytecode_magic": magic}, "artifact_sha256": artifact, "archives": pins,
            "runtime_files": runtime_files,
            "wheel_sha256": {file.name: digest(file) for file in sorted((staged / "wheelhouse").glob("*.whl"))},
            "cargo_lock_sha256": digest(MANIFEST.with_name("Cargo.lock")),
            "cargo_tree_sha256": digest(graph_file),
            "rust_toolchain_sha256": digest(ROOT / "rust-toolchain.toml"),
        })
        evidence = digest(build_record)
        save(staged / "control-build-record.json", {"schema_version": 2, "records": [identity | {
            "role": ROLE, "platform": PLATFORM, "version": package_version, "contract_version": "1",
            "sha256": artifact, "evidence_sha256": evidence,
            "sdk_inputs": sorted(pin["sha256"] for pin in pins.values()),
        }]})
        save(staged / "control-material.json", identity | {
            "sha256": artifact, "source_build_record_sha256": evidence,
        })
        files = sorted(file for file in staged.rglob("*") if file.is_file())
        (staged / "SHA256SUMS").write_text("".join(
            f"{digest(file)}  {file.relative_to(staged).as_posix()}\n" for file in files
        ))
        if checkout() != identity or args.destination.exists():
            raise ValueError("Source or destination changed while staging Simulation Control")
        staged.rename(args.destination)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("python", "wheelhouse", "control-sdk", "target-dir", "destination"):
        parser.add_argument(f"--{name}", type=lambda path: Path(path).absolute(), required=True)
    try:
        args = parser.parse_args()
        if args.destination.exists():
            raise ValueError("Simulation Control output must not already exist")
        build(args)
    except (OSError, KeyError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"{error}\n")
