#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Package ARM64 libraries and the reference assembly from a prepared CI consumer."""

import argparse
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tarfile
import tempfile
import tomllib


TARGET = "aarch64-unknown-linux-gnu"
OPERATOR = "onboard-robot-control-operator"
PRODUCTS = ("onboard-robot-control-sdk", "onboard-robot-control-core",
            "onboard-robot-control-teaching", "onboard-robot-control-locomotion")


def digest(path):
    with path.open("rb") as source:
        return hashlib.file_digest(source, "sha256").hexdigest()


def tool(name):
    executable = shutil.which(name)
    if executable is None:
        raise argparse.ArgumentTypeError(f"Executable not found: {name}")
    return executable


def require_arm64(path):
    with path.open("rb") as elf:
        header = elf.read(20)
    if header[:6] != b"\x7fELF\x02\x01" or int.from_bytes(header[18:20], "little") != 183:
        raise RuntimeError(f"{path.name} is not a little-endian AArch64 ELF64 executable")


def kit(output, name, members):
    with tarfile.open(output / f"{name}-{TARGET}.tar", "w") as archive:
        for relative, source in sorted(members.items()):
            entry = tarfile.TarInfo(f"{name}/{relative}")
            entry.size = source.stat().st_size
            entry.mode = 0o755 if source.suffix == ".so" else 0o644
            with source.open("rb") as contents:
                archive.addfile(entry, contents)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("assembly", type=Path, help="prepared ci/consumer with packages and Cargo.lock")
    parser.add_argument("output", type=Path, help="new artifact directory")
    parser.add_argument("--cc", required=True, type=tool, help="ARM64 C compiler and executable linker")
    parser.add_argument("--ar", required=True, type=tool, help="archiver for target C objects")
    parser.add_argument("--sysroot", required=True, type=Path, help="target sysroot for C compilation and linking")
    args = parser.parse_args()
    assembly = args.assembly.resolve(strict=True)
    output = args.output.absolute()
    sysroot = args.sysroot.resolve(strict=True)
    if not sysroot.is_dir() or not (assembly / "Cargo.lock").is_file():
        parser.error("Expected a target sysroot and a prepared, locked consumer")
    if output.exists():
        parser.error(f"Output already exists: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)

    target_key = TARGET.replace("-", "_")
    env = dict(os.environ, CARGO_NET_OFFLINE="true", CARGO_INCREMENTAL="0", CC_SHELL_ESCAPED_FLAGS="1")
    env[f"CC_{target_key}"] = args.cc
    env[f"AR_{target_key}"] = args.ar
    cargo_home = Path(env.get("CARGO_HOME", Path.home() / ".cargo")).absolute()
    source_map = f"{assembly}=/rc-build"
    registry_map = f"{cargo_home / 'registry'}=/rc-registry"
    env["ROBOT_CONTROL_SOURCE_MAP"] = source_map
    env["ROBOT_CONTROL_REGISTRY_MAP"] = registry_map
    env["ROBOT_CONTROL_TARGET"] = TARGET
    env["ROBOT_CONTROL_SYSROOT"] = str(sysroot)
    env["RUSTC_WRAPPER"] = str(Path(__file__).resolve().with_name("remap_rustc.sh"))
    env[f"CFLAGS_{target_key}"] = shlex.join([
        f"--sysroot={sysroot}", f"-ffile-prefix-map={source_map}", f"-ffile-prefix-map={registry_map}",
    ])
    env[f"CARGO_TARGET_{target_key.upper()}_LINKER"] = args.cc
    # Cargo hashes target rustflags into crate names. Resolve local paths at
    # the compiler invocation so those paths do not change crate identities.
    env["CARGO_ENCODED_RUSTFLAGS"] = ""
    toolchain_file = Path(__file__).resolve().parents[1] / "rust-toolchain.toml"
    toolchain = tomllib.loads(toolchain_file.read_text())["toolchain"]["channel"]
    cargo = ["cargo", f"+{toolchain}"]
    locked = ["--locked", "--offline", "--target", TARGET]

    def run(*command, directory=assembly):
        return subprocess.check_output([*cargo, *command], cwd=directory, env=env, text=True)

    # Use Cargo's actual filenames. Other feature sets can share the same target directory.
    metadata = json.loads(run("metadata", "--locked", "--offline", "--format-version=1",
                              "--filter-platform", TARGET))
    target_dir = Path(metadata["target_directory"]) / TARGET
    # Cargo can build several versions of the same library for different products.
    packages = {(p["name"], f"v{p['version']}"): p for p in metadata["packages"]}
    if len(packages) != len(metadata["packages"]):
        raise RuntimeError("ARM64 package identities are ambiguous across Cargo sources")
    products = {p["name"]: p for p in packages.values() if p["name"] in PRODUCTS}
    messages = run("build", "--release", *locked, "--bin", "test-assembly", "--message-format=json-render-diagnostics")
    compiled = defaultdict(list)
    assembly_elf = None
    for line in messages.splitlines():
        obj = json.loads(line)
        if obj["reason"] != "compiler-artifact":
            continue
        if obj["target"]["name"] == "test-assembly" and obj["executable"]:
            assembly_elf = Path(obj["executable"])
        for filename in map(Path, obj["filenames"]):
            if filename.suffix == ".rlib" and filename.is_relative_to(target_dir):
                compiled[obj["package_id"]].append(("target", filename))
            if "proc-macro" in obj["target"]["kind"] and filename.suffix == ".so":
                compiled[obj["package_id"]].append(("host", filename))
    if assembly_elf is None:
        raise RuntimeError("Cargo did not report the reference assembly executable")
    require_arm64(assembly_elf)
    run("build", "--release", *locked, "-p", OPERATOR)
    operator = target_dir / "release" / OPERATOR
    require_arm64(operator)

    with tempfile.TemporaryDirectory(dir=output.parent) as temporary:
        stage = Path(temporary) / "artifacts"
        stage.mkdir()
        for name in PRODUCTS:
            tree = run("tree", *locked, "-p", name, "-e", "normal", "--prefix", "none", "--format", "{p}")
            dependencies = {tuple(line.split()[:2]) for line in tree.splitlines()}
            product = products[name]
            if not any(kind == "target" for kind, _ in compiled[product["id"]]):
                raise RuntimeError(f"Missing ARM64 product library: {name}")
            locations = {"LICENSE": Path(product["manifest_path"]).with_name("LICENSE")}
            for key in sorted(dependencies):
                dependency = packages[key]
                source = Path(dependency["manifest_path"]).parent
                for kind, file in compiled[dependency["id"]]:
                    locations[f"{kind}/{file.name}"] = file
                for file in source.iterdir():
                    if file.is_file() and file.name.startswith(("LICENSE", "COPYING", "NOTICE")):
                        locations[f"licenses/{source.name}/{file.name}"] = file
            kit(stage, name, locations)
        shutil.copy2(assembly_elf, stage / "test-assembly")
        shutil.copy2(operator, stage / OPERATOR)
        sums = [f"{digest(file)}  {file.name}\n" for file in sorted(stage.iterdir())]
        (stage / "SHA256SUMS").write_text("".join(sums))
        stage.rename(output)
    print((output / "SHA256SUMS").read_text(), end="")


if __name__ == "__main__":
    main()
