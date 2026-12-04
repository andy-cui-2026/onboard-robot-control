#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
cd "$(dirname "$0")/.."
arm64=()
if (( $# )); then
    if [[ $1 != --arm64 || $# -lt 2 ]]; then
        echo 'Usage: ci/check.sh [--arm64 OUTPUT --cc CC --ar AR --sysroot ROOT]' >&2
        exit 2
    fi
    shift
    arm64=("$@")
    arm64_output=$(realpath -m -- "${arm64[0]}")
    for directory in package verification; do
        reserved=$(realpath -m -- "target/$directory")
        if [[ $arm64_output/ == "$reserved/"* ]]; then
            echo 'ARM64 output must be outside target/package and target/verification.' >&2
            exit 2
        fi
    done
fi
source_changes=$(git status --porcelain)
if [[ -n $source_changes ]]; then
    echo 'Software verification requires a clean checkout.' >&2
    exit 2
fi
hardware_sdk=$(ci/prepare.sh)
python3 ci/dependencies.py "$hardware_sdk"
if command -v dpkg-query >/dev/null; then
    python3 ci/fixtures/debian_inventory.py
fi
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo test --workspace --locked
cargo build --locked --bin robot-control --bin hd1910-probe --bin gimbal-control
board_control=$(realpath "${CARGO_TARGET_DIR:-target}/debug/robot-control")
hd1910_probe=$(realpath "${CARGO_TARGET_DIR:-target}/debug/hd1910-probe")
gimbal_control=$(realpath "${CARGO_TARGET_DIR:-target}/debug/gimbal-control")
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
# Cargo identifies its temporary verification registry by path. Each candidate
# gets an isolated registry so repeated 0.1.0 development builds use these bytes.
cargo package --workspace --exclude onboard-board-control --exclude onboard-robot-control-assembly \
    --exclude onboard-gimbal-control --exclude onboard-robot-control-board-io \
    --locked --target-dir "$scratch/build"
python3 ci/dependencies.py --prepare-reference "$hardware_sdk" "$scratch/build/package" "$scratch"
python3 ci/dependencies.py --reference "$hardware_sdk" \
    "$scratch"/build/package/onboard-robot-control-runtime-*.crate "$scratch"
for package in sdk core runtime locomotion teaching operator; do
    cmp LICENSE "$scratch/packages/$package/LICENSE"
done
export CARGO_TARGET_DIR="$scratch/consumer-build"
(cd "$scratch" && cargo build --locked --offline)
python3 ci/fixtures/board_control.py "$CARGO_TARGET_DIR/debug" "$board_control" "$hd1910_probe"
operator="$CARGO_TARGET_DIR/release/onboard-robot-control-operator"
(cd "$scratch" && cargo build --release --locked --offline -p onboard-robot-control-operator)
python3 ci/fixtures/operator_adapter.py "$CARGO_TARGET_DIR/debug" "$operator"
python3 ci/fixtures/observations.py "$CARGO_TARGET_DIR/debug" "$operator"
cc -std=c11 -Wall -Wextra -Werror -shared -fPIC -O2 ci/fixtures/startup_ready.c -o "$scratch/startup-ready.so" -ldl
python3 ci/fixtures/managed_runtime.py "$CARGO_TARGET_DIR/debug" "$CARGO_TARGET_DIR/debug/managed-pty" "$operator" "$scratch/startup-ready.so" "$gimbal_control"
python3 ci/fixtures/jog.py "$CARGO_TARGET_DIR/debug" "$operator"
python3 ci/fixtures/joint_scope.py "$CARGO_TARGET_DIR/debug"
python3 ci/fixtures/scoped_reference.py "$CARGO_TARGET_DIR/debug"
unshare -Ur -m -- python3 ci/fixtures/g474.py "$CARGO_TARGET_DIR/debug" "$operator" "$gimbal_control"
python3 ci/fixtures/hand_teaching.py "$CARGO_TARGET_DIR/debug" "$operator"

for fixture in '17 shoulder discrete 0.125 1' '23 elbow tracking 0.25 1' '51 wrist tracking 0.25 0.5'; do
    read -r id joint mode limit gain <<< "$fixture"
    mkdir "$scratch/$joint"
    python3 ci/fixtures/hd1910_pty.py --ids "$id" --report "target/$joint-wire.json" -- \
        "$CARGO_TARGET_DIR/debug/test-assembly" exercise '{pty}' "$scratch/$joint" "$joint" "$mode" "$id" "$limit" "$gain"
    python3 - "target/$joint-wire.json" "$id" "$limit" "$gain" <<'PY'
import json, math, sys
wire = json.load(open(sys.argv[1]))
writes = [w for frame in wire["events"] for w in frame["writes"]]
print("Device register writes:", writes)
assert [(w["id"], w["register"], w["value"]) for w in writes] == [
    (int(sys.argv[2]), 42, 2048), (int(sys.argv[2]), 40, 1),
    (int(sys.argv[2]), 42, 2048 + round(float(sys.argv[3])*float(sys.argv[4])*4096/(2*math.pi))),
    (int(sys.argv[2]), 40, 0),
]
PY
done

mkdir "$scratch/skill-executions"
python3 ci/fixtures/hd1910_pty.py --ids 17 --report "$scratch/skill-wire.json" -- \
    "$CARGO_TARGET_DIR/debug/test-assembly" skill '{pty}' "$scratch/skill-executions" shoulder discrete 17 0.125 1
python3 - "$scratch/skill-wire.json" <<'PYTHON'
import json, sys
writes = [w for event in json.load(open(sys.argv[1]))["events"] for w in event["writes"]]
assert [(w["register"], w["value"]) for w in writes] == [(42, 2048), (40, 1), (40, 0)]
PYTHON

mkdir "$scratch/skill-rebind"
for action in skill-rebind-create skill-rebind-same skill-rebind-new; do
    python3 ci/fixtures/hd1910_pty.py --ids 17 --report "$scratch/$action.json" -- \
        "$CARGO_TARGET_DIR/debug/test-assembly" "$action" '{pty}' "$scratch/skill-rebind" elbow tracking 17 0.5 1
done
cp -R "$scratch/skill-rebind" "$scratch/skill-rebind-unsealed"
python3 - "$scratch/skill-rebind-unsealed/control.sqlite" <<'PYTHON'
import sqlite3, sys
with sqlite3.connect(sys.argv[1]) as ledger:
    assert ledger.execute("DELETE FROM slots WHERE offset=0").rowcount == 1
PYTHON
python3 ci/fixtures/hd1910_pty.py --ids 17 --report "$scratch/skill-rebind-unsealed.json" -- \
    "$CARGO_TARGET_DIR/debug/test-assembly" skill-rebind-unsealed '{pty}' \
    "$scratch/skill-rebind-unsealed" elbow tracking 17 0.5 1
python3 - "$scratch" <<'PYTHON'
import json, sys
from pathlib import Path
evidence = Path(sys.argv[1])
for action, expected in [
    ("skill-rebind-create", [(42, 2048), (40, 1), (42, 2129), (40, 0)]),
    ("skill-rebind-same", []),
    ("skill-rebind-new", []),
    ("skill-rebind-unsealed", []),
]:
    wire = json.loads((evidence / f"{action}.json").read_text())
    assert [(w["register"], w["value"]) for event in wire["events"] for w in event["writes"]] == expected
PYTHON

python3 ci/fixtures/restart.py "$CARGO_TARGET_DIR/debug"
cc -std=c11 -Wall -Wextra -Werror -shared -fPIC -O2 ci/fixtures/reference_wal.c -o "$scratch/reference-wal.so"
python3 ci/fixtures/reference_wal.py "$CARGO_TARGET_DIR/debug" "$scratch/reference-wal.so"
python3 ci/fixtures/preemption.py "$CARGO_TARGET_DIR/debug"
python3 ci/fixtures/control_grid.py "$CARGO_TARGET_DIR/debug"
python3 ci/fixtures/policy_fragments.py "$CARGO_TARGET_DIR/debug"
python3 ci/fixtures/teaching.py "$CARGO_TARGET_DIR/debug"
python3 ci/fixtures/walk.py "$CARGO_TARGET_DIR/debug"

publish=$(mktemp -d target/.check-output.XXXXXXXX)
trap 'rm -rf -- "$scratch" "$publish"' EXIT
mkdir "$publish/package" "$publish/verification"
cp "$scratch"/build/package/*.crate "$publish/package/"
cp "$operator" "$publish/verification/"

if (( ${#arm64[@]} )); then
    python3 ci/package_arm64.py "$scratch" "${arm64[@]}"
fi

for directory in package verification; do
    if [[ -e target/$directory || -L target/$directory ]]; then
        mv -T -- "target/$directory" "$publish/previous-$directory"
    fi
    mv -T -- "$publish/$directory" "target/$directory"
done
