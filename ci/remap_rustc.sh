#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

set -euo pipefail

# A Cargo cross-build applies target rustflags only to target units. The
# wrapper applies the same source maps to host macros and target libraries.
link_flags=()
for arg in "$@"; do
    if [[ $arg == "$ROBOT_CONTROL_TARGET" || $arg == "--target=$ROBOT_CONTROL_TARGET" ]]; then
        if [[ -n ${ROBOT_CONTROL_SYSROOT:-} ]]; then
            link_flags+=("-Clink-arg=--sysroot=$ROBOT_CONTROL_SYSROOT")
        fi
        break
    fi
done
exec "$@" --remap-path-prefix="$ROBOT_CONTROL_SOURCE_MAP" \
    --remap-path-prefix="$ROBOT_CONTROL_REGISTRY_MAP" "${link_flags[@]}"
