<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Robot Control release-mode software latency baseline

**Source:** 67d7b36556866e904648c89cbdbe21591bc5ae72. The release build uses Rust 1.93.1 and the
external consumer lockfile. Both Robot Control crates were packaged independently from the fixed
source. The consumer installed those archives and the pinned Hardware Interface SDK and HD1910
backend crates. Product code has no timing hooks.

## Reproduce

The fixed [measurement tree](https://github.com/mimicverse/onboard-robot-control/tree/9972951ccd85bbbdd7a89e53aa6ea48187088194/ci/performance/baseline) contains the runner, inputs and published summary. Checkout that commit as the runner worktree before running the command below. The input repository supplied to the runner must contain the pinned measurement source.

Choose a new directory on local ext4 or the same filesystem. Install the pinned toolchain, cached
Cargo dependencies, ALSA development package and Python. Include the Cargo executable in PATH.
The production grant in this particular fixture is 90 seconds. Use 1,500 samples for parity.

```sh
ci/performance/baseline/run.sh /path/to/onboard-robot-control 67d7b36556866e904648c89cbdbe21591bc5ae72 /path/to/new-results 1500
```

The process writes the two raw sample sets, raw policy intervals, monotonic-window durations,
Linux process CPU ticks, registers and request frames observed on the PTY, and a summary with
nearest-rank p50, p99, p99.9 and maximum. A 1,500-observation p99.9 is the second-largest value.
Fixtures set all calibration, observations, scheduling and timing budgets. The 10 ms schedule is
a synthetic lab target. Device commands carry an independent 2 s deadline from the planned
submission instant so that ordinary latency and lateness are both visible.

## What was measured

A single client owns one qualified joint, acquires once, and sends HoldAndEnable once. Each
measurement follows 32 warm-up S0 references and 32 warm-up Queries. The client submits
1,500 alternating +0.125 and -0.125 rad tracking references to the SDK socket at absolute
CLOCK_MONOTONIC 10 ms slots. A second client issues 1,500 original-number lookups of the
recorded initial hold through another authenticated connection. In the serial run the Query
follows each Submit reply; in the concurrent run the second thread starts each Query from the
same scheduled slot as the corresponding Submit. Both variants check the hold receipt on every
Query, release the grant, and verify the PTY register trace. A delayed sender keeps the original
schedule. Missed cycles are counted per original slot, including scheduling backlog.

The Core, its actual full-synchronous SQLite store on local ext4, and the actual HD1910 Fleet
backend are in the assembly process. A Python PTY register-file emulator provides the device
traffic; transport and feedback still pass through the complete production backend. Axis timestamps
refer to evidence reported by the backend. No physical actuator, controller inference model or
physical closed loop participated. Those timings need the separately qualified installation.

Per-sample cuts are scheduled slot, client invocation, policy entry and exit, axis receipt
observation, and client return. Query invocation and return are captured concurrently. The
validating one-axis reference policy copies the candidate reference. The policy span excludes
the fixture's subsequent insertion into its preallocated timing array. Each composite interval
contains all intervening serialization, scheduling and device work. This probe cannot attribute
individual transport, lock, SQLite/flush or PTY-frame phases, and cannot time actual device adoption.
CPU is user plus system time of the combined benchmark clients, Core and backend during both query
and submit loops, from Linux process accounting, 100 ticks/s on this machine. The Python emulator
and setup/teardown are excluded. CPU percent is a fraction of one logical CPU. The two loads ran
in sequence on a shared Intel Core Ultra 7 356H x86-64 host. These samples do not establish a
hardware worst-case bound or a causal performance difference.

The historical tree contains `summary.json`. A rerun writes its own `serial/` and `concurrent/` raw sample directories. SDK SHA-256 is
`93ba703a6f559095b3b279cb4bb763b4cba58792bf3e944f2e63ed8d816b9e21`; Core SHA-256 is
`35614874185f87f2f39f6af09953aacd954c8b1b5b70cb86de5f46f155439e3d`. The approved
Hardware SDK and backend hashes are recorded in the source README and checked on packaging.

The standalone runner uses a private compiler temporary directory inside the selected output so
the bundled SQLite release build has space even when the host /tmp user quota is exhausted.
