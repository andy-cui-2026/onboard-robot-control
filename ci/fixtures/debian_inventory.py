#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Run the acceptance check against installed and removed Debian packages."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile

with tempfile.TemporaryDirectory() as directory:
    for name, source, status, excluded in (
        ("libroscpp-dev", "ros-ros-comm", "installed", True),
        ("python3-rospy", None, "installed", True),
        ("libsensor-msgs-dev", "ros-common-msgs", "installed", True),
        ("test-message-library", "ros-ros-comm", "installed", True),
        ("python3-rospy", None, "config-files", False),
        ("libsqlite3-dev", "sqlite3", "installed", False),
    ):
        source_field = f"Source: {source}\n" if source else ""
        selection = "deinstall" if status == "config-files" else "install"
        Path(directory, "status").write_text(
            f"Package: {name}\n{source_field}Status: {selection} ok {status}\n"
            "Architecture: all\nVersion: 1\nMaintainer: Test <test@example.com>\n"
            "Description: isolated package inventory\n\n"
        )
        result = subprocess.run(
            [sys.executable, "ci/dependencies.py", "--inventory"], capture_output=True, text=True,
            env={**os.environ, "DPKG_ADMINDIR": directory},
        )
        if excluded:
            assert result.returncode == 1 and f"includes {name} (source " in result.stderr, result
        else:
            result.check_returncode()
