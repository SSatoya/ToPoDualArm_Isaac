# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Shared pytest fixtures.

Simulator tests need the Kit application running inside the pytest process.
Start it once per session when ``RUN_SIM_TESTS=1``; kitless unit tests keep
running with plain ``pytest``.
"""

import os

import pytest


@pytest.fixture(scope="session", autouse=True)
def _isaac_app():
    """Boot the Isaac Sim application once for simulator-backed tests."""
    if os.environ.get("RUN_SIM_TESTS") != "1":
        yield
        return

    import warp as wp

    wp.config.enable_backward = False

    from isaaclab.app import AppLauncher

    AppLauncher(headless=True)
    # The Kit runtime segfaults when closed from inside pytest; leave shutdown
    # to the process exit (the wrapper script handles it).
    yield
