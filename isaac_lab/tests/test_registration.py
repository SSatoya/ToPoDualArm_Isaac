# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Tests for the project's task registrations."""

import gymnasium as gym
import pytest

import topoarm_isaac.tasks  # noqa: F401

pytestmark = [pytest.mark.unit, pytest.mark.kitless]


def test_task_registrations():
    """The project tasks must expose valid environment and agent entry points."""
    expected = {
        "TopoDualArmIsaac-Reach": {
            "entry_point": "isaaclab.envs:ManagerBasedRLEnv",
            "env_cfg_entry_point": (
                "topoarm_isaac.tasks.reach.config.topodualarm.topodualarm_reach_env_cfg:TopoDualArmReachEnvCfg"
            ),
            "default_agent": "rsl_rl",
        },
    }

    for task_id, expected_values in expected.items():
        spec = gym.spec(task_id)
        assert spec.entry_point == expected_values["entry_point"]
        assert spec.kwargs["env_cfg_entry_point"] == expected_values["env_cfg_entry_point"]
        if "default_agent" in expected_values:
            assert spec.kwargs["default_agent"] == expected_values["default_agent"]


def test_removed_placeholder_registration():
    """The former Cartpole placeholder task must not be registered anymore."""
    assert "TopoarmIsaac-Manipulation-Topodualarm" not in gym.registry
