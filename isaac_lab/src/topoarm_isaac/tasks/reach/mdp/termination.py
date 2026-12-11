# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Termination terms for bimanual reach."""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def both_pose_commands_success(env: ManagerBasedRLEnv, command_names: list[str]) -> torch.Tensor:
    """Return true only when *every* listed pose command meets its success thresholds.

    This lets a bimanual environment terminate (and emit the success reward) only
    after both end effectors have reached their commanded poses.
    """
    success: torch.Tensor | None = None
    for name in command_names:
        command = env.command_manager.get_term(name)
        current = command.compute_success()
        success = current if success is None else torch.logical_and(success, current)
    if success is None:
        raise ValueError("'command_names' must contain at least one command term.")
    return success
