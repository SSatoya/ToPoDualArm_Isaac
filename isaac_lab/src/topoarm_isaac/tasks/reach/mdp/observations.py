# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Observation terms for bimanual reach."""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def tcp_orientation_error(env: ManagerBasedRLEnv, command_name: str) -> torch.Tensor:
    """Return the TCP orientation error as an axis-angle vector.

    The tensor has shape (num_envs, 3) and is expressed in the simulation world
    frame: its direction is the rotation axis carrying the TCP orientation onto the
    goal orientation and its norm is the angle in rad.  Feeding the vector, rather
    than only its norm, tells the policy *which way* to rotate; the scalar penalty
    :func:`mdp.tcp_orientation_command_error` cannot express that.

    Args:
        env: The environment.
        command_name: Name of the :class:`~topoarm_isaac.tasks.reach.mdp.TcpPoseCommand`
            term providing the goal.

    Returns:
        Axis-angle orientation error of shape (num_envs, 3).
    """
    command = env.command_manager.get_term(command_name)
    _, rot_error = command.tcp_pose_error  # type: ignore[attr-defined]
    return rot_error
