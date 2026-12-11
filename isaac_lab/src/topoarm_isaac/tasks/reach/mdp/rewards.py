# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Reward terms for bimanual reach tracking a tool center point."""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from isaaclab.utils.math import combine_frame_transforms, quat_apply

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv
    from isaaclab.managers import SceneEntityCfg


def tcp_position_command_error(env: ManagerBasedRLEnv, command_name: str, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Penalize the tracking error of the tool center point using the L2 norm.

    Mirrors :func:`isaaclab.envs.mdp.position_command_error` but measures the
    body origin displaced by the command term's ``tool_offset`` (see
    :class:`TcpPoseCommand`).  Looking the offset up on the command term keeps
    reward, success and metrics evaluating the same point; for plain
    :class:`UniformPoseCommand` terms this reduces to the core term.
    """
    asset = env.scene[asset_cfg.name]
    command = env.command_manager.get_command(command_name)
    # obtain the desired position in the world frame
    des_pos_w, _ = combine_frame_transforms(asset.data.root_pos_w.torch, asset.data.root_quat_w.torch, command[:, :3])
    # current tool center point position in the world frame
    body_pos_w = asset.data.body_pos_w.torch[:, asset_cfg.body_ids][:, 0]  # type: ignore
    term = env.command_manager.get_term(command_name)
    offset = getattr(term, "tool_offset", None)
    if offset is not None:
        body_quat_w = asset.data.body_quat_w.torch[:, asset_cfg.body_ids][:, 0]  # type: ignore
        body_pos_w = body_pos_w + quat_apply(body_quat_w, offset.expand(body_pos_w.shape))
    return torch.linalg.norm(body_pos_w - des_pos_w, dim=-1)


def tcp_position_command_error_tanh(
    env: ManagerBasedRLEnv, std: float, command_name: str, asset_cfg: SceneEntityCfg
) -> torch.Tensor:
    """Reward tracking of the tool center point using the tanh kernel.

    The position error [m] is computed as in :func:`tcp_position_command_error`
    and mapped through a tanh kernel with standard deviation ``std`` [m],
    yielding a bounded reward in ``[0, 1)``.
    """
    distance = tcp_position_command_error(env, command_name, asset_cfg)
    return 1 - torch.tanh(distance / std)


def tcp_orientation_command_error(env: ManagerBasedRLEnv, command_name: str) -> torch.Tensor:
    """Penalize the tool center point orientation error using the L2 norm.

    The error is the axis-angle rotation [rad] from the TCP frame to the commanded
    goal frame.  Reading it from :attr:`TcpPoseCommand.tcp_pose_error` keeps this
    term, the success check and the reported metrics on the same reference frame.
    """
    command = env.command_manager.get_term(command_name)
    _, rot_error = command.tcp_pose_error  # type: ignore[attr-defined]
    return torch.linalg.norm(rot_error, dim=-1)


def tcp_orientation_command_error_tanh(env: ManagerBasedRLEnv, std: float, command_name: str) -> torch.Tensor:
    """Reward tracking of the tool center point orientation using the tanh kernel.

    The orientation error [rad] is computed as in
    :func:`tcp_orientation_command_error` and mapped through a tanh kernel with
    standard deviation ``std`` [rad], yielding a bounded reward in ``[0, 1)``.
    """
    distance = tcp_orientation_command_error(env, command_name)
    return 1 - torch.tanh(distance / std)
