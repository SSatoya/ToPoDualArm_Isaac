# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Pose command that tracks a tool center point rigidly attached to the body."""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from isaaclab.envs.mdp.commands.commands_cfg import UniformPoseCommandCfg
from isaaclab.envs.mdp.commands.pose_command import UniformPoseCommand
from isaaclab.utils import configclass
from isaaclab.utils.math import combine_frame_transforms, compute_pose_error, quat_apply

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv


class TcpPoseCommand(UniformPoseCommand):
    """Uniform pose command measuring a tool center point (TCP) rigidly attached to the body.

    The tracked point is the commanded body origin displaced by
    ``cfg.tool_offset_b``, expressed in the body frame -- the same convention as
    the ``L_tcp``/``R_tcp`` sites authored in the ToPoDualArm USD.  Target
    sampling, success thresholds, the ``position_error`` metric and the debug
    markers all operate on that point.
    """

    cfg: TcpPoseCommandCfg
    """Configuration for the tool-offset pose command."""

    def __init__(self, cfg: TcpPoseCommandCfg, env: ManagerBasedEnv):
        """Initialize the command generator with a constant tool offset."""
        super().__init__(cfg, env)
        self.tool_offset = torch.tensor(cfg.tool_offset_b, dtype=torch.float32, device=self.device)

    """
    Properties.
    """

    @property
    def tcp_pos_w(self) -> torch.Tensor:
        """World-frame position of the tool center point. Shape is (num_envs, 3)."""
        body_pos_w = self.robot.data.body_pos_w.torch[:, self.body_idx]
        body_quat_w = self.robot.data.body_quat_w.torch[:, self.body_idx]
        return body_pos_w + quat_apply(body_quat_w, self.tool_offset.expand(self.num_envs, 3))

    @property
    def tcp_pose_error(self) -> tuple[torch.Tensor, torch.Tensor]:
        """Translation and axis-angle error between the goal frame and the TCP.

        The returned tensors are expressed in the simulation world frame and have
        shape (num_envs, 3): the translation error [m] from the TCP to the goal
        position, and the rotation error [rad] from the TCP orientation to the goal
        orientation.  Reward, success and metrics all read this property so that
        they judge the same point and the same frame rotation.
        """
        # transform command from base frame to simulation world frame
        self.pose_command_w[:, :3], self.pose_command_w[:, 3:] = combine_frame_transforms(
            self.robot.data.root_pos_w.torch,
            self.robot.data.root_quat_w.torch,
            self.pose_command_b[:, :3],
            self.pose_command_b[:, 3:],
        )
        # compute the error at the tool center point
        return compute_pose_error(
            self.pose_command_w[:, :3],
            self.pose_command_w[:, 3:],
            self.tcp_pos_w,
            self.robot.data.body_quat_w.torch[:, self.body_idx],
        )

    """
    Implementation specific functions.
    """

    def _compute_error(self) -> tuple[torch.Tensor, torch.Tensor]:
        pos_error, rot_error = self.tcp_pose_error
        return torch.linalg.norm(pos_error, dim=-1), torch.linalg.norm(rot_error, dim=-1)

    def _debug_vis_callback(self, event):
        # check if robot is initialized
        if not self.robot.is_initialized:
            return
        # update the markers
        environment_ids = self._env.scene._ALL_INDICES
        # -- goal pose
        self.goal_pose_visualizer.visualize(
            self.pose_command_w[:, :3],
            self.pose_command_w[:, 3:],
            environment_ids=environment_ids,
        )
        # -- current tool center point (orientation inherited from the body frame)
        self.current_pose_visualizer.visualize(
            self.tcp_pos_w,
            self.robot.data.body_quat_w.torch[:, self.body_idx],
            environment_ids=environment_ids,
        )


@configclass
class TcpPoseCommandCfg(UniformPoseCommandCfg):
    """Uniform pose command that measures a tool center point (TCP).

    The TCP is a point rigidly attached to ``body_name`` through
    :attr:`tool_offset_b`.  The sampled target positions are interpreted as TCP
    goals in the robot root frame; success thresholds and metrics are evaluated
    at the TCP instead of the raw body origin.
    """

    class_type: type[TcpPoseCommand] | str = "{DIR}.commands:TcpPoseCommand"

    tool_offset_b: tuple[float, float, float] = (0.0, 0.0, 0.0)
    """Position of the TCP in the commanded body frame, in m.

    Defaults to the body origin, which reproduces :class:`UniformPoseCommand`.
    """
