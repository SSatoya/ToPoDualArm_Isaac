# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""ToPoDualArm reach environment configuration."""

import math

import isaaclab.envs.mdp as mdp
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass, replace

from isaaclab_tasks.utils import preset

from .....assets.robot import TOPO_DUAL_ARM_CFG
from ...reach_env_cfg import ReachEnvCfg, ReachPhysicsCfg

_ARM_JOINTS = ["L_joint[1-7]", "R_joint[1-7]"]
# The reachable end-effector frame is the last arm link; the L_tcp/R_tcp sites
# authored in the USD are fixed frames offset from it, so they are applied as
# constant tool offsets on the command terms (TcpPoseCommand).  The offsets are
# the URDF chain L_link7 -> (0, 0, -0.028) L_gripper_base -> (0.0173, 0,
# -0.0814/-0.0815) L_tcp/R_tcp, i.e. ~11 cm along the link7 -z (finger) axis.
_EE_BODIES = {"l": "L_link7", "r": "R_link7"}
_EE_TOOL_OFFSETS = {"l": (0.0173, 0.0, -0.1094), "r": (0.0173, 0.0, -0.1095)}


@configclass
class TopoDualArmReachEnvCfg(ReachEnvCfg):
    """Bimanual reach with joint-position control on the 14 arm axes."""

    def __post_init__(self) -> None:
        super().__post_init__()

        # robot asset (gains come from the asset config, USD stays untouched)
        self.scene.robot = replace(TOPO_DUAL_ARM_CFG, prim_path="{ENV_REGEX_NS}/Robot")
        self.scene.robot.spawn.variants["Physics"] = preset(
            default="physx",
            isaacsim_physx="physx",
            physx="physx",
            ovphysx="physx",
            newton_mjwarp="mujoco",
            newton_kamino="mujoco",
        )

        # physics backend: isaacsim_physx by default, Newton via CLI
        self.sim.physics = ReachPhysicsCfg()
        self.sim.physics.default = self.sim.physics.isaacsim_physx

        # end effectors: L is +Y, R is -Y in the robot root frame.
        # The target box is the former wrist box translated by the default-pose
        # TCP offset (default-pose TCP sits at ~x=0.03, y=+/-0.50, z=0.01 in
        # the root frame) and shifted forward (+x, the camera side) so goals
        # sit in front of the arms; y stays within reachable range.
        for side, y_range in (("l", (0.1, 0.3)), ("r", (-0.3, -0.1))):
            command = getattr(self.commands, f"ee_pose_{side}")
            command.body_name = _EE_BODIES[side]
            command.tool_offset_b = _EE_TOOL_OFFSETS[side]
            command.ranges.pos_x = (0.1, 0.35)
            command.ranges.pos_y = y_range
            command.ranges.pos_z = (0.1, 0.3)
            # goal frame orientation: rotate the world frame -90 deg about y, so the
            # goal axes read x+ -> world z+, y+ -> world y+, z+ -> world x-.  The yaw
            # range stays at zero here and is widened by the curriculum; keeping roll
            # and pitch fixed is what makes every sampled orientation reachable with
            # the two wrist joints.
            command.ranges.roll = (0.0, 0.0)
            command.ranges.pitch = (-math.pi / 2, -math.pi / 2)
            command.ranges.yaw = (0.0, 0.0)
            reward = getattr(self.rewards, f"ee_position_tracking_{side}")
            reward.params["asset_cfg"].body_names = [_EE_BODIES[side]]
            fine_reward = getattr(self.rewards, f"ee_position_fine_{side}")
            fine_reward.params["asset_cfg"].body_names = [_EE_BODIES[side]]

        # arm-only observations; gripper, mimic and neck joints are excluded
        for group in (self.observations.policy, self.observations.proprio):
            group.joint_pos.params["asset_cfg"].joint_names = _ARM_JOINTS
            group.joint_vel.params["asset_cfg"].joint_names = _ARM_JOINTS

        # action space excludes the gripper, mimic and neck joints
        self.actions.arm_action = mdp.JointPositionActionCfg(
            asset_name="robot",
            joint_names=_ARM_JOINTS,
            scale=0.5,
            use_default_offset=True,
        )

        # reset: small offsets around the zero default pose
        self.events.reset_robot_joints = replace(
            self.events.reset_robot_joints,
            func=mdp.reset_joints_by_offset,
            params={
                "asset_cfg": SceneEntityCfg("robot", joint_names=_ARM_JOINTS),
                "position_range": (-0.1, 0.1),
                "velocity_range": (0.0, 0.0),
            },
        )

        # penalties apply to the arm joints only
        self.rewards.joint_vel.params["asset_cfg"].joint_names = _ARM_JOINTS
