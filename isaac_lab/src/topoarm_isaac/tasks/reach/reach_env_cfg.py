# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Base configuration for end-effector reach environments.

Robot-specific settings (action joint groups, EE body names, workspace and
physics tuning) live under ``config/<robot>/``.  This module only contains the
structure that is shared by every reach task.
"""

import math
from dataclasses import MISSING

import isaaclab.envs.mdp as mdp
import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import ActionTermCfg as ActionTerm
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.physics import PhysxAutoCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass
from isaaclab.utils.noise import UniformNoiseCfg as Unoise
from isaaclab.visualizers import VisualizerCfg
from isaaclab_newton.physics import KaminoPADMMSolverCfg, MJWarpSolverCfg, NewtonCfg
from isaaclab_ov.physics import OvPhysxCfg
from isaaclab_physx.physics import PhysxCfg

from isaaclab_tasks.utils import PresetCfg

from . import mdp as reach_mdp

##
# Physics backend presets
##


@configclass
class ReachPhysicsCfg(PresetCfg):
    """Physics backend presets shared by the reach environments.

    ``isaacsim_physx`` is the default backend for training; the Newton backends
    are kept available through the ``physics=`` CLI override.

    ``gpu_max_rigid_patch_count`` is raised well above the default 163840 because the
    4096-env scene overflows it (``PhysX error: Patch buffer overflow detected,
    please increase its size to at least N ...``), which silently drops contact
    data and leads to NaN divergence during training.  Observed demand grows to
    ~78 patches/env once the policy explores, i.e. ~320k for 4096 envs; the
    default 163840 = 40/env is far too small.  If the number in the error keeps
    growing with a larger env count, raise this value accordingly.
    """

    isaacsim_physx: PhysxCfg = PhysxCfg(gpu_max_rigid_patch_count=1048576)
    ovphysx: OvPhysxCfg = OvPhysxCfg()
    physx: PhysxAutoCfg = PhysxAutoCfg(isaacsim_physx=isaacsim_physx, ovphysx=ovphysx)
    newton_mjwarp: NewtonCfg = NewtonCfg(
        solver_cfg=MJWarpSolverCfg(
            njmax=100,
            nconmax=40,
            cone="pyramidal",
            impratio=1,
            integrator="implicitfast",
            update_data_interval=2,
        ),
        num_substeps=2,
        debug_mode=False,
        use_cuda_graph=True,
    )
    newton_kamino: NewtonCfg = NewtonCfg(
        solver_cfg=KaminoPADMMSolverCfg(sparse_jacobian=True),
        debug_mode=False,
        use_cuda_graph=True,
    )
    default: NewtonCfg = newton_mjwarp


##
# Scene definition
##


@configclass
class ReachSceneCfg(InteractiveSceneCfg):
    """Scene with a robot and a ground plane."""

    ground = AssetBaseCfg(
        prim_path="/World/ground",
        spawn=sim_utils.GroundPlaneCfg(size=(100.0, 100.0)),
    )
    robot: ArticulationCfg = MISSING
    dome_light = AssetBaseCfg(
        prim_path="/World/DomeLight",
        spawn=sim_utils.DomeLightCfg(color=(0.9, 0.9, 0.9), intensity=500.0),
    )


##
# MDP settings
##


@configclass
class CommandsCfg:
    """End-effector pose commands.

    Each arm owns one command term.  Robot configs fill in ``body_name``, the
    ``tool_offset_b`` pointing at the tool center point, the workspace ranges and
    the goal orientation ranges.  The latter are configured as a single constant
    orientation and start rotating only when the curriculum widens
    :attr:`ranges.yaw` (see :class:`CurriculumCfg`), which is also what makes the
    success check depend on orientation.
    """

    ee_pose_l = reach_mdp.TcpPoseCommandCfg(
        asset_name="robot",
        body_name=MISSING,
        resampling_time_range=(4.0, 4.0),
        debug_vis=True,
        position_success_threshold=0.05,
        # the curriculum turns the orientation threshold on once the goal starts rotating
        orientation_success_threshold=None,
        ranges=mdp.UniformPoseCommandCfg.Ranges(
            pos_x=(-0.15, 0.25),
            pos_y=(-0.3, 0.3),
            pos_z=(0.05, 0.45),
            roll=(0.0, 0.0),
            pitch=(0.0, 0.0),
            yaw=(0.0, 0.0),
        ),
    )
    ee_pose_r = reach_mdp.TcpPoseCommandCfg(
        asset_name="robot",
        body_name=MISSING,
        resampling_time_range=(4.0, 4.0),
        debug_vis=True,
        position_success_threshold=0.05,
        # the curriculum turns the orientation threshold on once the goal starts rotating
        orientation_success_threshold=None,
        ranges=mdp.UniformPoseCommandCfg.Ranges(
            pos_x=(-0.15, 0.25),
            pos_y=(-0.3, 0.3),
            pos_z=(0.05, 0.45),
            roll=(0.0, 0.0),
            pitch=(0.0, 0.0),
            yaw=(0.0, 0.0),
        ),
    )


@configclass
class ActionsCfg:
    """Action specifications for the MDP."""

    arm_action: ActionTerm = MISSING


@configclass
class ObservationsCfg:
    """Observation specifications for the MDP."""

    @configclass
    class PolicyCfg(ObsGroup):
        """Observations consumed by the policy."""

        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=MISSING)},
            noise=Unoise(n_min=-0.01, n_max=0.01),
        )
        joint_vel = ObsTerm(
            func=mdp.joint_vel_rel,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=MISSING)},
            noise=Unoise(n_min=-0.01, n_max=0.01),
        )
        ee_pose_l_command = ObsTerm(func=mdp.generated_commands, params={"command_name": "ee_pose_l"})
        ee_pose_r_command = ObsTerm(func=mdp.generated_commands, params={"command_name": "ee_pose_r"})
        # axis-angle rotation from the TCP orientation onto the goal orientation.  It carries no
        # information while the goal orientation is constant and becomes the driving signal for
        # the orientation phase of the curriculum (see ``CurriculumCfg``).
        ee_orientation_error_l = ObsTerm(func=reach_mdp.tcp_orientation_error, params={"command_name": "ee_pose_l"})
        ee_orientation_error_r = ObsTerm(func=reach_mdp.tcp_orientation_error, params={"command_name": "ee_pose_r"})
        actions = ObsTerm(func=mdp.last_action)

        def __post_init__(self) -> None:
            self.enable_corruption = True
            self.concatenate_terms = True

    @configclass
    class ProprioCfg(ObsGroup):
        """Noise-free robot state; camera observations can be added later."""

        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=MISSING)},
        )
        joint_vel = ObsTerm(
            func=mdp.joint_vel_rel,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=MISSING)},
        )

        def __post_init__(self) -> None:
            self.enable_corruption = False
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()
    proprio: ProprioCfg = ProprioCfg()


@configclass
class EventCfg:
    """Configuration for events."""

    reset_robot_joints = EventTerm(
        func=mdp.reset_joints_by_scale,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=MISSING),
            "position_range": (0.5, 1.5),
            "velocity_range": (0.0, 0.0),
        },
    )


@configclass
class RewardsCfg:
    """Reward terms for the MDP.

    The coarse negative distance term guides the arms globally, while the
    bounded tanh term (ROBOTIS cyclo_lab-style, Apache-2.0) provides a dense
    positive gradient near the target so that "do not move" is never optimal.
    Both measure the tool center point configured on the command term, keeping
    reward and success consistent. An action-magnitude penalty is deliberately
    absent: with a default-offset joint-position action it would punish reaching
    targets far from the zero pose.

    The orientation terms mirror the position terms for the TCP rotation and are
    configured with weight ``0.0``: the curriculum raises them while it widens the
    sampled goal yaw, so training starts as a pure position task.
    """

    # task terms
    ee_position_tracking_l = RewTerm(
        func=reach_mdp.tcp_position_command_error,
        weight=-0.2,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=MISSING), "command_name": "ee_pose_l"},
    )
    ee_position_fine_l = RewTerm(
        func=reach_mdp.tcp_position_command_error_tanh,
        weight=0.12,
        params={"std": 0.1, "asset_cfg": SceneEntityCfg("robot", body_names=MISSING), "command_name": "ee_pose_l"},
    )
    ee_position_tracking_r = RewTerm(
        func=reach_mdp.tcp_position_command_error,
        weight=-0.2,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=MISSING), "command_name": "ee_pose_r"},
    )
    ee_position_fine_r = RewTerm(
        func=reach_mdp.tcp_position_command_error_tanh,
        weight=0.12,
        params={"std": 0.1, "asset_cfg": SceneEntityCfg("robot", body_names=MISSING), "command_name": "ee_pose_r"},
    )
    ee_orientation_l = RewTerm(
        func=reach_mdp.tcp_orientation_command_error,
        weight=0.0,
        params={"command_name": "ee_pose_l"},
    )
    ee_orientation_fine_l = RewTerm(
        func=reach_mdp.tcp_orientation_command_error_tanh,
        weight=0.0,
        params={"std": 0.35, "command_name": "ee_pose_l"},
    )
    ee_orientation_r = RewTerm(
        func=reach_mdp.tcp_orientation_command_error,
        weight=0.0,
        params={"command_name": "ee_pose_r"},
    )
    ee_orientation_fine_r = RewTerm(
        func=reach_mdp.tcp_orientation_command_error_tanh,
        weight=0.0,
        params={"std": 0.35, "command_name": "ee_pose_r"},
    )
    success = RewTerm(func=mdp.is_terminated_term, weight=10.0, params={"term_keys": ["success"]})

    # control and physical motion penalties
    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-0.0001)
    joint_vel = RewTerm(
        func=mdp.joint_vel_l2,
        weight=-0.0001,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=MISSING)},
    )


@configclass
class TerminationsCfg:
    """Termination terms for the MDP."""

    success = DoneTerm(
        func=reach_mdp.both_pose_commands_success,
        params={"command_names": ["ee_pose_l", "ee_pose_r"]},
    )
    time_out = DoneTerm(func=mdp.time_out, time_out=True)


@configclass
class CurriculumCfg:
    """Curriculum terms for the MDP.

    ``modify_reward_weight`` replaces the weight once ``common_step_counter``
    passes ``num_steps``; the counter increases once per interaction step (not
    per environment), so 1000 steps is about 40 training iterations.  The
    switch keeps the action std from growing without bound under the entropy
    bonus (which otherwise drives PhysX into NaN divergence) but is deliberately
    milder than the cyclo_lab reference (-0.005 / -0.001): on this robot those
    weights slow the reaching task down too much.

    TCP orientation is layered on in three further phases (iteration numbers
    assume ``num_steps_per_env=24`` of the rsl_rl setup): from 300 to 600 the
    sampled goal yaw and the orientation reward weights grow together, from 600
    to 750 the yaw range continues to ±pi/2, and from 600 on an orientation
    threshold is required for success and tightened to 0.35 rad (20 deg) by
    iteration 1000.  The yaw ramp pauses at ±30 deg -- the range the two wrist
    joints handle comfortably -- before it continues, and it stops at ±90 deg:
    the first full run opened the yaw to ±pi and success collapsed from 0.88 to
    ~0.4 there, dragging position tracking down with it (a full roll about the
    approach axis is what the 2-DoF wrist cannot cover).  One term owns the
    whole ramp so that a later phase cannot overwrite an earlier one.
    """

    action_rate = CurrTerm(
        func=mdp.modify_reward_weight, params={"term_name": "action_rate", "weight": -0.001, "num_steps": 1000}
    )
    joint_vel = CurrTerm(
        func=mdp.modify_reward_weight, params={"term_name": "joint_vel", "weight": -0.00025, "num_steps": 1000}
    )

    goal_yaw = CurrTerm(
        func=reach_mdp.goal_yaw_range,
        params={
            "command_names": ["ee_pose_l", "ee_pose_r"],
            # hold a fixed orientation while the position task converges, then open the
            # +/-30 deg the two wrist joints handle; cap at +/-90 deg -- a full rotation
            # made success (and with it position tracking) collapse in the first run
            "waypoints": [(0.0, 0.0), (300.0, 0.0), (600.0, math.pi / 6), (750.0, math.pi / 2)],
        },
    )
    orientation_weight = CurrTerm(
        func=reach_mdp.reward_weight_ramp,
        params={
            "term_weights": {
                "ee_orientation_l": (0.0, -0.05),
                "ee_orientation_fine_l": (0.0, 0.05),
                "ee_orientation_r": (0.0, -0.05),
                "ee_orientation_fine_r": (0.0, 0.05),
            },
            "start_iteration": 300.0,
            "end_iteration": 600.0,
        },
    )
    orientation_success = CurrTerm(
        func=reach_mdp.orientation_success_threshold,
        params={
            "command_names": ["ee_pose_l", "ee_pose_r"],
            "enable_iteration": 600.0,
            "start_threshold": 0.7,
            "end_threshold": 0.35,
            "end_iteration": 1000.0,
        },
    )


##
# Environment configuration
##


@configclass
class ReachEnvCfg(ManagerBasedRLEnvCfg):
    """Base reach environment; robot-specific configs subclass this."""

    scene: ReachSceneCfg = ReachSceneCfg(num_envs=4096, env_spacing=2.5)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    curriculum: CurriculumCfg = CurriculumCfg()

    def __post_init__(self) -> None:
        """Post initialization."""
        self.decimation = 4
        self.episode_length_s = 12.0
        self.sim.dt = 1 / 120
        self.sim.render_interval = self.decimation
        self.sim.physics = ReachPhysicsCfg()
        self.sim.default_visualizer_cfg = VisualizerCfg(eye=(1.5, 1.5, 1.2))
