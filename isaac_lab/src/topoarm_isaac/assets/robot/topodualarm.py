# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Configuration of the ToPoDualArm robot.

The USD files live in the repository's ``models/300mm/isaac`` directory and are
referenced by path -- they are never copied into this package.  Override the
location with ``TOPOARM_ISAAC_MODELS_DIR`` if the repository is laid out
differently (e.g. an installed wheel without the source tree).

The pan/tilt USD (``robot_with_pan_tilt/robot_with_pan_tilt.usda``) is the default.
It contains 14 arm joints, two gripper joints, two coupled ``*_gripper_mimic``
joints and two neck joints; its joint gains are baked into the USD.  The plain
16-axis USD (``robot/robot.usda``) without baked gains or a neck remains
available as an alternative.  Gains are also declared here in Python so that
every physics backend sees the same values.  See
``models/300mm/isaac/scripts/configure_joints.py`` for the origin of the gain
values and ``config/hardware/follower.yaml`` for the hardware limits.

Note:
    The gain numbers follow the USD/MJCF drive convention: they are expressed
    per degree for revolute joints (``drive:angular:physics:stiffness``). They are
    deliberately *not* converted to N*m/rad because Isaac Lab writes them to the
    very same drive attributes.
"""

import os
from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab_newton.sim.schemas import NewtonArticulationCfg
from isaaclab_physx.sim.schemas import PhysxArticulationCfg, PhysxRigidBodyCfg

from isaaclab_tasks.utils import preset

# ---------------------------------------------------------------------------
# Asset paths
# ---------------------------------------------------------------------------
# parents[5] == <repo root> (ToPoDualArm_Isaac) from
# src/topoarm_isaac/assets/robot/topodualarm.py
_REPO_ROOT = Path(__file__).resolve().parents[5]
_MODELS_DIR = Path(os.environ.get("TOPOARM_ISAAC_MODELS_DIR", str(_REPO_ROOT / "models" / "300mm")))

TOPO_DUAL_ARM_USD_16 = str(_MODELS_DIR / "isaac" / "robot" / "robot.usda")
"""16-axis ToPoDualArm USD (no baked joint gains)."""

TOPO_DUAL_ARM_USD_PAN_TILT = str(_MODELS_DIR / "isaac" / "robot_with_pan_tilt" / "robot_with_pan_tilt.usda")
"""Variant with baked gains and a pan/tilt neck."""

TOPO_DUAL_ARM_USD = TOPO_DUAL_ARM_USD_PAN_TILT
"""Default USD used by the reach environments."""

# ---------------------------------------------------------------------------
# Joint groups
# ---------------------------------------------------------------------------
_ARM_XM540_JOINTS = ["L_joint[1-3]", "R_joint[1-3]"]
_ARM_XM430_JOINTS = ["L_joint[4-7]", "R_joint[4-7]"]
_GRIPPER_JOINTS = ["L_gripper_joint", "R_gripper_joint"]
_MIMIC_JOINTS = ["L_gripper_mimic", "R_gripper_mimic"]
_NECK_JOINTS = ["neck_pan_joint", "neck_tilt_joint"]

# Physics variant per backend. The USD offers "physx", "mujoco", "physics" and
# "none"; Newton/MJWarp consumes the baked MjcActuator payload ("mujoco").
_PHYSICS_VARIANT = preset(
    default="mujoco",
    isaacsim_physx="physx",
    physx="physx",
    ovphysx="physx",
    newton_mjwarp="mujoco",
    newton_kamino="mujoco",
)

# ---------------------------------------------------------------------------
# Spawn-time fix for the redundant world anchor joint
# ---------------------------------------------------------------------------
_WORLD_ANCHOR_JOINT = "Physics/base_footprint_to_base"


def _spawn_without_world_anchor(prim_path: str, cfg, translation=None, orientation=None, **kwargs):
    """Spawn the USD and disable its redundant world-anchored fixed joint.

    The URDF-to-USD converter authors ``base_footprint_to_base`` with ``body0``
    pointing at ``</topoarm>``, which is not a rigid body. PhysX treats it as a
    world anchor; when the scene clones the robot into several environments the
    joint keeps pointing at env_0, so every robot is pulled to the same pose.
    The joint is redundant because ``base_link`` already carries the 0.02 m
    height offset, so we only disable it at spawn time. The USD files are never
    modified.

    The bolted-down base is instead enforced per environment by
    ``fix_root_link=True`` on the spawner config, which materializes a fixed
    joint for each spawned articulation root.
    """
    prim = sim_utils.spawn_from_usd(prim_path, cfg, translation, orientation, **kwargs)
    joint_prim = prim.GetStage().GetPrimAtPath(f"{prim.GetPath()}/{_WORLD_ANCHOR_JOINT}")
    if joint_prim.IsValid():
        enabled_attr = joint_prim.GetAttribute("physics:jointEnabled")
        if enabled_attr:
            enabled_attr.Set(False)
    return prim


# ---------------------------------------------------------------------------
# Robot configuration
# ---------------------------------------------------------------------------
TOPO_DUAL_ARM_CFG = ArticulationCfg(
    prim_path="{ENV_REGEX_NS}/Robot",
    spawn=sim_utils.UsdFileCfg(
        func=_spawn_without_world_anchor,
        usd_path=TOPO_DUAL_ARM_USD,
        fix_root_link=True,
        variants={"Physics": _PHYSICS_VARIANT},
        rigid_props=PhysxRigidBodyCfg(disable_gravity=False, max_depenetration_velocity=1.0),
        articulation_props=[
            PhysxArticulationCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=1,
            ),
            NewtonArticulationCfg(self_collision_enabled=False),
        ],
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        joint_pos={".*": 0.0},
        joint_vel={".*": 0.0},
    ),
    actuators={
        # XM540-V3 (joint 1-3). Gains/effort/velocity from configure_joints.py.
        "arm_xm540": ImplicitActuatorCfg(
            joint_names_expr=_ARM_XM540_JOINTS,
            joint_effort_limit=6.0,
            joint_velocity_limit=2.932153,
            stiffness=1.8,
            damping=0.10,
            armature=0.060247,
        ),
        # XM430-W350 (joint 4-7).
        "arm_xm430": ImplicitActuatorCfg(
            joint_names_expr=_ARM_XM430_JOINTS,
            joint_effort_limit=4.1,
            joint_velocity_limit=4.502949,
            stiffness=0.7,
            damping=0.035,
            armature=0.007930,
        ),
        # The gripper is held closed and is not part of the action or observation.
        "gripper": ImplicitActuatorCfg(
            joint_names_expr=_GRIPPER_JOINTS,
            joint_effort_limit=1.35,
            stiffness=0.3,
            damping=0.02,
        ),
        # Coupled mimic joints (NewtonMimicAPI) are held at their default pose;
        # they are intentionally excluded from learning.
        "gripper_mimic": ImplicitActuatorCfg(
            joint_names_expr=_MIMIC_JOINTS,
            joint_effort_limit=1.35,
            stiffness=0.3,
            damping=0.02,
        ),
        # Pan/tilt neck is held at its default pose (gains baked into the USD).
        "neck": ImplicitActuatorCfg(
            joint_names_expr=_NECK_JOINTS,
            joint_effort_limit=3.0,
            stiffness=0.5,
            damping=0.03,
        ),
    },
    soft_joint_pos_limit_factor=1.0,
)
"""ToPoDualArm articulation used by every reach environment."""
