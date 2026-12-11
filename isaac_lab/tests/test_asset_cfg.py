# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Static checks for the project-owned robot asset configuration."""

from pathlib import Path

import pytest

from isaaclab_tasks.utils import PresetCfg

from topoarm_isaac.assets.robot import TOPO_DUAL_ARM_CFG, TOPO_DUAL_ARM_USD, TOPO_DUAL_ARM_USD_PAN_TILT

pytestmark = [pytest.mark.unit, pytest.mark.kitless]

_ARM_JOINTS = {f"{side}_joint{index}" for side in "LR" for index in range(1, 8)}
_GRIPPER_JOINTS = {"L_gripper_joint", "R_gripper_joint"}
_MIMIC_JOINTS = {"L_gripper_mimic", "R_gripper_mimic"}
_NECK_JOINTS = {"neck_pan_joint", "neck_tilt_joint"}
_ALL_JOINTS = _ARM_JOINTS | _GRIPPER_JOINTS | _MIMIC_JOINTS | _NECK_JOINTS


def test_usd_path_exists():
    """The default USD must be the pan/tilt variant and exist in the repository."""
    assert TOPO_DUAL_ARM_USD == TOPO_DUAL_ARM_USD_PAN_TILT
    assert TOPO_DUAL_ARM_USD.endswith("robot_with_pan_tilt/robot_with_pan_tilt.usda")
    assert Path(TOPO_DUAL_ARM_USD).is_file(), TOPO_DUAL_ARM_USD


def test_actuator_groups_cover_all_joints():
    """Every joint in the pan/tilt USD belongs to exactly one actuator group."""
    groups = TOPO_DUAL_ARM_CFG.actuators

    assert "arm_xm540" in groups
    assert "arm_xm430" in groups
    assert "gripper" in groups
    assert "gripper_mimic" in groups
    assert "neck" in groups

    assert set(groups["arm_xm540"].joint_names_expr) == {"L_joint[1-3]", "R_joint[1-3]"}
    assert set(groups["arm_xm430"].joint_names_expr) == {"L_joint[4-7]", "R_joint[4-7]"}

    xm540 = groups["arm_xm540"]
    assert xm540.stiffness == 1.8 and xm540.damping == 0.10
    assert xm540.joint_effort_limit == 6.0
    xm430 = groups["arm_xm430"]
    assert xm430.stiffness == 0.7 and xm430.damping == 0.035
    assert xm430.joint_effort_limit == 4.1

    # gripper, mimic and neck joints are held, not learned
    assert set(groups["gripper"].joint_names_expr) == _GRIPPER_JOINTS
    assert set(groups["gripper_mimic"].joint_names_expr) == _MIMIC_JOINTS
    assert set(groups["neck"].joint_names_expr) == _NECK_JOINTS


def test_joint_group_names_match_urdf():
    """The configured regexes must resolve to the expected URDF joint names."""
    import re

    patterns = []
    for group in TOPO_DUAL_ARM_CFG.actuators.values():
        patterns.extend(group.joint_names_expr)

    matched = {name for pattern in patterns for name in _ALL_JOINTS if re.fullmatch(pattern, name)}
    assert matched == _ALL_JOINTS


def test_physics_variant_is_a_preset():
    """The Physics USD variant must switch with the selected physics backend."""
    variant = TOPO_DUAL_ARM_CFG.spawn.variants["Physics"]
    assert isinstance(variant, PresetCfg)
    assert variant.default == "mujoco"
    assert variant.isaacsim_physx == "physx"
    assert variant.newton_mjwarp == "mujoco"
