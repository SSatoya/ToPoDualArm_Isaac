# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""End-to-end smoke test for the ToPoDualArm reach environment.

Runs only inside the Isaac Lab container (where the Kit runtime is available).
Use ``RUN_SIM_TESTS=1`` to opt in.  Isaac Lab allows a single simulation
context per process, so everything runs against one environment instance.
"""

import math
import os

import pytest

import topoarm_isaac.tasks  # noqa: F401  (register the gym environment)

pytestmark = [
    pytest.mark.skipif(os.environ.get("RUN_SIM_TESTS") != "1", reason="requires the Isaac Lab simulator"),
    pytest.mark.integration,
    pytest.mark.smoke,
]


def test_reach_env_zero_agent_and_grid_positions():
    """Step a multi-env run with zero actions and validate shapes and poses.

    Also a regression test for the redundant ``base_footprint_to_base`` world
    joint in the pan/tilt USD: without the spawn-time fix PhysX pulls every
    cloned robot onto env_0 within a few steps.
    """
    import torch

    from isaaclab.envs import ManagerBasedRLEnv

    from isaaclab_tasks.utils import parse_env_cfg

    num_envs = 4
    env_cfg = parse_env_cfg("TopoDualArmIsaac-Reach", device="cuda:0", num_envs=num_envs, use_fabric=True)
    env = ManagerBasedRLEnv(cfg=env_cfg)

    obs, _ = env.reset()
    # policy = 14 joint pos + 14 joint vel + 2 x 7 pose commands + 2 x 3 TCP orientation
    # errors + 14 actions
    assert obs["policy"].shape == (num_envs, 62)
    assert obs["proprio"].shape == (num_envs, 28)
    # the action space is per-environment: (num_envs, arm joint count)
    assert env.action_space.shape == (num_envs, 14)

    actions = torch.zeros(env.action_space.shape, device=env.device)
    for _ in range(5):
        obs, reward, terminated, truncated, _ = env.step(actions)
        assert torch.isfinite(reward).all()
    assert obs["policy"].shape[0] == num_envs
    assert not terminated.any()

    # every robot must stay at its own environment origin
    origins = env.scene.env_origins[:, :3]
    roots = env.scene["robot"].data.root_pos_w.torch[:, :3]
    assert torch.allclose(roots[:, :2], origins[:, :2], atol=0.1), (roots[:, :2], origins[:, :2])

    # goals carry the constant frame orientation (x+ -> world z+, y+ -> y+,
    # z+ -> world x-) and sample inside the forward-shifted workspace box.
    from isaaclab.utils.math import matrix_from_quat

    expected_rot = torch.tensor([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]])
    for side, (x_rng, y_rng, z_rng) in (
        ("l", ((0.1, 0.35), (0.1, 0.3), (0.1, 0.3))),
        ("r", ((0.1, 0.35), (-0.3, -0.1), (0.1, 0.3))),
    ):
        term = env.command_manager.get_term(f"ee_pose_{side}")
        rot = matrix_from_quat(term.pose_command_b[:, 3:]).cpu()
        assert torch.allclose(rot, expected_rot.expand_as(rot), atol=1e-4), rot[0]
        cmd = term.pose_command_b[:, :3].cpu()
        assert (cmd[:, 0] >= x_rng[0] - 1e-6).all() and (cmd[:, 0] <= x_rng[1] + 1e-6).all()
        assert (cmd[:, 1] >= y_rng[0] - 1e-6).all() and (cmd[:, 1] <= y_rng[1] + 1e-6).all()
        assert (cmd[:, 2] >= z_rng[0] - 1e-6).all() and (cmd[:, 2] <= z_rng[1] + 1e-6).all()

    # commands track the tool center point (USD L_tcp/R_tcp offsets), not the
    # raw link7 origins: a goal placed exactly at the current TCP must succeed
    # while one placed at the link7 origin (11 cm away) must not.
    from isaaclab.utils.math import quat_apply, quat_apply_inverse, quat_from_euler_xyz, quat_mul

    tcp_positions = {}
    for side, offset in (("l", (0.0173, 0.0, -0.1094)), ("r", (0.0173, 0.0, -0.1095))):
        term = env.command_manager.get_term(f"ee_pose_{side}")
        assert torch.allclose(term.tool_offset.cpu(), torch.tensor(offset), atol=1e-6)
        robot = env.scene["robot"]
        idx = robot.find_bodies(term.cfg.body_name)[0][0]
        quat_w = robot.data.body_quat_w.torch[:, idx]
        tcp_w = robot.data.body_pos_w.torch[:, idx] + quat_apply(quat_w, term.tool_offset.expand(num_envs, 3))
        tcp_b = quat_apply_inverse(robot.data.root_quat_w.torch, tcp_w - robot.data.root_pos_w.torch)
        tcp_positions[side] = tcp_b
        term.pose_command_b[:, :3] = tcp_b
        assert term.compute_success().all()
        term.pose_command_b[:, :3] = quat_apply_inverse(
            robot.data.root_quat_w.torch, robot.data.body_pos_w.torch[:, idx] - robot.data.root_pos_w.torch
        )
        assert not term.compute_success().any()

    # the orientation curriculum is inert before its first phase: the goal keeps its
    # fixed orientation, the orientation rewards are switched off and success is
    # judged by position alone.
    assert env.command_manager.get_term("ee_pose_l").cfg.ranges.yaw == (0.0, 0.0)
    assert env.reward_manager.get_term_cfg("ee_orientation_l").weight == 0.0
    assert env.command_manager.get_term("ee_pose_l").cfg.orientation_success_threshold is None

    # advancing the interaction counter drives the schedule: the yaw half range, the
    # orientation weights and the success threshold follow the training iteration,
    # which is the counter divided by num_steps_per_env (24 for the rsl_rl setup).
    for counter, half_yaw, weight, threshold in (
        (7200, 0.0, 0.0, None),  # iteration 300: still position only
        (10800, math.pi / 12, -0.025, None),  # 450: halfway through the first ramp
        (14400, math.pi / 6, -0.05, 0.7),  # 600: wrist range open, threshold switched on
        (21600, math.pi / 2, -0.05, 0.4375),  # 900: yaw capped at +/-90 deg (full rotation diverged)
        (24000, math.pi / 2, -0.05, 0.35),  # 1000: the target tolerance of 20 deg
    ):
        env.common_step_counter = counter
        env.curriculum_manager.compute()
        assert env.reward_manager.get_term_cfg("ee_orientation_l").weight == pytest.approx(weight, abs=1e-6)
        assert env.reward_manager.get_term_cfg("ee_orientation_fine_l").weight == pytest.approx(-weight, abs=1e-6)
        for side in ("l", "r"):
            command_cfg = env.command_manager.get_term(f"ee_pose_{side}").cfg
            assert command_cfg.ranges.yaw == pytest.approx((-half_yaw, half_yaw), abs=1e-6)
            assert command_cfg.orientation_success_threshold == threshold

    # with the threshold enabled, a goal that matches the TCP position but is rotated by
    # a quarter turn no longer counts as reached; without it, it did.
    quarter_turn = quat_from_euler_xyz(
        torch.zeros(num_envs, device=env.device),
        torch.zeros(num_envs, device=env.device),
        torch.full((num_envs,), math.pi / 2, device=env.device),
    )
    for side, tcp_b in tcp_positions.items():
        term = env.command_manager.get_term(f"ee_pose_{side}")
        term.pose_command_b[:, :3] = tcp_b
        term.pose_command_b[:, 3:] = quat_mul(quarter_turn, term.pose_command_b[:, 3:])
        term.cfg.orientation_success_threshold = None
        assert term.compute_success().all()
        term.cfg.orientation_success_threshold = 0.35
        assert not term.compute_success().any()

    env.close()
