# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Inspect the spawned ToPoDualArm asset inside Isaac Lab.

Example (inside the container)::

    /opt/isaaclab-venv/bin/python scripts/inspect_asset.py --num_envs 1 --headless

Prints the joint/body names, joint limits, end-effector positions and the
observation/action shapes of the reach environment.  Useful when tuning the
command workspace or switching physics backends.
"""

import argparse

import warp as wp

wp.config.enable_backward = False

from isaaclab.app import AppLauncher  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", default="TopoDualArmIsaac-Reach")
    parser.add_argument("--num_envs", type=int, default=1)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--steps", type=int, default=3)
    args = parser.parse_args()
    # AppLauncher starts the simulator in its constructor (Isaac Lab 3.0).
    AppLauncher(args, headless=True)

    import torch

    from isaaclab.envs import ManagerBasedRLEnv

    from isaaclab_tasks.utils import parse_env_cfg

    import topoarm_isaac.tasks  # noqa: F401  (register the gym environment)

    env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs, use_fabric=True)
    env = ManagerBasedRLEnv(cfg=env_cfg)
    robot = env.scene["robot"]

    print("=== asset ===")
    print("usd:", env_cfg.scene.robot.spawn.usd_path)
    print("physics variant:", env_cfg.scene.robot.spawn.variants["Physics"])
    print(f"joints ({len(robot.data.joint_names)}):", robot.data.joint_names)
    print(f"bodies ({len(robot.data.body_names)}):", robot.data.body_names)

    for name in ("L_link7", "R_link7"):
        if name in robot.data.body_names:
            index = robot.data.body_names.index(name)
            print(f"{name} pos (world):", robot.data.body_pos_w.torch[0, index].cpu().tolist())

    print("joint limits (USD degrees -> Isaac Lab radians):")
    limits = robot.data.joint_pos_limits[0]
    for name, lower, upper in zip(robot.data.joint_names, limits[:, 0], limits[:, 1], strict=True):
        print(f"  {name}: [{lower.item():.3f}, {upper.item():.3f}]")

    print("=== env ===")
    obs, _ = env.reset()
    print("action dim:", env.action_space.shape)
    for group, value in obs.items():
        print(f"obs[{group}]:", tuple(value.shape))

    actions = torch.zeros(env.action_space.shape, device=env.device)
    for _ in range(args.steps):
        obs, reward, terminated, truncated, _ = env.step(actions)
    print("reward finite:", bool(torch.isfinite(reward).all()))
    print("terminated:", terminated.sum().item(), "truncated:", truncated.sum().item())

    env.close()


if __name__ == "__main__":
    main()
