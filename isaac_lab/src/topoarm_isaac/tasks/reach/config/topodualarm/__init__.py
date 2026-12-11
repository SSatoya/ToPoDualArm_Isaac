# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""ToPoDualArm reach environments."""

import gymnasium as gym

from . import agents

gym.register(
    id="TopoDualArmIsaac-Reach",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.topodualarm_reach_env_cfg:TopoDualArmReachEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:TopoDualArmReachPPORunnerCfg",
        "default_agent": "rsl_rl",
    },
)
