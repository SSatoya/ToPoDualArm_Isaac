# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Curriculum terms that introduce TCP orientation tracking progressively.

Orientation is layered on top of the position task in phases so that an already
converged reaching policy is not destroyed when the goal starts to rotate:

1. position only (zero yaw range, zero orientation weights, no orientation threshold),
2. widen the sampled goal yaw while ramping the orientation reward weights up,
3. require an orientation threshold and tighten it.

Isaac Lab's own :class:`~isaaclab.envs.mdp.modify_reward_weight` only replaces a value
once a step counter is exceeded, which is too coarse for such a multi-stage schedule.
The terms below interpolate linearly between two *training iterations*: the counter
``common_step_counter`` grows once per interaction step, so the iteration number is
derived from ``num_steps_per_env`` of the RL algorithm (24 for the rsl_rl setup of
this task, i.e. iteration 300 is interaction step 7200).
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def _interpolate(
    env: ManagerBasedRLEnv,
    start_iteration: float,
    end_iteration: float,
    start_value: float,
    end_value: float,
    num_steps_per_env: int,
) -> float:
    """Return ``start_value`` before ``start_iteration`` and ``end_value`` from ``end_iteration`` on."""
    iteration = env.common_step_counter / num_steps_per_env
    if iteration <= start_iteration:
        return start_value
    if iteration >= end_iteration:
        return end_value
    fraction = (iteration - start_iteration) / (end_iteration - start_iteration)
    return start_value + fraction * (end_value - start_value)


def _piecewise_linear(x: float, waypoints: Sequence[tuple[float, float]]) -> float:
    """Linearly interpolate waypoints sorted by x, clamping the value outside their range."""
    if x <= waypoints[0][0]:
        return waypoints[0][1]
    for i in range(len(waypoints) - 1):
        (start_x, start_value), (end_x, end_value) = waypoints[i], waypoints[i + 1]
        if x <= end_x:
            return start_value + (x - start_x) / (end_x - start_x) * (end_value - start_value)
    return waypoints[-1][1]


def goal_yaw_range(
    env: ManagerBasedRLEnv,
    env_ids: Sequence[int],
    command_names: Sequence[str],
    waypoints: Sequence[tuple[float, float]],
    num_steps_per_env: int = 24,
) -> float:
    """Interpolate the sampled goal yaw half range through ``(iteration, half_range)`` waypoints.

    Only :attr:`ranges.yaw` is touched: the goal pitch configured by the robot stays
    fixed, which keeps every sampled orientation reachable with the two wrist degrees
    of freedom.  Keeping the whole schedule in one term matters -- two interpolating
    terms would let a later phase overwrite the earlier one with its own start value
    before that phase is active.

    Returns:
        The current half range [rad], logged as ``Curriculum/<term>``.
    """
    half_range = _piecewise_linear(env.common_step_counter / num_steps_per_env, waypoints)
    for name in command_names:
        # the command reads its ranges on every resample, so editing the live config works
        env.command_manager.get_term(name).cfg.ranges.yaw = (-half_range, half_range)
    return half_range


def reward_weight_ramp(
    env: ManagerBasedRLEnv,
    env_ids: Sequence[int],
    term_weights: dict[str, tuple[float, float]],
    start_iteration: float,
    end_iteration: float,
    num_steps_per_env: int = 24,
) -> dict[str, float]:
    """Ramp reward term weights linearly between two training iterations.

    Args:
        term_weights: Mapping of reward term name to ``(start_weight, end_weight)``.
            Starting at ``0.0`` keeps a term inactive, since the reward manager skips
            zero-weight terms.

    Returns:
        The applied weights, logged as ``Curriculum/<term>/<reward term>``.
    """
    state: dict[str, float] = {}
    for term_name, (start_weight, end_weight) in term_weights.items():
        weight = _interpolate(env, start_iteration, end_iteration, start_weight, end_weight, num_steps_per_env)
        term_cfg = env.reward_manager.get_term_cfg(term_name)
        term_cfg.weight = weight
        env.reward_manager.set_term_cfg(term_name, term_cfg)
        state[term_name] = weight
    return state


def orientation_success_threshold(
    env: ManagerBasedRLEnv,
    env_ids: Sequence[int],
    command_names: Sequence[str],
    enable_iteration: float,
    start_threshold: float,
    end_threshold: float,
    end_iteration: float,
    num_steps_per_env: int = 24,
) -> float:
    """Enable and tighten the orientation part of the success check, in rad.

    Before ``enable_iteration`` the threshold stays ``None``, i.e. success is judged
    by position alone.  From there it interpolates to ``end_threshold`` by
    ``end_iteration``.  The pose command reads its threshold from the term
    configuration on every check, so the change takes effect immediately.

    Returns:
        The applied threshold [rad], or ``-1.0`` while the check is disabled.
    """
    if env.common_step_counter / num_steps_per_env < enable_iteration:
        threshold: float | None = None
    else:
        threshold = _interpolate(
            env, enable_iteration, end_iteration, start_threshold, end_threshold, num_steps_per_env
        )
    for name in command_names:
        # the command reads the threshold on every success check, so editing the live config works
        env.command_manager.get_term(name).cfg.orientation_success_threshold = threshold
    return -1.0 if threshold is None else float(threshold)
