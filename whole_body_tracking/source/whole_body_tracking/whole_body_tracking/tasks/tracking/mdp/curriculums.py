from __future__ import annotations

import numpy as np
import isaaclab.envs.mdp as mdp


def _resolve_stepwise_stage(current_step: int, schedule: list[tuple[int, object]]) -> tuple[int, int, int]:
    """Return (active_stage_idx, active_stage_start_step, next_stage_start_step)."""
    active_idx = -1
    active_step = -1
    next_step = -1
    for idx, (step, _value) in enumerate(sorted(schedule, key=lambda item: item[0])):
        if current_step >= step:
            active_idx = idx
            active_step = step
        else:
            next_step = step
            break
    return active_idx, active_step, next_step


def stepwise_override(env, env_ids, data, schedule: list[tuple[int, object]]):
    """Override a config value according to the latest reached training-step milestone."""
    target = None
    for step, value in sorted(schedule, key=lambda item: item[0]):
        if env.common_step_counter >= step:
            target = value
        else:
            break

    if target is None or data == target:
        return mdp.modify_term_cfg.NO_CHANGE
    return target


def report_stepwise_stage(
    env,
    env_ids,
    schedule: list[tuple[int, object]],
    counter_unit: str = "step",
    steps_per_iteration: int = 1,
):
    """Report stepwise curriculum stage for logging."""
    step = int(env.common_step_counter)
    if counter_unit == "iteration":
        if steps_per_iteration <= 0:
            raise ValueError(f"steps_per_iteration must be > 0, got {steps_per_iteration}")
        counter = step // steps_per_iteration
    else:
        counter = step

    stage_idx, _, _ = _resolve_stepwise_stage(counter, schedule)
    return {"stage_index": stage_idx}


def apply_self_collision_schedule(
    env,
    env_ids,
    schedule: list[tuple[int, bool]],
    asset_name: str = "robot",
):
    """Toggle articulation self-collision according to training-step milestones.

    This directly updates the PhysX articulation view at runtime, which avoids relying on
    config-address rewriting that only supports manager terms.
    """
    step = int(env.common_step_counter)
    target = None
    for milestone, value in sorted(schedule, key=lambda item: item[0]):
        if step >= milestone:
            target = bool(value)
        else:
            break

    if target is None:
        return {"self_collision_enabled": -1}

    asset = env.scene[asset_name]
    if not hasattr(asset, "root_physx_view") or not hasattr(asset.root_physx_view, "set_enabled_self_collisions"):
        return {"self_collision_enabled": int(target)}

    # Always write the desired state so that runtime drifts are corrected immediately.
    all_env_ids = np.arange(env.scene.num_envs, dtype=np.int64)
    enabled = np.full((env.scene.num_envs,), target, dtype=np.bool_)
    asset.root_physx_view.set_enabled_self_collisions(enabled, indices=all_env_ids)
    return {"self_collision_enabled": int(target)}
