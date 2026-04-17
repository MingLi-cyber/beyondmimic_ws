from __future__ import annotations

import isaaclab.envs.mdp as mdp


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
