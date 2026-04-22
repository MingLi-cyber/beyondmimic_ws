from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from sensor_msgs.msg import JointState


def repo_root() -> Path:
    return Path(__file__).resolve().parents[3]


def resolve_repo_path(path_str: str) -> Path:
    path = Path(path_str)
    if path.is_absolute():
        return path
    return repo_root() / path


def load_config(config_path: Path) -> dict:
    with config_path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def normalize_keyword_config(raw_config: Any, field_name: str) -> dict[str, float]:
    if not isinstance(raw_config, dict) or not raw_config:
        raise ValueError(f"{field_name} must be a non-empty keyword->value mapping")

    normalized: dict[str, float] = {}
    for raw_key, raw_value in raw_config.items():
        key = str(raw_key).strip().upper()
        if not key:
            raise ValueError(f"{field_name} contains an empty keyword")
        normalized[key] = float(raw_value)
    return normalized


def resolve_keyword_match(
    joint_name: str, keyword_values: dict[str, float], field_name: str
) -> tuple[str, float]:
    joint_name_upper = joint_name.upper()
    matches = [keyword for keyword in keyword_values.keys() if keyword in joint_name_upper]
    if not matches:
        raise ValueError(f"No keyword in {field_name} matches joint '{joint_name}'")

    matches.sort(key=len, reverse=True)
    best_match = matches[0]
    ambiguous_matches = [
        keyword for keyword in matches if len(keyword) == len(best_match)
    ]
    if len(ambiguous_matches) > 1:
        raise ValueError(
            f"Ambiguous keyword matches in {field_name} for joint '{joint_name}': "
            f"{ambiguous_matches}"
        )

    return best_match, keyword_values[best_match]


def build_named_map_from_keywords(
    joint_names: list[str], keyword_values: dict[str, float], field_name: str
) -> tuple[dict[str, float], dict[str, str]]:
    value_by_name: dict[str, float] = {}
    keyword_by_name: dict[str, str] = {}
    for joint_name in joint_names:
        keyword, value = resolve_keyword_match(joint_name, keyword_values, field_name)
        value_by_name[joint_name] = value
        keyword_by_name[joint_name] = keyword
    return value_by_name, keyword_by_name


def validate_joint_layout(isaac_joint_names: list[str], num_actions: int) -> None:
    if len(isaac_joint_names) != num_actions:
        raise ValueError(
            "isaac_joint_name length does not match num_actions: "
            f"{len(isaac_joint_names)} vs {num_actions}"
        )


def build_joint_layout_maps(
    current_joint_order: list[str],
    isaac_joint_names: list[str],
    num_actions: int,
    default_joint_pos_keywords: dict[str, float],
    joint_kp_keywords: dict[str, float],
    joint_kd_keywords: dict[str, float],
) -> tuple[dict[str, float], dict[str, float], dict[str, float], np.ndarray]:
    if len(current_joint_order) != num_actions:
        raise ValueError(
            f"JointState.name count {len(current_joint_order)} does not match num_actions {num_actions}"
        )

    current_joint_set = set(current_joint_order)
    isaac_joint_set = set(isaac_joint_names)
    if current_joint_set != isaac_joint_set:
        missing_in_joint_state = sorted(isaac_joint_set - current_joint_set)
        missing_in_isaac = sorted(current_joint_set - isaac_joint_set)
        raise ValueError(
            "Joint name mismatch between JointState.name and isaac_joint_name. "
            f"missing_in_joint_state={missing_in_joint_state}, "
            f"missing_in_isaac={missing_in_isaac}"
        )

    default_pos_by_name, _ = build_named_map_from_keywords(
        current_joint_order, default_joint_pos_keywords, "default_joint_pos"
    )
    kp_by_name, _ = build_named_map_from_keywords(
        current_joint_order, joint_kp_keywords, "joint_kp"
    )
    kd_by_name, _ = build_named_map_from_keywords(
        current_joint_order, joint_kd_keywords, "joint_kd"
    )

    default_pos_isaac = np.asarray(
        [default_pos_by_name[name] for name in isaac_joint_names],
        dtype=np.float32,
    )
    return default_pos_by_name, kp_by_name, kd_by_name, default_pos_isaac


def get_projected_gravity(quaternion_wxyz: np.ndarray) -> np.ndarray:
    qw, qx, qy, qz = quaternion_wxyz
    return np.asarray(
        [
            2.0 * (-qz * qx + qw * qy),
            -2.0 * (qz * qy + qw * qx),
            1.0 - 2.0 * (qw * qw + qz * qz),
        ],
        dtype=np.float32,
    )


def get_gait_phase(control_step: int, control_period: float, gait_period: float) -> np.ndarray:
    global_phase = ((control_step * control_period) % gait_period) / gait_period
    return np.asarray(
        [
            math.sin(global_phase * math.pi * 2.0),
            math.cos(global_phase * math.pi * 2.0),
        ],
        dtype=np.float32,
    )


def ramp(current: np.ndarray, target: np.ndarray, delta: float) -> np.ndarray:
    """Move current toward target by at most delta per step (element-wise)."""
    return current + np.clip(target - current, -delta, delta)


def extract_joint_arrays(
    msg: JointState, joint_order: list[str]
) -> tuple[np.ndarray, np.ndarray]:
    name_to_index = {name: idx for idx, name in enumerate(msg.name)}
    missing = [
        name
        for name in joint_order
        if name not in name_to_index
        or name_to_index[name] >= len(msg.position)
        or name_to_index[name] >= len(msg.velocity)
    ]
    if missing:
        raise ValueError(
            "JointState is missing required joints or values: " + ", ".join(missing)
        )

    position = np.asarray(
        [msg.position[name_to_index[name]] for name in joint_order], dtype=np.float32
    )
    velocity = np.asarray(
        [msg.velocity[name_to_index[name]] for name in joint_order], dtype=np.float32
    )
    return position, velocity
