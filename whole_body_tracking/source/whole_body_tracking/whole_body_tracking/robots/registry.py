from dataclasses import dataclass

from isaaclab.assets.articulation import ArticulationCfg

from whole_body_tracking.robots.g1 import (
    G1_ACTION_SCALE,
    G1_ANCHOR_BODY_NAME,
    G1_CYLINDER_CFG,
    G1_JOINT_NAMES,
    G1_TRACKED_BODY_NAMES,
)
from whole_body_tracking.robots.l1 import (
    L1_ACTION_SCALE,
    L1_ANCHOR_BODY_NAME,
    L1_CFG,
    L1_JOINT_NAMES,
    L1_TRACKED_BODY_NAMES,
)
from whole_body_tracking.robots.pm01 import (
    PM01_ACTION_SCALE,
    PM01_ANCHOR_BODY_NAME,
    PM01_CFG,
    PM01_JOINT_NAMES,
    PM01_TRACKED_BODY_NAMES,
)


@dataclass(frozen=True)
class RobotTrackingSpec:
    name: str
    articulation_cfg: ArticulationCfg
    joint_names: tuple[str, ...]
    tracked_body_names: tuple[str, ...]
    anchor_body_name: str
    action_scale: dict[str, float]


ROBOT_TRACKING_SPECS = {
    "g1": RobotTrackingSpec(
        name="g1",
        articulation_cfg=G1_CYLINDER_CFG,
        joint_names=G1_JOINT_NAMES,
        tracked_body_names=G1_TRACKED_BODY_NAMES,
        anchor_body_name=G1_ANCHOR_BODY_NAME,
        action_scale=G1_ACTION_SCALE,
    ),
    "l1": RobotTrackingSpec(
        name="l1",
        articulation_cfg=L1_CFG,
        joint_names=L1_JOINT_NAMES,
        tracked_body_names=L1_TRACKED_BODY_NAMES,
        anchor_body_name=L1_ANCHOR_BODY_NAME,
        action_scale=L1_ACTION_SCALE,
    ),
    "pm01": RobotTrackingSpec(
        name="pm01",
        articulation_cfg=PM01_CFG,
        joint_names=PM01_JOINT_NAMES,
        tracked_body_names=PM01_TRACKED_BODY_NAMES,
        anchor_body_name=PM01_ANCHOR_BODY_NAME,
        action_scale=PM01_ACTION_SCALE,
    ),
}


def get_robot_tracking_spec(robot_name: str) -> RobotTrackingSpec:
    try:
        return ROBOT_TRACKING_SPECS[robot_name]
    except KeyError as exc:
        raise ValueError(f"Unsupported robot '{robot_name}'. Available: {sorted(ROBOT_TRACKING_SPECS)}") from exc
