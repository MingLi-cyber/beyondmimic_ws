from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from whole_body_tracking.assets import DEFAULT_MOTION_FILE
from whole_body_tracking.robots.pm01 import (
    PM01_ACTION_SCALE,
    PM01_ANCHOR_BODY_NAME,
    PM01_DANCE_MIMIC_CFG,
    PM01_FIGHT_CFG,
    PM01_TRACKED_BODY_NAMES,
    PM01_WANDER_CFG,
)
from whole_body_tracking.tasks.tracking.config.pm01.agents.rsl_rl_ppo_cfg import LOW_FREQ_SCALE
from whole_body_tracking.tasks.tracking.tracking_env_cfg import TrackingEnvCfg

PM01_ALLOWED_CONTACT_BODY_NAMES = (
    "LINK_ANKLE_ROLL_L",
    "LINK_ANKLE_ROLL_R",
    "LINK_ELBOW_YAW_L",
    "LINK_ELBOW_YAW_R",
)



@configclass
class PM01FlatEnvCfg(TrackingEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.motion.motion_file = DEFAULT_MOTION_FILE

        self.scene.robot = PM01_WANDER_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.actions.joint_pos.scale = PM01_ACTION_SCALE
        self.commands.motion.anchor_body_name = PM01_ANCHOR_BODY_NAME
        self.commands.motion.body_names = list(PM01_TRACKED_BODY_NAMES)
        self.events.base_com.params["asset_cfg"] = SceneEntityCfg("robot", body_names=PM01_ANCHOR_BODY_NAME)
        self.rewards.undesired_contacts.params["sensor_cfg"] = SceneEntityCfg(
            "contact_forces",
            body_names=["^(?!" + "$)(?!".join(PM01_ALLOWED_CONTACT_BODY_NAMES) + "$).+$"],
        )
        self.terminations.ee_body_pos.params["body_names"] = list(PM01_ALLOWED_CONTACT_BODY_NAMES)



@configclass
class PM01FlatWoStateEstimationEnvCfg(PM01FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.motion.motion_file = DEFAULT_MOTION_FILE
        self.observations.policy.motion_anchor_pos_b = None
        self.observations.policy.base_lin_vel = None

@configclass
class PM01PushRobustEnvCfg(PM01FlatWoStateEstimationEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        if self.scene.robot.spawn.articulation_props is not None:
            self.scene.robot.spawn.articulation_props.enabled_self_collisions = False

        self.curriculum = None
        self.events.push_robot.interval_range_s = (6.0, 8.0)
        self.events.push_robot.params["velocity_range"] = {
            "x": (-0.5, 0.5),
            "y": (-0.5, 0.5),
            "z": (0.0, 0.0),
            "roll": (-0.06, 0.06),
            "pitch": (-0.06, 0.06),
            "yaw": (-0.2, 0.2),
        }

        self.rewards.action_rate_l2.weight = -7.5e-2
        self.rewards.motion_global_anchor_pos.weight = 0.7
        self.rewards.motion_global_anchor_ori.weight = 0.7


@configclass
class PM01FlatLowFreqEnvCfg(PM01FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.motion.motion_file = DEFAULT_MOTION_FILE
        self.decimation = round(self.decimation / LOW_FREQ_SCALE)
        self.rewards.action_rate_l2.weight *= LOW_FREQ_SCALE


@configclass
class PM01FightFlatEnvCfg(PM01FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = PM01_FIGHT_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.episode_length_s = 8.0
        self.rewards.action_rate_l2.weight = -5.0e-2
        self.rewards.undesired_contacts.weight = -5.0e-2
        self.terminations.anchor_pos.params["threshold"] = 0.35
        self.terminations.anchor_ori.params["threshold"] = 1.0
        self.terminations.ee_body_pos.params["threshold"] = 0.4


@configclass
class PM01DanceFlatEnvCfg(PM01FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = PM01_DANCE_MIMIC_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.episode_length_s = 36.0
        self.rewards.action_rate_l2.weight = -3.0e-2
        self.rewards.undesired_contacts.weight = -5.0e-2
        self.terminations.anchor_pos.params["threshold"] = 0.35
        self.terminations.anchor_ori.params["threshold"] = 1.0
        self.terminations.ee_body_pos.params["threshold"] = 0.4


@configclass
class PM01FightPushRobustEnvCfg(PM01PushRobustEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = PM01_FIGHT_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.events.push_robot.params["velocity_range"] = {
            "x": (-0.45, 0.45),
            "y": (-0.45, 0.45),
            "z": (0.0, 0.0),
            "roll": (-0.06, 0.06),
            "pitch": (-0.06, 0.06),
            "yaw": (-0.14, 0.14),
        }
        self.episode_length_s = 8.0
        self.rewards.action_rate_l2.weight = -5.0e-2
        self.rewards.undesired_contacts.weight = -5.0e-2
        self.terminations.anchor_pos.params["threshold"] = 0.35
        self.terminations.anchor_ori.params["threshold"] = 1.0
        self.terminations.ee_body_pos.params["threshold"] = 0.4


@configclass
class PM01DancePushRobustEnvCfg(PM01PushRobustEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = PM01_DANCE_MIMIC_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

        # Keep self-collisions enabled so the policy learns to avoid foot-scuff / leg-crossing.
        if self.scene.robot.spawn.articulation_props is not None:
            self.scene.robot.spawn.articulation_props.enabled_self_collisions = True

        # Randomize initial joint pose by ±10% of default position.
        self.events.add_joint_default_pos = None
        self.events.mul_joint_default_pos.params["pos_distribution_params"] = (0.9, 1.1)

        # Fixed push parameters, no curriculum schedule.
        self.curriculum = None
        self.events.push_robot.interval_range_s = (1.0, 3.0)
        self.events.push_robot.params["velocity_range"] = {
            "x": (-1.25, 1.25),
            "y": (-1.25, 1.25),
            "z": (-0.2, 0.2),      # 上下方向线速度
            "roll": (-0.52, 0.52), # 翻滚角速度(约30度/秒)
            "pitch": (-0.52, 0.52),# 俯仰角速度(约30度/秒)
            "yaw": (-0.78, 0.78),  # 偏航角速度(约45度/秒)
        }

        self.episode_length_s = 36.0
        self.rewards.action_rate_l2.weight = -3.0e-2
        self.rewards.undesired_contacts.weight = -0.15
        self.rewards.motion_body_pos.weight = 1.5
        self.rewards.motion_body_ori.weight = 1.5
        self.terminations.anchor_pos.params["threshold"] = 0.35
        self.terminations.anchor_ori.params["threshold"] = 1.0
        self.terminations.ee_body_pos.params["threshold"] = 0.4


def _apply_deterministic_play_overrides(cfg: TrackingEnvCfg) -> None:
    # Play mode should reflect the trained policy behavior only.
    cfg.observations.policy.enable_corruption = False
    cfg.events.physics_material = None
    cfg.events.add_joint_default_pos = None
    cfg.events.mul_joint_default_pos = None
    cfg.events.base_com = None
    cfg.events.push_robot = None
    cfg.curriculum = None

    # Disable reset-time random offsets and always restart from first motion frame.
    cfg.commands.motion.pose_range = {
        "x": (0.0, 0.0),
        "y": (0.0, 0.0),
        "z": (0.0, 0.0),
        "roll": (0.0, 0.0),
        "pitch": (0.0, 0.0),
        "yaw": (0.0, 0.0),
    }
    cfg.commands.motion.velocity_range = {
        "x": (0.0, 0.0),
        "y": (0.0, 0.0),
        "z": (0.0, 0.0),
        "roll": (0.0, 0.0),
        "pitch": (0.0, 0.0),
        "yaw": (0.0, 0.0),
    }
    cfg.commands.motion.joint_position_range = (0.0, 0.0)
    cfg.commands.motion.start_from_first_frame = True
    cfg.commands.motion.align_anchor_height_to_robot = True
    cfg.commands.motion.hold_first_frame_after_resample = True

    cfg.terminations.anchor_pos = None
    cfg.terminations.anchor_ori = None
    cfg.terminations.ee_body_pos = None


@configclass
class PM01FightPlayEnvCfg(PM01FightPushRobustEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.episode_length_s = 30.0
        _apply_deterministic_play_overrides(self)


@configclass
class PM01DancePlayEnvCfg(PM01DancePushRobustEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.episode_length_s = 30.0
        _apply_deterministic_play_overrides(self)


@configclass
class PM01WanderPlayEnvCfg(PM01PushRobustEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.episode_length_s = 22.0
        _apply_deterministic_play_overrides(self)
