import os

from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from whole_body_tracking.assets import DEFAULT_MOTION_FILE
from whole_body_tracking.robots.l1 import L1_ACTION_SCALE, L1_ANCHOR_BODY_NAME, L1_CFG, L1_TRACKED_BODY_NAMES
from whole_body_tracking.tasks.tracking.config.l1.agents.rsl_rl_ppo_cfg import LOW_FREQ_SCALE
from whole_body_tracking.tasks.tracking.tracking_env_cfg import TrackingEnvCfg

L1_ALLOWED_CONTACT_BODY_NAMES = (
    "ankle_roll_l_j6_link",
    "ankle_roll_r_j6_link",
    "wrist_yaw_l_j6_link",
    "wrist_yaw_r_j6_link",
)


@configclass
class L1FlatEnvCfg(TrackingEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.motion.motion_file = DEFAULT_MOTION_FILE

        self.scene.robot = L1_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.actions.joint_pos.scale = L1_ACTION_SCALE
        self.commands.motion.anchor_body_name = L1_ANCHOR_BODY_NAME
        self.commands.motion.body_names = list(L1_TRACKED_BODY_NAMES)
        self.events.base_com.params["asset_cfg"] = SceneEntityCfg("robot", body_names=L1_ANCHOR_BODY_NAME)
        self.rewards.undesired_contacts.params["sensor_cfg"] = SceneEntityCfg(
            "contact_forces",
            body_names=[
                "^(?!"
                + "$)(?!".join(L1_ALLOWED_CONTACT_BODY_NAMES)
                + "$).+$"
            ],
        )
        self.terminations.ee_body_pos.params["body_names"] = list(L1_ALLOWED_CONTACT_BODY_NAMES)


@configclass
class L1FlatWoStateEstimationEnvCfg(L1FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.observations.actor.motion_anchor_pos_b = None
        self.observations.actor.base_lin_vel = None


@configclass
class L1FlatLowFreqEnvCfg(L1FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.decimation = round(self.decimation / LOW_FREQ_SCALE)
        self.rewards.action_rate_l2.weight *= LOW_FREQ_SCALE


@configclass
class L1FlatPlayEnvCfg(L1FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()

        self.scene.num_envs = 1
        self.observations.actor.enable_corruption = False
        self.events.physics_material = None
        self.events.add_joint_default_pos = None
        self.events.mul_joint_default_pos = None
        self.events.base_com = None
        self.events.push_robot = None
        self.curriculum = None
        self.commands.motion.pose_range = {
            "x": (0.0, 0.0), "y": (0.0, 0.0), "z": (0.0, 0.0),
            "roll": (0.0, 0.0), "pitch": (0.0, 0.0), "yaw": (0.0, 0.0),
        }
        self.commands.motion.velocity_range = {
            "x": (0.0, 0.0), "y": (0.0, 0.0), "z": (0.0, 0.0),
            "roll": (0.0, 0.0), "pitch": (0.0, 0.0), "yaw": (0.0, 0.0),
        }
        self.commands.motion.joint_position_range = (0.0, 0.0)
        self.commands.motion.start_from_first_frame = True
        self.commands.motion.align_anchor_height_to_robot = True
        self.commands.motion.hold_first_frame_after_resample = True
