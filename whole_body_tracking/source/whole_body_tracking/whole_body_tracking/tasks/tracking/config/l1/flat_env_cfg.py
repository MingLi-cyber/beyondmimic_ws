from isaaclab.utils import configclass

from whole_body_tracking.assets import DEFAULT_MOTION_FILE
from whole_body_tracking.robots.l1 import L1_ACTION_SCALE, L1_ANCHOR_BODY_NAME, L1_CFG, L1_TRACKED_BODY_NAMES
from whole_body_tracking.tasks.tracking.config.l1.agents.rsl_rl_ppo_cfg import LOW_FREQ_SCALE
from whole_body_tracking.tasks.tracking.tracking_env_cfg import TrackingEnvCfg


@configclass
class L1FlatEnvCfg(TrackingEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.motion.motion_file = DEFAULT_MOTION_FILE

        self.scene.robot = L1_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.actions.joint_pos.scale = L1_ACTION_SCALE
        self.commands.motion.anchor_body_name = L1_ANCHOR_BODY_NAME
        self.commands.motion.body_names = list(L1_TRACKED_BODY_NAMES)


@configclass
class L1FlatWoStateEstimationEnvCfg(L1FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.motion.motion_file = DEFAULT_MOTION_FILE
        self.observations.policy.motion_anchor_pos_b = None
        self.observations.policy.base_lin_vel = None


@configclass
class L1FlatLowFreqEnvCfg(L1FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.motion.motion_file = DEFAULT_MOTION_FILE
        self.decimation = round(self.decimation / LOW_FREQ_SCALE)
        self.rewards.action_rate_l2.weight *= LOW_FREQ_SCALE
