from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import DelayedPDActuatorCfg, ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg


PM01_JOINT_NAMES = (
    "J00_HIP_PITCH_L",
    "J01_HIP_ROLL_L",
    "J02_HIP_YAW_L",
    "J03_KNEE_PITCH_L",
    "J04_ANKLE_PITCH_L",
    "J05_ANKLE_ROLL_L",
    "J06_HIP_PITCH_R",
    "J07_HIP_ROLL_R",
    "J08_HIP_YAW_R",
    "J09_KNEE_PITCH_R",
    "J10_ANKLE_PITCH_R",
    "J11_ANKLE_ROLL_R",
    "J12_WAIST_YAW",
    "J13_SHOULDER_PITCH_L",
    "J14_SHOULDER_ROLL_L",
    "J15_SHOULDER_YAW_L",
    "J16_ELBOW_PITCH_L",
    "J17_ELBOW_YAW_L",
    "J18_SHOULDER_PITCH_R",
    "J19_SHOULDER_ROLL_R",
    "J20_SHOULDER_YAW_R",
    "J21_ELBOW_PITCH_R",
    "J22_ELBOW_YAW_R",
    "J23_HEAD_YAW",
)

PM01_ANCHOR_BODY_NAME = "LINK_BASE"

PM01_TRACKED_BODY_NAMES = (
    "LINK_BASE",
    "LINK_TORSO_YAW",
    "LINK_HIP_ROLL_L",
    "LINK_KNEE_PITCH_L",
    "LINK_ANKLE_ROLL_L",
    "LINK_HIP_ROLL_R",
    "LINK_KNEE_PITCH_R",
    "LINK_ANKLE_ROLL_R",
    "LINK_HEAD_YAW",
    "LINK_SHOULDER_ROLL_L",
    "LINK_ELBOW_PITCH_L",
    "LINK_ELBOW_YAW_L",
    "LINK_SHOULDER_ROLL_R",
    "LINK_ELBOW_PITCH_R",
    "LINK_ELBOW_YAW_R",
)

# ---------------------------------------------------------------------------
# Per-motion initial joint positions (ROS order).
# ---------------------------------------------------------------------------

# fight/default.yaml
PM01_FIGHT_INIT_JOINT_POS = {
    "J00_HIP_PITCH_L": -0.24,  "J01_HIP_ROLL_L": 0.0,  "J02_HIP_YAW_L": 0.0,
    "J03_KNEE_PITCH_L": 0.48,  "J04_ANKLE_PITCH_L": -0.24,  "J05_ANKLE_ROLL_L": 0.0,
    "J06_HIP_PITCH_R": -0.24,  "J07_HIP_ROLL_R": 0.0,  "J08_HIP_YAW_R": 0.0,
    "J09_KNEE_PITCH_R": 0.48,  "J10_ANKLE_PITCH_R": -0.24,  "J11_ANKLE_ROLL_R": 0.0,
    "J12_WAIST_YAW": 0.0,
    "J13_SHOULDER_PITCH_L": 0.2,  "J14_SHOULDER_ROLL_L": 0.13,  "J15_SHOULDER_YAW_L": 0.0,
    "J16_ELBOW_PITCH_L": -0.65,  "J17_ELBOW_YAW_L": 0.0,
    "J18_SHOULDER_PITCH_R": 0.2,  "J19_SHOULDER_ROLL_R": -0.13,  "J20_SHOULDER_YAW_R": 0.0,
    "J21_ELBOW_PITCH_R": -0.65,  "J22_ELBOW_YAW_R": 0.0,
    "J23_HEAD_YAW": 0.0,
}

# wander/default.yaml (same stance as fight).
PM01_WANDER_INIT_JOINT_POS = PM01_FIGHT_INIT_JOINT_POS

# rl_dance_example/default.yaml
PM01_DANCE_INIT_JOINT_POS = {
    "J00_HIP_PITCH_L": -0.06,  "J01_HIP_ROLL_L": 0.0,  "J02_HIP_YAW_L": 0.0,
    "J03_KNEE_PITCH_L": 0.12,  "J04_ANKLE_PITCH_L": -0.06,  "J05_ANKLE_ROLL_L": 0.0,
    "J06_HIP_PITCH_R": -0.06,  "J07_HIP_ROLL_R": 0.0,  "J08_HIP_YAW_R": 0.0,
    "J09_KNEE_PITCH_R": 0.12,  "J10_ANKLE_PITCH_R": -0.06,  "J11_ANKLE_ROLL_R": 0.0,
    "J12_WAIST_YAW": 0.0,
    "J13_SHOULDER_PITCH_L": 0.0,  "J14_SHOULDER_ROLL_L": 0.15,  "J15_SHOULDER_YAW_L": 0.0,
    "J16_ELBOW_PITCH_L": -0.25,  "J17_ELBOW_YAW_L": 0.0,
    "J18_SHOULDER_PITCH_R": 0.0,  "J19_SHOULDER_ROLL_R": -0.15,  "J20_SHOULDER_YAW_R": 0.0,
    "J21_ELBOW_PITCH_R": -0.25,  "J22_ELBOW_YAW_R": 0.0,
    "J23_HEAD_YAW": 0.0,
}

# Dance mimic shares the same init pose as dance.
def _workspace_root() -> Path:
    return Path(__file__).resolve().parents[5]


PM01_URDF_PATH = (
    _workspace_root() / "GMR" / "assets" / "engineai_pm01" / "urdf" / "serial_pm_v2.urdf"
).as_posix()


PM01_EFFORT_LIMITS = {
    "J00_HIP_PITCH_L": 164.0,  "J01_HIP_ROLL_L": 164.0,  "J02_HIP_YAW_L": 61.0,
    "J03_KNEE_PITCH_L": 164.0,  "J04_ANKLE_PITCH_L": 61.0,  "J05_ANKLE_ROLL_L": 61.0,
    "J06_HIP_PITCH_R": 164.0,  "J07_HIP_ROLL_R": 164.0,  "J08_HIP_YAW_R": 61.0,
    "J09_KNEE_PITCH_R": 164.0,  "J10_ANKLE_PITCH_R": 61.0,  "J11_ANKLE_ROLL_R": 61.0,
    "J12_WAIST_YAW": 61.0,
    "J13_SHOULDER_PITCH_L": 61.0,  "J14_SHOULDER_ROLL_L": 61.0,  "J15_SHOULDER_YAW_L": 61.0,
    "J16_ELBOW_PITCH_L": 61.0,  "J17_ELBOW_YAW_L": 61.0,
    "J18_SHOULDER_PITCH_R": 61.0,  "J19_SHOULDER_ROLL_R": 61.0,  "J20_SHOULDER_YAW_R": 61.0,
    "J21_ELBOW_PITCH_R": 61.0,  "J22_ELBOW_YAW_R": 61.0,
    "J23_HEAD_YAW": 61.0,
}

PM01_VELOCITY_LIMITS = {
    "J00_HIP_PITCH_L": 26.3,   "J01_HIP_ROLL_L": 26.3,   "J02_HIP_YAW_L": 35.2,
    "J03_KNEE_PITCH_L": 26.3,   "J04_ANKLE_PITCH_L": 35.2, "J05_ANKLE_ROLL_L": 35.2,
    "J06_HIP_PITCH_R": 26.3,   "J07_HIP_ROLL_R": 26.3,   "J08_HIP_YAW_R": 35.2,
    "J09_KNEE_PITCH_R": 26.3,   "J10_ANKLE_PITCH_R": 35.2, "J11_ANKLE_ROLL_R": 35.2,
    "J12_WAIST_YAW": 35.2,
    "J13_SHOULDER_PITCH_L": 35.2, "J14_SHOULDER_ROLL_L": 35.2, "J15_SHOULDER_YAW_L": 35.2,
    "J16_ELBOW_PITCH_L": 35.2, "J17_ELBOW_YAW_L": 35.2,
    "J18_SHOULDER_PITCH_R": 35.2, "J19_SHOULDER_ROLL_R": 35.2, "J20_SHOULDER_YAW_R": 35.2,
    "J21_ELBOW_PITCH_R": 35.2, "J22_ELBOW_YAW_R": 35.2,
    "J23_HEAD_YAW": 35.2,
}

# ---------------------------------------------------------------------------
# Per-motion joint stiffness (ROS order, dict[PM01_JOINT_NAME] = N·m/rad).
# ---------------------------------------------------------------------------

# rl_dance_example/default.yaml (joint_stiffness), ankle 50 / hip_yaw 60 for mimic stability.
PM01_DANCE_STIFFNESS = {
    "J00_HIP_PITCH_L": 178.84,  "J01_HIP_ROLL_L": 178.84,  "J02_HIP_YAW_L": 60.0,
    "J03_KNEE_PITCH_L": 178.84, "J04_ANKLE_PITCH_L": 50.0,  "J05_ANKLE_ROLL_L": 50.0,
    "J06_HIP_PITCH_R": 178.84,  "J07_HIP_ROLL_R": 178.84,  "J08_HIP_YAW_R": 60.0,
    "J09_KNEE_PITCH_R": 178.84, "J10_ANKLE_PITCH_R": 50.0,  "J11_ANKLE_ROLL_R": 50.0,
    "J12_WAIST_YAW": 26.45,
    "J13_SHOULDER_PITCH_L": 26.45, "J14_SHOULDER_ROLL_L": 26.45, "J15_SHOULDER_YAW_L": 26.45,
    "J16_ELBOW_PITCH_L": 26.45,  "J17_ELBOW_YAW_L": 26.45,
    "J18_SHOULDER_PITCH_R": 26.45, "J19_SHOULDER_ROLL_R": 26.45, "J20_SHOULDER_YAW_R": 26.45,
    "J21_ELBOW_PITCH_R": 26.45,  "J22_ELBOW_YAW_R": 26.45,
    "J23_HEAD_YAW": 26.45,
}


# fight/default.yaml (joint_stiffness).
PM01_FIGHT_STIFFNESS = {
    "J00_HIP_PITCH_L": 200.0,  "J01_HIP_ROLL_L": 150.0,   "J02_HIP_YAW_L": 150.0,
    "J03_KNEE_PITCH_L": 200.0, "J04_ANKLE_PITCH_L": 150.0, "J05_ANKLE_ROLL_L": 150.0,
    "J06_HIP_PITCH_R": 200.0,  "J07_HIP_ROLL_R": 150.0,   "J08_HIP_YAW_R": 150.0,
    "J09_KNEE_PITCH_R": 200.0, "J10_ANKLE_PITCH_R": 150.0, "J11_ANKLE_ROLL_R": 150.0,
    "J12_WAIST_YAW": 200.0,
    "J13_SHOULDER_PITCH_L": 80.0,  "J14_SHOULDER_ROLL_L": 80.0,  "J15_SHOULDER_YAW_L": 80.0,
    "J16_ELBOW_PITCH_L": 80.0,   "J17_ELBOW_YAW_L": 80.0,
    "J18_SHOULDER_PITCH_R": 80.0,  "J19_SHOULDER_ROLL_R": 80.0,  "J20_SHOULDER_YAW_R": 80.0,
    "J21_ELBOW_PITCH_R": 80.0,   "J22_ELBOW_YAW_R": 80.0,
    "J23_HEAD_YAW": 80.0,
}

# Wander reuses fight stance and PD.
PM01_WANDER_STIFFNESS = PM01_FIGHT_STIFFNESS

# ---------------------------------------------------------------------------
# Per-motion joint damping (ROS order, dict[PM01_JOINT_NAME] = N·m·s/rad).
# ---------------------------------------------------------------------------

# rl_dance_example/default.yaml (joint_damping), knee 7.0 / ankle 1.68 for mimic stability.
PM01_DANCE_DAMPING = {
    "J00_HIP_PITCH_L": 11.39,  "J01_HIP_ROLL_L": 11.39,  "J02_HIP_YAW_L": 1.68,
    "J03_KNEE_PITCH_L": 7.0,   "J04_ANKLE_PITCH_L": 1.68, "J05_ANKLE_ROLL_L": 1.68,
    "J06_HIP_PITCH_R": 11.39,  "J07_HIP_ROLL_R": 11.39,  "J08_HIP_YAW_R": 1.68,
    "J09_KNEE_PITCH_R": 7.0,   "J10_ANKLE_PITCH_R": 1.68, "J11_ANKLE_ROLL_R": 1.68,
    "J12_WAIST_YAW": 1.68,
    "J13_SHOULDER_PITCH_L": 1.68, "J14_SHOULDER_ROLL_L": 1.68, "J15_SHOULDER_YAW_L": 1.68,
    "J16_ELBOW_PITCH_L": 1.68,  "J17_ELBOW_YAW_L": 1.68,
    "J18_SHOULDER_PITCH_R": 1.68, "J19_SHOULDER_ROLL_R": 1.68, "J20_SHOULDER_YAW_R": 1.68,
    "J21_ELBOW_PITCH_R": 1.68,  "J22_ELBOW_YAW_R": 1.68,
    "J23_HEAD_YAW": 1.68,
}

# fight/default.yaml (joint_damping).
PM01_FIGHT_DAMPING = {
    "J00_HIP_PITCH_L": 7.0,  "J01_HIP_ROLL_L": 3.0,   "J02_HIP_YAW_L": 7.0,
    "J03_KNEE_PITCH_L": 7.0, "J04_ANKLE_PITCH_L": 7.0, "J05_ANKLE_ROLL_L": 7.0,
    "J06_HIP_PITCH_R": 7.0,  "J07_HIP_ROLL_R": 3.0,   "J08_HIP_YAW_R": 7.0,
    "J09_KNEE_PITCH_R": 7.0, "J10_ANKLE_PITCH_R": 7.0, "J11_ANKLE_ROLL_R": 7.0,
    "J12_WAIST_YAW": 3.0,
    "J13_SHOULDER_PITCH_L": 3.0,  "J14_SHOULDER_ROLL_L": 3.0,  "J15_SHOULDER_YAW_L": 3.0,
    "J16_ELBOW_PITCH_L": 3.0,   "J17_ELBOW_YAW_L": 3.0,
    "J18_SHOULDER_PITCH_R": 3.0,  "J19_SHOULDER_ROLL_R": 3.0,  "J20_SHOULDER_YAW_R": 3.0,
    "J21_ELBOW_PITCH_R": 3.0,   "J22_ELBOW_YAW_R": 3.0,
    "J23_HEAD_YAW": 3.0,
}

PM01_WANDER_DAMPING = PM01_FIGHT_DAMPING

# ---------------------------------------------------------------------------
# Armature (shared across all configs).
# ---------------------------------------------------------------------------

PM01_ARMATURE = {
    "J00_HIP_PITCH_L": 0.045325,  "J01_HIP_ROLL_L": 0.045325,  "J02_HIP_YAW_L": 0.039175,
    "J03_KNEE_PITCH_L": 0.045325, "J04_ANKLE_PITCH_L": 0.039175, "J05_ANKLE_ROLL_L": 0.039175,
    "J06_HIP_PITCH_R": 0.045325,  "J07_HIP_ROLL_R": 0.045325,  "J08_HIP_YAW_R": 0.039175,
    "J09_KNEE_PITCH_R": 0.045325, "J10_ANKLE_PITCH_R": 0.039175, "J11_ANKLE_ROLL_R": 0.039175,
    "J12_WAIST_YAW": 0.039175,
    "J13_SHOULDER_PITCH_L": 0.039175, "J14_SHOULDER_ROLL_L": 0.039175, "J15_SHOULDER_YAW_L": 0.039175,
    "J16_ELBOW_PITCH_L": 0.039175,  "J17_ELBOW_YAW_L": 0.039175,
    "J18_SHOULDER_PITCH_R": 0.039175, "J19_SHOULDER_ROLL_R": 0.039175, "J20_SHOULDER_YAW_R": 0.039175,
    "J21_ELBOW_PITCH_R": 0.039175,  "J22_ELBOW_YAW_R": 0.039175,
    "J23_HEAD_YAW": 0.039175,
}

def _build_pm01_cfg(
    init_joint_pos: dict[str, float],
    stiffness: dict[str, float],
    damping: dict[str, float],
    actuator_cfg_cls: type = ImplicitActuatorCfg,
    actuator_kwargs: dict | None = None,
) -> ArticulationCfg:
    _actuator_kwargs = {} if actuator_kwargs is None else actuator_kwargs
    return ArticulationCfg(
        spawn=sim_utils.UrdfFileCfg(
            fix_base=False,
            replace_cylinders_with_capsules=True,
            asset_path=PM01_URDF_PATH,
            activate_contact_sensors=True,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                retain_accelerations=False,
                linear_damping=0.0,
                angular_damping=0.0,
                max_linear_velocity=1000.0,
                max_angular_velocity=1000.0,
                max_depenetration_velocity=1.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=4,
                solver_velocity_iteration_count=4,
            ),
            joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
                gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0, damping=0)
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.82),
            joint_pos=init_joint_pos,
            joint_vel={".*": 0.0},
        ),
        soft_joint_pos_limit_factor=0.9,
        actuators={
            "body": actuator_cfg_cls(
                joint_names_expr=list(PM01_JOINT_NAMES),
                effort_limit_sim=PM01_EFFORT_LIMITS,
                velocity_limit_sim=PM01_VELOCITY_LIMITS,
                stiffness=stiffness,
                damping=damping,
                armature=PM01_ARMATURE,
                **_actuator_kwargs,
            ),
        },
    )


PM01_WANDER_CFG = _build_pm01_cfg(PM01_WANDER_INIT_JOINT_POS, PM01_WANDER_STIFFNESS, PM01_WANDER_DAMPING)
PM01_FIGHT_CFG = _build_pm01_cfg(PM01_FIGHT_INIT_JOINT_POS, PM01_FIGHT_STIFFNESS, PM01_FIGHT_DAMPING)
PM01_DANCE_RAW_CFG = _build_pm01_cfg(PM01_DANCE_INIT_JOINT_POS, PM01_DANCE_STIFFNESS, PM01_DANCE_DAMPING)
PM01_DANCE_MIMIC_CFG = _build_pm01_cfg(
    PM01_DANCE_INIT_JOINT_POS,
    PM01_DANCE_STIFFNESS,
    PM01_DANCE_DAMPING,
    actuator_cfg_cls=DelayedPDActuatorCfg,
    actuator_kwargs={"min_delay": 0, "max_delay": 1},
)

# Fight_LM: extracted from fight_lm_pm01.npz first frame, clamped to joint limits.
PM01_FIGHT_LM_INIT_JOINT_POS = {
    "J00_HIP_PITCH_L": -0.180781,  "J01_HIP_ROLL_L": -0.216926,  "J02_HIP_YAW_L": -0.074351,
    "J03_KNEE_PITCH_L":  0.119129,  "J04_ANKLE_PITCH_L": -0.199812,  "J05_ANKLE_ROLL_L": -0.116443,
    "J06_HIP_PITCH_R": -0.043324,  "J07_HIP_ROLL_R":  0.000000,  "J08_HIP_YAW_R": -0.112834,
    "J09_KNEE_PITCH_R":  0.270067,  "J10_ANKLE_PITCH_R":  0.359672,  "J11_ANKLE_ROLL_R": -0.261800,
    "J12_WAIST_YAW":  0.341547,
    "J13_SHOULDER_PITCH_L":  0.402447,  "J14_SHOULDER_ROLL_L": -0.116423,  "J15_SHOULDER_YAW_L": -0.054413,
    "J16_ELBOW_PITCH_L": -0.222531,  "J17_ELBOW_YAW_L": -0.162789,
    "J18_SHOULDER_PITCH_R": -0.145248,  "J19_SHOULDER_ROLL_R": -0.154722,  "J20_SHOULDER_YAW_R": -0.060035,
    "J21_ELBOW_PITCH_R":  0.107900,  "J22_ELBOW_YAW_R": -0.303397,
    "J23_HEAD_YAW":  0.208238,
}
PM01_FIGHT_LM_STIFFNESS = PM01_DANCE_STIFFNESS
PM01_FIGHT_LM_DAMPING = PM01_DANCE_DAMPING
PM01_FIGHT_LM_CFG = _build_pm01_cfg(
    PM01_FIGHT_LM_INIT_JOINT_POS,
    PM01_FIGHT_LM_STIFFNESS,
    PM01_FIGHT_LM_DAMPING,
    actuator_cfg_cls=DelayedPDActuatorCfg,
    actuator_kwargs={"min_delay": 0, "max_delay": 1},
)

# Backward-compatible default for generic PM01 uses.
PM01_CFG = PM01_WANDER_CFG


# Matches pm01_native_sdk/assets/config/pm01_edu/rl_dance_example/default.yaml (action_scale).
PM01_ACTION_SCALE = {
    "J00_HIP_PITCH_L": 0.229,  "J01_HIP_ROLL_L": 0.229,  "J02_HIP_YAW_L": 0.491,
    "J03_KNEE_PITCH_L": 0.229, "J04_ANKLE_PITCH_L": 0.25, "J05_ANKLE_ROLL_L": 0.25,
    "J06_HIP_PITCH_R": 0.229,  "J07_HIP_ROLL_R": 0.229,  "J08_HIP_YAW_R": 0.491,
    "J09_KNEE_PITCH_R": 0.229, "J10_ANKLE_PITCH_R": 0.25, "J11_ANKLE_ROLL_R": 0.25,
    "J12_WAIST_YAW": 0.491,
    "J13_SHOULDER_PITCH_L": 0.491, "J14_SHOULDER_ROLL_L": 0.491, "J15_SHOULDER_YAW_L": 0.491,
    "J16_ELBOW_PITCH_L": 0.491,  "J17_ELBOW_YAW_L": 0.491,
    "J18_SHOULDER_PITCH_R": 0.491, "J19_SHOULDER_ROLL_R": 0.491, "J20_SHOULDER_YAW_R": 0.491,
    "J21_ELBOW_PITCH_R": 0.491,  "J22_ELBOW_YAW_R": 0.491,
    "J23_HEAD_YAW": 0.491,
}
