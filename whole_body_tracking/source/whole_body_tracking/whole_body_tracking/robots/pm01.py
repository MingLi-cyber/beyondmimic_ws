from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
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

# Origin
# PM01_INIT_JOINT_POS = {
#     "J00_HIP_PITCH_L": -0.24,
#     "J01_HIP_ROLL_L": 0.0,
#     "J02_HIP_YAW_L": 0.0,
#     "J03_KNEE_PITCH_L": 0.48,
#     "J04_ANKLE_PITCH_L": -0.24,
#     "J05_ANKLE_ROLL_L": 0.0,
#     "J06_HIP_PITCH_R": -0.24,
#     "J07_HIP_ROLL_R": 0.0,
#     "J08_HIP_YAW_R": 0.0,
#     "J09_KNEE_PITCH_R": 0.48,
#     "J10_ANKLE_PITCH_R": -0.24,
#     "J11_ANKLE_ROLL_R": 0.0,
#     "J12_WAIST_YAW": 0.0,
#     "J13_SHOULDER_PITCH_L": 0.2,
#     "J14_SHOULDER_ROLL_L": 0.13,
#     "J15_SHOULDER_YAW_L": 0.0,
#     "J16_ELBOW_PITCH_L": -0.65,
#     "J17_ELBOW_YAW_L": 0.0,
#     "J18_SHOULDER_PITCH_R": 0.2,
#     "J19_SHOULDER_ROLL_R": -0.13,
#     "J20_SHOULDER_YAW_R": 0.0,
#     "J21_ELBOW_PITCH_R": -0.65,
#     "J22_ELBOW_YAW_R": 0.0,
#     "J23_HEAD_YAW": 0.0,
# }

# Fight
# PM01_INIT_JOINT_POS = {
#     "J00_HIP_PITCH_L": -0.1879,
#     "J01_HIP_ROLL_L": 0.0118,
#     "J02_HIP_YAW_L": 0.1306,
#     "J03_KNEE_PITCH_L": 0.2876,
#     "J04_ANKLE_PITCH_L": -0.2426,
#     "J05_ANKLE_ROLL_L": -0.0062,
#     "J06_HIP_PITCH_R": -0.1399,
#     "J07_HIP_ROLL_R": 0.00,
#     "J08_HIP_YAW_R": -0.4919,
#     "J09_KNEE_PITCH_R": 0.2638,
#     "J10_ANKLE_PITCH_R": -0.2623,
#     "J11_ANKLE_ROLL_R": 0.00,
#     "J12_WAIST_YAW": 0.0,
#     "J13_SHOULDER_PITCH_L": -0.2364,
#     "J14_SHOULDER_ROLL_L": 1.7385,
#     "J15_SHOULDER_YAW_L": 0.1086,
#     "J16_ELBOW_PITCH_L": -0.1903,
#     "J17_ELBOW_YAW_L": -0.0307,
#     "J18_SHOULDER_PITCH_R": -0.3336,
#     "J19_SHOULDER_ROLL_R": -1.6505,
#     "J20_SHOULDER_YAW_R": -0.1826,
#     "J21_ELBOW_PITCH_R": -0.3349,
#     "J22_ELBOW_YAW_R": 0.3378,
#     "J23_HEAD_YAW": 0.0,
# }

# Walk
PM01_INIT_JOINT_POS = {
    "J00_HIP_PITCH_L": -0.1964,
    "J01_HIP_ROLL_L": -0.0110,
    "J02_HIP_YAW_L": -0.0184,
    "J03_KNEE_PITCH_L": 0.2031,
    "J04_ANKLE_PITCH_L": -0.0225,
    "J05_ANKLE_ROLL_L": -0.0018,
    "J06_HIP_PITCH_R": -0.1513,
    "J07_HIP_ROLL_R": -0.0070,
    "J08_HIP_YAW_R": -0.2501,
    "J09_KNEE_PITCH_R": 0.2055,
    "J10_ANKLE_PITCH_R": -0.0902,
    "J11_ANKLE_ROLL_R": 0.00,
    "J12_WAIST_YAW": -0.0607,
    "J13_SHOULDER_PITCH_L": -0.2362,
    "J14_SHOULDER_ROLL_L": 1.6587,
    "J15_SHOULDER_YAW_L": 0.0210,
    "J16_ELBOW_PITCH_L": -0.0617,
    "J17_ELBOW_YAW_L": -0.2928,
    "J18_SHOULDER_PITCH_R": -0.2387,
    "J19_SHOULDER_ROLL_R": -1.6816,
    "J20_SHOULDER_YAW_R": -0.1201,
    "J21_ELBOW_PITCH_R": -0.0431,
    "J22_ELBOW_YAW_R": 0.2067,
    "J23_HEAD_YAW": 0.0,
}


def _workspace_root() -> Path:
    return Path(__file__).resolve().parents[5]


PM01_URDF_PATH = (
    _workspace_root() / "GMR" / "assets" / "engineai_pm01" / "urdf" / "serial_pm_v2.urdf"
).as_posix()


def _joint_value_maps():
    effort_limit = {}
    velocity_limit = {}
    stiffness = {}
    damping = {}
    armature = {}

    for joint_name in PM01_JOINT_NAMES:
        if joint_name.startswith(("J00_", "J01_", "J03_", "J06_", "J07_", "J09_")):
            effort_limit[joint_name] = 164.0
            velocity_limit[joint_name] = 26.3
            stiffness[joint_name] = 200.0 if "HIP_PITCH" in joint_name or "KNEE_PITCH" in joint_name else 150.0
            damping[joint_name] = 7.0 if "HIP_PITCH" in joint_name or "KNEE_PITCH" in joint_name else 3.0
            armature[joint_name] = 0.045325
        elif joint_name.startswith(("J02_", "J04_", "J05_", "J08_", "J10_", "J11_")):
            effort_limit[joint_name] = 61.0
            velocity_limit[joint_name] = 35.2
            stiffness[joint_name] = 150.0
            damping[joint_name] = 7.0
            armature[joint_name] = 0.039175
        elif joint_name == "J12_WAIST_YAW":
            effort_limit[joint_name] = 61.0
            velocity_limit[joint_name] = 35.2
            stiffness[joint_name] = 200.0
            damping[joint_name] = 3.0
            armature[joint_name] = 0.039175
        elif joint_name.startswith(("J13_", "J14_", "J15_", "J16_", "J17_", "J18_", "J19_", "J20_", "J21_", "J22_", "J23_")):
            effort_limit[joint_name] = 61.0
            velocity_limit[joint_name] = 35.2
            stiffness[joint_name] = 80.0
            damping[joint_name] = 3.0
            armature[joint_name] = 0.039175
        else:
            raise KeyError(f"Unhandled PM01 joint for actuator config: {joint_name}")

    return effort_limit, velocity_limit, stiffness, damping, armature


(
    PM01_EFFORT_LIMITS,
    PM01_VELOCITY_LIMITS,
    PM01_STIFFNESS,
    PM01_DAMPING,
    PM01_ARMATURE,
) = _joint_value_maps()


PM01_CFG = ArticulationCfg(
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
        joint_pos=PM01_INIT_JOINT_POS,
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=1.0,
    actuators={
        "body": ImplicitActuatorCfg(
            joint_names_expr=list(PM01_JOINT_NAMES),
            effort_limit_sim=PM01_EFFORT_LIMITS,
            velocity_limit_sim=PM01_VELOCITY_LIMITS,
            stiffness=PM01_STIFFNESS,
            damping=PM01_DAMPING,
            armature=PM01_ARMATURE,
        ),
    },
)


PM01_ACTION_SCALE = {}
for joint_name in PM01_JOINT_NAMES:
    stiffness = PM01_STIFFNESS[joint_name]
    if stiffness:
        PM01_ACTION_SCALE[joint_name] = 0.25 * PM01_EFFORT_LIMITS[joint_name] / stiffness
