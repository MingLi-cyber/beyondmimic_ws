import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

from whole_body_tracking.assets import ASSET_DIR

# ---------------------------------------------------------------------------
# Joint names
# ---------------------------------------------------------------------------

L1_JOINT_NAMES = (
    "HIP_PITCH_L_J1",
    "HIP_ROLL_L_J2",
    "HIP_YAW_L_J3",
    "KNEE_PITCH_L_J4",
    "ANKLE_PITCH_L_J5",
    "ANKLE_ROLL_L_J6",
    "HIP_PITCH_R_J1",
    "HIP_ROLL_R_J2",
    "HIP_YAW_R_J3",
    "KNEE_PITCH_R_J4",
    "ANKLE_PITCH_R_J5",
    "ANKLE_ROLL_R_J6",
    "WAIST_YAW",
    "WAIST_ROLL",
    "SHOULDER_PITCH_L_J1",
    "SHOULDER_ROLL_L_J2",
    "ELBOW_PITCH_L_J3",
    "ELBOW_YAW_L_J4",
    "WRIST_PITCH_L_J5",
    "WRIST_YAW_L_J6",
    "WRIST_ROLL_L_J7",
    "SHOULDER_PITCH_R_J1",
    "SHOULDER_ROLL_R_J2",
    "ELBOW_PITCH_R_J3",
    "ELBOW_YAW_R_J4",
    "WRIST_PITCH_R_J5",
    "WRIST_YAW_R_J6",
    "WRIST_ROLL_R_J7",
    "HEAD_YAW_J1",
    "HEAD_PITCH_J2",
)

L1_ANCHOR_BODY_NAME = "base_link"

L1_TRACKED_BODY_NAMES = (
    "base_link",
    # Left leg
    "hip_roll_l_j2_link",
    "knee_pitch_l_j4_link",
    "ankle_roll_l_j6_link",
    # Right leg
    "hip_roll_r_j2_link",
    "knee_pitch_r_j4_link",
    "ankle_roll_r_j6_link",
    # Left arm
    "shoulder_roll_l_j2_link",
    "elbow_pitch_l_j3_link",
    "wrist_yaw_l_j6_link",
    # Right arm
    "shoulder_roll_r_j2_link",
    "elbow_pitch_r_j3_link",
    "wrist_yaw_r_j6_link",
)

# ---------------------------------------------------------------------------
# Armature constants
# ---------------------------------------------------------------------------
ARMATURE_ANKLE = 0.0132
ARMATURE_HIP_ROLL_YAW = 0.0289
ARMATURE_HIP_KNEE_PITCH = 0.1146
ARMATURE_WRIST_HEAD = 0.2267
ARMATURE_SHOULDER_ELBOW = 0.4182
ARMATURE_WAIST = 2.1000

# ---------------------------------------------------------------------------
# PD gains (matched to dexe_locomotion: 10 Hz natural frequency, damping ratio 2.0)
# ---------------------------------------------------------------------------
NATURAL_FREQ = 10 * 2.0 * 3.1415926535  # 10 Hz
DAMPING_RATIO = 2.0

STIFFNESS_ANKLE = ARMATURE_ANKLE * NATURAL_FREQ**2
STIFFNESS_HIP_ROLL_YAW = ARMATURE_HIP_ROLL_YAW * NATURAL_FREQ**2
STIFFNESS_HIP_KNEE_PITCH = ARMATURE_HIP_KNEE_PITCH * NATURAL_FREQ**2
STIFFNESS_WRIST_HEAD = ARMATURE_WRIST_HEAD * NATURAL_FREQ**2
STIFFNESS_SHOULDER_ELBOW = ARMATURE_SHOULDER_ELBOW * NATURAL_FREQ**2
STIFFNESS_WAIST = ARMATURE_WAIST * NATURAL_FREQ**2

DAMPING_ANKLE = 2.0 * DAMPING_RATIO * ARMATURE_ANKLE * NATURAL_FREQ
DAMPING_HIP_ROLL_YAW = 2.0 * DAMPING_RATIO * ARMATURE_HIP_ROLL_YAW * NATURAL_FREQ
DAMPING_HIP_KNEE_PITCH = 2.0 * DAMPING_RATIO * ARMATURE_HIP_KNEE_PITCH * NATURAL_FREQ
DAMPING_WRIST_HEAD = 2.0 * DAMPING_RATIO * ARMATURE_WRIST_HEAD * NATURAL_FREQ
DAMPING_SHOULDER_ELBOW = 2.0 * DAMPING_RATIO * ARMATURE_SHOULDER_ELBOW * NATURAL_FREQ
DAMPING_WAIST = 2.0 * DAMPING_RATIO * ARMATURE_WAIST * NATURAL_FREQ

# ---------------------------------------------------------------------------
# Effort / velocity limits (matched to dexe_locomotion)
# ---------------------------------------------------------------------------
EFFORT_ANKLE = 96.0
EFFORT_HIP_ROLL_YAW = 128.0
EFFORT_HIP_KNEE_PITCH = 360.0
EFFORT_WRIST_HEAD = 14.0
EFFORT_SHOULDER_ELBOW = 51.0
EFFORT_WAIST = 140.0

VELOCITY_ANKLE = 26.18
VELOCITY_HIP_ROLL_YAW = 17.02
VELOCITY_HIP_KNEE_PITCH = 12.78
VELOCITY_UPPER_BODY = 3.14

# ---------------------------------------------------------------------------
# Initial joint positions (real robot standing pose, matched to dexe_locomotion)
# ---------------------------------------------------------------------------
L1_INIT_JOINT_POS = {
    "HIP_PITCH_L_J1": -0.38105,   # -21.8 deg
    "HIP_ROLL_L_J2": 0.01523,     # 0.87 deg
    "HIP_YAW_L_J3": -0.00424,     # -0.24 deg
    "KNEE_PITCH_L_J4": 0.65346,   # 37.4 deg
    "ANKLE_PITCH_L_J5": -0.28601, # -16.4 deg
    "ANKLE_ROLL_L_J6": 0.00219,   # 0.13 deg
    "HIP_PITCH_R_J1": -0.38105,   # -21.8 deg
    "HIP_ROLL_R_J2": -0.01523,    # -0.87 deg
    "HIP_YAW_R_J3": 0.00424,      # 0.24 deg
    "KNEE_PITCH_R_J4": 0.65346,   # 37.4 deg
    "ANKLE_PITCH_R_J5": -0.28601, # -16.4 deg
    "ANKLE_ROLL_R_J6": -0.00219,  # -0.13 deg
    "WAIST_YAW": 0.0,
    "WAIST_ROLL": 0.0,
    "SHOULDER_PITCH_L_J1": 0.50,
    "SHOULDER_ROLL_L_J2": -1.30,
    "ELBOW_PITCH_L_J3": 0.0,
    "ELBOW_YAW_L_J4": -1.50,
    "WRIST_PITCH_L_J5": 0.0,
    "WRIST_YAW_L_J6": 0.0,
    "WRIST_ROLL_L_J7": 0.0,
    "SHOULDER_PITCH_R_J1": 0.50,
    "SHOULDER_ROLL_R_J2": 1.30,
    "ELBOW_PITCH_R_J3": 0.0,
    "ELBOW_YAW_R_J4": 1.50,
    "WRIST_PITCH_R_J5": 0.0,
    "WRIST_YAW_R_J6": 0.0,
    "WRIST_ROLL_R_J7": 0.0,
    "HEAD_YAW_J1": 0.0,
    "HEAD_PITCH_J2": 0.0,
}

# ---------------------------------------------------------------------------
# Articulation config
# ---------------------------------------------------------------------------
L1_CFG = ArticulationCfg(
    spawn=sim_utils.UrdfFileCfg(
        fix_base=False,
        replace_cylinders_with_capsules=True,
        asset_path=f"{ASSET_DIR}/l1/urdf/dex_l1.urdf",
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
        pos=(0.0, 0.0, 0.990),
        joint_pos=L1_INIT_JOINT_POS,
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=0.9,
    actuators={
        "legs": ImplicitActuatorCfg(
            joint_names_expr=[
                "HIP_PITCH.*",
                "HIP_ROLL.*",
                "HIP_YAW.*",
                "KNEE_PITCH.*",
                "ANKLE.*",
            ],
            stiffness={
                "HIP_PITCH.*": STIFFNESS_HIP_KNEE_PITCH,
                "HIP_ROLL.*": STIFFNESS_HIP_ROLL_YAW,
                "HIP_YAW.*": STIFFNESS_HIP_ROLL_YAW,
                "KNEE_PITCH.*": STIFFNESS_HIP_KNEE_PITCH,
                "ANKLE.*": STIFFNESS_ANKLE,
            },
            damping={
                "HIP_PITCH.*": DAMPING_HIP_KNEE_PITCH,
                "HIP_ROLL.*": DAMPING_HIP_ROLL_YAW,
                "HIP_YAW.*": DAMPING_HIP_ROLL_YAW,
                "KNEE_PITCH.*": DAMPING_HIP_KNEE_PITCH,
                "ANKLE.*": DAMPING_ANKLE,
            },
            armature={
                "HIP_PITCH.*": ARMATURE_HIP_KNEE_PITCH,
                "HIP_ROLL.*": ARMATURE_HIP_ROLL_YAW,
                "HIP_YAW.*": ARMATURE_HIP_ROLL_YAW,
                "KNEE_PITCH.*": ARMATURE_HIP_KNEE_PITCH,
                "ANKLE.*": ARMATURE_ANKLE,
            },
            effort_limit_sim={
                "HIP_PITCH.*": EFFORT_HIP_KNEE_PITCH,
                "HIP_ROLL.*": EFFORT_HIP_ROLL_YAW,
                "HIP_YAW.*": EFFORT_HIP_ROLL_YAW,
                "KNEE_PITCH.*": EFFORT_HIP_KNEE_PITCH,
                "ANKLE.*": EFFORT_ANKLE,
            },
            velocity_limit_sim={
                "HIP_PITCH.*": VELOCITY_HIP_KNEE_PITCH,
                "HIP_ROLL.*": VELOCITY_HIP_ROLL_YAW,
                "HIP_YAW.*": VELOCITY_HIP_ROLL_YAW,
                "KNEE_PITCH.*": VELOCITY_HIP_KNEE_PITCH,
                "ANKLE.*": VELOCITY_ANKLE,
            },
        ),
        "arms": ImplicitActuatorCfg(
            joint_names_expr=[
                "SHOULDER.*",
                "ELBOW.*",
                "WRIST.*",
            ],
            stiffness={
                "SHOULDER.*": STIFFNESS_SHOULDER_ELBOW,
                "ELBOW.*": STIFFNESS_SHOULDER_ELBOW,
                "WRIST.*": STIFFNESS_WRIST_HEAD,
            },
            damping={
                "SHOULDER.*": DAMPING_SHOULDER_ELBOW,
                "ELBOW.*": DAMPING_SHOULDER_ELBOW,
                "WRIST.*": DAMPING_WRIST_HEAD,
            },
            armature={
                "SHOULDER.*": ARMATURE_SHOULDER_ELBOW,
                "ELBOW.*": ARMATURE_SHOULDER_ELBOW,
                "WRIST.*": ARMATURE_WRIST_HEAD,
            },
            effort_limit_sim={
                "SHOULDER.*": EFFORT_SHOULDER_ELBOW,
                "ELBOW.*": EFFORT_SHOULDER_ELBOW,
                "WRIST.*": EFFORT_WRIST_HEAD,
            },
            velocity_limit_sim={
                "SHOULDER.*": VELOCITY_UPPER_BODY,
                "ELBOW.*": VELOCITY_UPPER_BODY,
                "WRIST.*": VELOCITY_UPPER_BODY,
            },
        ),
        "head": ImplicitActuatorCfg(
            joint_names_expr=["HEAD.*"],
            stiffness={"HEAD.*": STIFFNESS_WRIST_HEAD},
            damping={"HEAD.*": DAMPING_WRIST_HEAD},
            armature={"HEAD.*": ARMATURE_WRIST_HEAD},
            effort_limit_sim={"HEAD.*": EFFORT_WRIST_HEAD},
            velocity_limit_sim={"HEAD.*": VELOCITY_UPPER_BODY},
        ),
        "waist": ImplicitActuatorCfg(
            joint_names_expr=["WAIST.*"],
            stiffness={"WAIST.*": STIFFNESS_WAIST},
            damping={"WAIST.*": DAMPING_WAIST},
            armature={"WAIST.*": ARMATURE_WAIST},
            effort_limit_sim={"WAIST.*": EFFORT_WAIST},
            velocity_limit_sim={"WAIST.*": VELOCITY_UPPER_BODY},
        ),
    },
)

# ---------------------------------------------------------------------------
# Action scale (auto-computed from effort limits and stiffness)
# ---------------------------------------------------------------------------
L1_ACTION_SCALE = {}
for group in L1_CFG.actuators.values():
    e = group.effort_limit_sim
    s = group.stiffness
    names = group.joint_names_expr
    if not isinstance(e, dict):
        e = {n: e for n in names}
    if not isinstance(s, dict):
        s = {n: s for n in names}
    for n in names:
        if n in e and n in s and s[n]:
            L1_ACTION_SCALE[n] = 0.25 * e[n] / s[n]
