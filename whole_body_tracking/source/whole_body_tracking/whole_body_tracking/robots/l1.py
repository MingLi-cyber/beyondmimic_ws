import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

from whole_body_tracking.assets import ASSET_DIR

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

L1_ANCHOR_BODY_NAME = "torso_base_link"

L1_TRACKED_BODY_NAMES = (
    "torso_base_link",
    "waist_roll_link",
    "hip_roll_l_j2_link",
    "knee_pitch_l_j4_link",
    "ankle_roll_l_j6_link",
    "hip_roll_r_j2_link",
    "knee_pitch_r_j4_link",
    "ankle_roll_r_j6_link",
    "head_pitch_j2_link",
    "shoulder_roll_l_j2_link",
    "elbow_pitch_l_j3_link",
    "wrist_roll_l_j7_link",
    "shoulder_roll_r_j2_link",
    "elbow_pitch_r_j3_link",
    "wrist_roll_r_j7_link",
)

L1_INIT_JOINT_POS = {
    "HIP_PITCH_L_J1": -0.349,
    "HIP_ROLL_L_J2": 0.0,
    "HIP_YAW_L_J3": 0.0,
    "KNEE_PITCH_L_J4": 0.53826,
    "ANKLE_PITCH_L_J5": -0.201,
    "ANKLE_ROLL_L_J6": 0.0,
    "HIP_PITCH_R_J1": -0.349,
    "HIP_ROLL_R_J2": 0.0,
    "HIP_YAW_R_J3": 0.0,
    "KNEE_PITCH_R_J4": 0.53826,
    "ANKLE_PITCH_R_J5": -0.201,
    "ANKLE_ROLL_R_J6": 0.0,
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


def _joint_value_maps():
    effort_limit = {}
    velocity_limit = {}
    stiffness = {}
    damping = {}
    armature = {}

    for joint_name in L1_JOINT_NAMES:
        if joint_name.startswith(("HIP_PITCH", "KNEE_PITCH")):
            effort_limit[joint_name] = 360.0
            velocity_limit[joint_name] = 12.77581
            stiffness[joint_name] = 452.5
            damping[joint_name] = 28.8
            armature[joint_name] = 0.1146
        elif joint_name.startswith(("HIP_ROLL", "HIP_YAW")):
            effort_limit[joint_name] = 128.0
            velocity_limit[joint_name] = 17.01696
            stiffness[joint_name] = 114.3
            damping[joint_name] = 7.3
            armature[joint_name] = 0.0289
        elif joint_name.startswith("ANKLE_"):
            effort_limit[joint_name] = 96.0
            velocity_limit[joint_name] = 26.179939
            stiffness[joint_name] = 52.0
            damping[joint_name] = 3.3
            armature[joint_name] = 0.0132
        elif joint_name.startswith("WAIST_"):
            effort_limit[joint_name] = 140.0
            velocity_limit[joint_name] = 0.6
            stiffness[joint_name] = 8290.5
            damping[joint_name] = 527.8
            armature[joint_name] = 2.1
        elif joint_name.startswith("SHOULDER_"):
            effort_limit[joint_name] = 100.0
            velocity_limit[joint_name] = 0.4
            stiffness[joint_name] = 1650.8
            damping[joint_name] = 105.1
            armature[joint_name] = 0.4182
        elif joint_name.startswith("ELBOW_PITCH"):
            effort_limit[joint_name] = 100.0
            velocity_limit[joint_name] = 0.4
            stiffness[joint_name] = 1650.8
            damping[joint_name] = 105.1
            armature[joint_name] = 0.4182
        elif joint_name.startswith("ELBOW_YAW"):
            effort_limit[joint_name] = 50.0
            velocity_limit[joint_name] = 0.4
            stiffness[joint_name] = 1650.8
            damping[joint_name] = 105.1
            armature[joint_name] = 0.4182
        elif joint_name.startswith("WRIST_"):
            effort_limit[joint_name] = 50.0
            velocity_limit[joint_name] = 0.4
            stiffness[joint_name] = 895.0
            damping[joint_name] = 57.0
            armature[joint_name] = 0.2267
        elif joint_name.startswith("HEAD_"):
            effort_limit[joint_name] = 50.0
            velocity_limit[joint_name] = 3.142
            stiffness[joint_name] = 895.0
            damping[joint_name] = 57.0
            armature[joint_name] = 0.2267
        else:
            raise KeyError(f"Unhandled L1 joint for actuator config: {joint_name}")

    return effort_limit, velocity_limit, stiffness, damping, armature


(
    L1_EFFORT_LIMITS,
    L1_VELOCITY_LIMITS,
    L1_STIFFNESS,
    L1_DAMPING,
    L1_ARMATURE,
) = _joint_value_maps()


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
        pos=(0.0, 0.0, 1.1),
        joint_pos=L1_INIT_JOINT_POS,
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=1.0,
    actuators={
        "body": ImplicitActuatorCfg(
            joint_names_expr=list(L1_JOINT_NAMES),
            effort_limit_sim=L1_EFFORT_LIMITS,
            velocity_limit_sim=L1_VELOCITY_LIMITS,
            stiffness=L1_STIFFNESS,
            damping=L1_DAMPING,
            armature=L1_ARMATURE,
        ),
    },
)

L1_ACTION_SCALE = {}
for joint_name in L1_JOINT_NAMES:
    stiffness = L1_STIFFNESS[joint_name]
    if stiffness:
        L1_ACTION_SCALE[joint_name] = 0.25 * L1_EFFORT_LIMITS[joint_name] / stiffness
