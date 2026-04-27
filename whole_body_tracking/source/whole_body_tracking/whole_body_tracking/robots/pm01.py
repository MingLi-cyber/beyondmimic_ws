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

PM01_FIGHT_INIT_JOINT_POS = {
    "J00_HIP_PITCH_L": -0.24,
    "J01_HIP_ROLL_L": 0.0,
    "J02_HIP_YAW_L": 0.0,
    "J03_KNEE_PITCH_L": 0.48,
    "J04_ANKLE_PITCH_L": -0.24,
    "J05_ANKLE_ROLL_L": 0.0,
    "J06_HIP_PITCH_R": -0.24,
    "J07_HIP_ROLL_R": 0.0,
    "J08_HIP_YAW_R": 0.0,
    "J09_KNEE_PITCH_R": 0.48,
    "J10_ANKLE_PITCH_R": -0.24,
    "J11_ANKLE_ROLL_R": 0.0,
    "J12_WAIST_YAW": 0.0,
    "J13_SHOULDER_PITCH_L": 0.2,
    "J14_SHOULDER_ROLL_L": 0.13,
    "J15_SHOULDER_YAW_L": 0.0,
    "J16_ELBOW_PITCH_L": -0.65,
    "J17_ELBOW_YAW_L": 0.0,
    "J18_SHOULDER_PITCH_R": 0.2,
    "J19_SHOULDER_ROLL_R": -0.13,
    "J20_SHOULDER_YAW_R": 0.0,
    "J21_ELBOW_PITCH_R": -0.65,
    "J22_ELBOW_YAW_R": 0.0,
    "J23_HEAD_YAW": 0.0,
}

PM01_WANDER_INIT_JOINT_POS = {
    "J00_HIP_PITCH_L": -0.24,
    "J01_HIP_ROLL_L": 0.0,
    "J02_HIP_YAW_L": 0.0,
    "J03_KNEE_PITCH_L": 0.48,
    "J04_ANKLE_PITCH_L": -0.24,
    "J05_ANKLE_ROLL_L": 0.0,
    "J06_HIP_PITCH_R": -0.24,
    "J07_HIP_ROLL_R": 0.0,
    "J08_HIP_YAW_R": 0.0,
    "J09_KNEE_PITCH_R": 0.48,
    "J10_ANKLE_PITCH_R": -0.24,
    "J11_ANKLE_ROLL_R": 0.0,
    "J12_WAIST_YAW": 0.0,
    "J13_SHOULDER_PITCH_L": 0.2,
    "J14_SHOULDER_ROLL_L": 0.13,
    "J15_SHOULDER_YAW_L": 0.0,
    "J16_ELBOW_PITCH_L": -0.65,
    "J17_ELBOW_YAW_L": 0.0,
    "J18_SHOULDER_PITCH_R": 0.2,
    "J19_SHOULDER_ROLL_R": -0.13,
    "J20_SHOULDER_YAW_R": 0.0,
    "J21_ELBOW_PITCH_R": -0.65,
    "J22_ELBOW_YAW_R": 0.0,
    "J23_HEAD_YAW": 0.0,
}


def _workspace_root() -> Path:
    return Path(__file__).resolve().parents[5]


PM01_URDF_PATH = (
    _workspace_root() / "GMR" / "assets" / "engineai_pm01" / "urdf" / "serial_pm_v2.urdf"
).as_posix()


PM01_EFFORT_LIMITS = {
    "J00_HIP_PITCH_L": 164.0,
    "J01_HIP_ROLL_L": 164.0,
    "J02_HIP_YAW_L": 61.0,
    "J03_KNEE_PITCH_L": 164.0,
    "J04_ANKLE_PITCH_L": 61.0,
    "J05_ANKLE_ROLL_L": 61.0,
    "J06_HIP_PITCH_R": 164.0,
    "J07_HIP_ROLL_R": 164.0,
    "J08_HIP_YAW_R": 61.0,
    "J09_KNEE_PITCH_R": 164.0,
    "J10_ANKLE_PITCH_R": 61.0,
    "J11_ANKLE_ROLL_R": 61.0,
    "J12_WAIST_YAW": 61.0,
    "J13_SHOULDER_PITCH_L": 61.0,
    "J14_SHOULDER_ROLL_L": 61.0,
    "J15_SHOULDER_YAW_L": 61.0,
    "J16_ELBOW_PITCH_L": 61.0,
    "J17_ELBOW_YAW_L": 61.0,
    "J18_SHOULDER_PITCH_R": 61.0,
    "J19_SHOULDER_ROLL_R": 61.0,
    "J20_SHOULDER_YAW_R": 61.0,
    "J21_ELBOW_PITCH_R": 61.0,
    "J22_ELBOW_YAW_R": 61.0,
    "J23_HEAD_YAW": 61.0,
}

PM01_VELOCITY_LIMITS = {
    "J00_HIP_PITCH_L": 26.3,
    "J01_HIP_ROLL_L": 26.3,
    "J02_HIP_YAW_L": 35.2,
    "J03_KNEE_PITCH_L": 26.3,
    "J04_ANKLE_PITCH_L": 35.2,
    "J05_ANKLE_ROLL_L": 35.2,
    "J06_HIP_PITCH_R": 26.3,
    "J07_HIP_ROLL_R": 26.3,
    "J08_HIP_YAW_R": 35.2,
    "J09_KNEE_PITCH_R": 26.3,
    "J10_ANKLE_PITCH_R": 35.2,
    "J11_ANKLE_ROLL_R": 35.2,
    "J12_WAIST_YAW": 35.2,
    "J13_SHOULDER_PITCH_L": 35.2,
    "J14_SHOULDER_ROLL_L": 35.2,
    "J15_SHOULDER_YAW_L": 35.2,
    "J16_ELBOW_PITCH_L": 35.2,
    "J17_ELBOW_YAW_L": 35.2,
    "J18_SHOULDER_PITCH_R": 35.2,
    "J19_SHOULDER_ROLL_R": 35.2,
    "J20_SHOULDER_YAW_R": 35.2,
    "J21_ELBOW_PITCH_R": 35.2,
    "J22_ELBOW_YAW_R": 35.2,
    "J23_HEAD_YAW": 35.2,
}

# Matches pm01_native_sdk/assets/config/pm01_edu/rl_walking_example/default.yaml.
PM01_STIFFNESS = {
    "J00_HIP_PITCH_L": 110.0,
    "J01_HIP_ROLL_L": 70.0,
    "J02_HIP_YAW_L": 70.0,
    "J03_KNEE_PITCH_L": 110.0,
    "J04_ANKLE_PITCH_L": 30.0,
    "J05_ANKLE_ROLL_L": 30.0,
    "J06_HIP_PITCH_R": 110.0,
    "J07_HIP_ROLL_R": 70.0,
    "J08_HIP_YAW_R": 70.0,
    "J09_KNEE_PITCH_R": 110.0,
    "J10_ANKLE_PITCH_R": 30.0,
    "J11_ANKLE_ROLL_R": 30.0,
    "J12_WAIST_YAW": 80.0,
    "J13_SHOULDER_PITCH_L": 30.0,
    "J14_SHOULDER_ROLL_L": 30.0,
    "J15_SHOULDER_YAW_L": 30.0,
    "J16_ELBOW_PITCH_L": 30.0,
    "J17_ELBOW_YAW_L": 30.0,
    "J18_SHOULDER_PITCH_R": 30.0,
    "J19_SHOULDER_ROLL_R": 30.0,
    "J20_SHOULDER_YAW_R": 30.0,
    "J21_ELBOW_PITCH_R": 30.0,
    "J22_ELBOW_YAW_R": 30.0,
    "J23_HEAD_YAW": 50.0,
}

PM01_DAMPING = {
    "J00_HIP_PITCH_L": 5.0,
    "J01_HIP_ROLL_L": 3.0,
    "J02_HIP_YAW_L": 3.0,
    "J03_KNEE_PITCH_L": 5.0,
    "J04_ANKLE_PITCH_L": 0.3,
    "J05_ANKLE_ROLL_L": 0.3,
    "J06_HIP_PITCH_R": 5.0,
    "J07_HIP_ROLL_R": 3.0,
    "J08_HIP_YAW_R": 3.0,
    "J09_KNEE_PITCH_R": 5.0,
    "J10_ANKLE_PITCH_R": 0.3,
    "J11_ANKLE_ROLL_R": 0.3,
    "J12_WAIST_YAW": 5.0,
    "J13_SHOULDER_PITCH_L": 0.3,
    "J14_SHOULDER_ROLL_L": 0.3,
    "J15_SHOULDER_YAW_L": 0.3,
    "J16_ELBOW_PITCH_L": 0.3,
    "J17_ELBOW_YAW_L": 0.3,
    "J18_SHOULDER_PITCH_R": 0.3,
    "J19_SHOULDER_ROLL_R": 0.3,
    "J20_SHOULDER_YAW_R": 0.3,
    "J21_ELBOW_PITCH_R": 0.3,
    "J22_ELBOW_YAW_R": 0.3,
    "J23_HEAD_YAW": 0.3,
}

PM01_ARMATURE = {
    "J00_HIP_PITCH_L": 0.045325,
    "J01_HIP_ROLL_L": 0.045325,
    "J02_HIP_YAW_L": 0.039175,
    "J03_KNEE_PITCH_L": 0.045325,
    "J04_ANKLE_PITCH_L": 0.039175,
    "J05_ANKLE_ROLL_L": 0.039175,
    "J06_HIP_PITCH_R": 0.045325,
    "J07_HIP_ROLL_R": 0.045325,
    "J08_HIP_YAW_R": 0.039175,
    "J09_KNEE_PITCH_R": 0.045325,
    "J10_ANKLE_PITCH_R": 0.039175,
    "J11_ANKLE_ROLL_R": 0.039175,
    "J12_WAIST_YAW": 0.039175,
    "J13_SHOULDER_PITCH_L": 0.039175,
    "J14_SHOULDER_ROLL_L": 0.039175,
    "J15_SHOULDER_YAW_L": 0.039175,
    "J16_ELBOW_PITCH_L": 0.039175,
    "J17_ELBOW_YAW_L": 0.039175,
    "J18_SHOULDER_PITCH_R": 0.039175,
    "J19_SHOULDER_ROLL_R": 0.039175,
    "J20_SHOULDER_YAW_R": 0.039175,
    "J21_ELBOW_PITCH_R": 0.039175,
    "J22_ELBOW_YAW_R": 0.039175,
    "J23_HEAD_YAW": 0.039175,
}


def _build_pm01_cfg(init_joint_pos: dict[str, float]) -> ArticulationCfg:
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


PM01_WANDER_CFG = _build_pm01_cfg(PM01_WANDER_INIT_JOINT_POS)
PM01_FIGHT_CFG = _build_pm01_cfg(PM01_FIGHT_INIT_JOINT_POS)

# Backward-compatible default for generic PM01 uses.
PM01_CFG = PM01_WANDER_CFG


PM01_ACTION_SCALE = {
    "J00_HIP_PITCH_L": 0.5,
    "J01_HIP_ROLL_L": 0.2,
    "J02_HIP_YAW_L": 0.2,
    "J03_KNEE_PITCH_L": 0.5,
    "J04_ANKLE_PITCH_L": 0.5,
    "J05_ANKLE_ROLL_L": 0.2,
    "J06_HIP_PITCH_R": 0.5,
    "J07_HIP_ROLL_R": 0.2,
    "J08_HIP_YAW_R": 0.2,
    "J09_KNEE_PITCH_R": 0.5,
    "J10_ANKLE_PITCH_R": 0.5,
    "J11_ANKLE_ROLL_R": 0.2,
    "J12_WAIST_YAW": 0.07625,
    "J13_SHOULDER_PITCH_L": 0.2,
    "J14_SHOULDER_ROLL_L": 0.2,
    "J15_SHOULDER_YAW_L": 0.05,
    "J16_ELBOW_PITCH_L": 0.2,
    "J17_ELBOW_YAW_L": 0.05,
    "J18_SHOULDER_PITCH_R": 0.2,
    "J19_SHOULDER_ROLL_R": 0.2,
    "J20_SHOULDER_YAW_R": 0.05,
    "J21_ELBOW_PITCH_R": 0.2,
    "J22_ELBOW_YAW_R": 0.05,
    "J23_HEAD_YAW": 0.190625,
}
