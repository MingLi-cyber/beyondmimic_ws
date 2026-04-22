import numpy as np
import pinocchio as pin


URDF_PATH = "src/simulation/assets/resource/robot/dex_l1/urdf/dex_l1.urdf"
BASE_FRAME_NAME = "base_link"
TORSO_FRAME_NAME = "torso_base_link"
LEFT_FOOT_FRAME_NAME = "foot_l_link"
RIGHT_FOOT_FRAME_NAME = "foot_r_link"

HIP_PITCH_DEG = -20.0
KNEE_SEARCH_RANGE_DEG = (-5.0, 140.0)
ANKLE_SEARCH_RANGE_DEG = (-60.0, 35.0)
SEARCH_STEPS_DEG = (1.0, 0.1, 0.01)
COM_ANGLE_TOL_DEG = 0.01

ARM_PRESET = {
    "SHOULDER_PITCH_L_J1": 0.5,
    "SHOULDER_ROLL_L_J2": -1.3,
    "ELBOW_YAW_L_J4": -1.5,
    "SHOULDER_PITCH_R_J1": 0.5,
    "SHOULDER_ROLL_R_J2": 1.3,
    "ELBOW_YAW_R_J4": 1.5,
}

LEFT_LEG_JOINTS = {
    "hip_pitch": "HIP_PITCH_L_J1",
    "knee_pitch": "KNEE_PITCH_L_J4",
    "ankle_pitch": "ANKLE_PITCH_L_J5",
}

RIGHT_LEG_JOINTS = {
    "hip_pitch": "HIP_PITCH_R_J1",
    "knee_pitch": "KNEE_PITCH_R_J4",
    "ankle_pitch": "ANKLE_PITCH_R_J5",
}


def rad_to_deg(rad_value):
    return np.rad2deg(rad_value)


def build_q_index_map(model, joint_names):
    return {
        joint_name: model.idx_qs[model.getJointId(joint_name)]
        for joint_name in joint_names
    }


def set_joint_value(q, q_index_map, joint_name, joint_value):
    q[q_index_map[joint_name]] = joint_value


def build_pose(
    q_neutral, q_index_map, hip_pitch_rad, knee_pitch_rad, ankle_pitch_rad
):
    q = q_neutral.copy()

    for joint_name, joint_value in ARM_PRESET.items():
        set_joint_value(q, q_index_map, joint_name, joint_value)

    set_joint_value(q, q_index_map, LEFT_LEG_JOINTS["hip_pitch"], hip_pitch_rad)
    set_joint_value(
        q, q_index_map, LEFT_LEG_JOINTS["knee_pitch"], knee_pitch_rad
    )
    set_joint_value(
        q, q_index_map, LEFT_LEG_JOINTS["ankle_pitch"], ankle_pitch_rad
    )

    set_joint_value(
        q, q_index_map, RIGHT_LEG_JOINTS["hip_pitch"], hip_pitch_rad
    )
    set_joint_value(
        q, q_index_map, RIGHT_LEG_JOINTS["knee_pitch"], knee_pitch_rad
    )
    set_joint_value(
        q, q_index_map, RIGHT_LEG_JOINTS["ankle_pitch"], ankle_pitch_rad
    )

    return q


def evaluate_pose(model, data, q, frame_ids):
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    pin.centerOfMass(model, data, q)

    pos_base = data.oMf[frame_ids["base"]].translation.copy()
    rot_base = data.oMf[frame_ids["base"]].rotation
    pos_torso = data.oMf[frame_ids["torso"]].translation.copy()
    rot_torso = data.oMf[frame_ids["torso"]].rotation
    pos_left_foot = data.oMf[frame_ids["left_foot"]].translation.copy()
    pos_right_foot = data.oMf[frame_ids["right_foot"]].translation.copy()
    pos_support_center = 0.5 * (pos_left_foot + pos_right_foot)
    pos_com = data.com[0].copy()

    vec_support2com = pos_com - pos_support_center
    com_ang = np.arctan2(vec_support2com[0], vec_support2com[2])

    rot_left_foot = data.oMf[frame_ids["left_foot"]].rotation
    rot_right_foot = data.oMf[frame_ids["right_foot"]].rotation

    foot_align_err_left = pin.log3(rot_left_foot)
    foot_align_err_right = pin.log3(rot_right_foot)
    foot_align_err_norm = 0.5 * (
        np.linalg.norm(foot_align_err_left)
        + np.linalg.norm(foot_align_err_right)
    )

    torso_to_base = rot_torso.T @ (pos_base - pos_torso)
    torso_to_left_foot = rot_torso.T @ (pos_left_foot - pos_torso)
    torso_to_right_foot = rot_torso.T @ (pos_right_foot - pos_torso)

    return {
        "pos_base": pos_base,
        "pos_torso": pos_torso,
        "pos_left_foot": pos_left_foot,
        "pos_right_foot": pos_right_foot,
        "pos_support_center": pos_support_center,
        "pos_com": pos_com,
        "com_ang": com_ang,
        "foot_align_err_left": foot_align_err_left,
        "foot_align_err_right": foot_align_err_right,
        "foot_align_err_norm": foot_align_err_norm,
        "torso_to_base": torso_to_base,
        "torso_to_left_foot": torso_to_left_foot,
        "torso_to_right_foot": torso_to_right_foot,
        "torso_to_left_foot_dist": np.linalg.norm(torso_to_left_foot),
        "torso_to_right_foot_dist": np.linalg.norm(torso_to_right_foot),
    }


def multi_resolution_search(objective_fn, search_range_deg, search_steps_deg):
    search_min_deg, search_max_deg = search_range_deg
    best_angle_deg = None
    best_score = float("inf")
    previous_step_deg = None

    for step_deg in search_steps_deg:
        if best_angle_deg is None:
            current_min_deg = search_min_deg
            current_max_deg = search_max_deg
        else:
            window_radius_deg = previous_step_deg
            current_min_deg = max(
                search_min_deg, best_angle_deg - window_radius_deg
            )
            current_max_deg = min(
                search_max_deg, best_angle_deg + window_radius_deg
            )

        candidate_angles_deg = np.arange(
            current_min_deg, current_max_deg + step_deg * 0.5, step_deg
        )
        for angle_deg in candidate_angles_deg:
            score = objective_fn(angle_deg)
            if score < best_score:
                best_score = score
                best_angle_deg = angle_deg

        previous_step_deg = step_deg

    return best_angle_deg, best_score


def main():
    try:
        model = pin.buildModelFromUrdf(URDF_PATH, pin.JointModelFreeFlyer())
        print(f"✅ 成功加载模型: {model.name}")
        print(f"   自由度 (nv): {model.nv}")
        print(f"   配置空间维度 (nq): {model.nq}")
        print(f"   关节数量: {model.njoints}")
    except Exception as exc:
        print(f"❌ 加载模型失败: {exc}")
        return

    q_neutral = pin.neutral(model)
    data = model.createData()

    controlled_joint_names = (
        list(ARM_PRESET.keys())
        + list(LEFT_LEG_JOINTS.values())
        + list(RIGHT_LEG_JOINTS.values())
    )
    q_index_map = build_q_index_map(model, controlled_joint_names)
    frame_ids = {
        "base": model.getFrameId(BASE_FRAME_NAME),
        "torso": model.getFrameId(TORSO_FRAME_NAME),
        "left_foot": model.getFrameId(LEFT_FOOT_FRAME_NAME),
        "right_foot": model.getFrameId(RIGHT_FOOT_FRAME_NAME),
    }

    neutral_eval = evaluate_pose(model, data, q_neutral, frame_ids)
    print("pos_left_foot:", neutral_eval["pos_left_foot"])
    print("pos_right_foot:", neutral_eval["pos_right_foot"])

    hip_pitch_rad = np.deg2rad(HIP_PITCH_DEG)
    com_angle_tol_rad = np.deg2rad(COM_ANGLE_TOL_DEG)

    def knee_objective(knee_deg):
        q = build_pose(
            q_neutral, q_index_map, hip_pitch_rad, np.deg2rad(knee_deg), 0.0
        )
        pose_eval = evaluate_pose(model, data, q, frame_ids)
        return abs(pose_eval["com_ang"])

    best_knee_deg, best_knee_score = multi_resolution_search(
        knee_objective, KNEE_SEARCH_RANGE_DEG, SEARCH_STEPS_DEG
    )

    def ankle_objective(ankle_deg):
        q = build_pose(
            q_neutral,
            q_index_map,
            hip_pitch_rad,
            np.deg2rad(best_knee_deg),
            np.deg2rad(ankle_deg),
        )
        pose_eval = evaluate_pose(model, data, q, frame_ids)
        com_penalty = max(0.0, abs(pose_eval["com_ang"]) - com_angle_tol_rad)
        return pose_eval["foot_align_err_norm"] + 10.0 * com_penalty

    best_ankle_deg, best_ankle_score = multi_resolution_search(
        ankle_objective, ANKLE_SEARCH_RANGE_DEG, SEARCH_STEPS_DEG
    )

    q_best = build_pose(
        q_neutral,
        q_index_map,
        hip_pitch_rad,
        np.deg2rad(best_knee_deg),
        np.deg2rad(best_ankle_deg),
    )
    best_eval = evaluate_pose(model, data, q_best, frame_ids)

    if best_knee_score > com_angle_tol_rad:
        print("⚠️ 未找到满足 COM 角度阈值的 KNEE_PITCH，输出当前最优近似值。")

    print("pos_com", best_eval["pos_com"])
    print("pos_support_center", best_eval["pos_support_center"])
    print(
        "comAng(rad/degree)",
        best_eval["com_ang"],
        rad_to_deg(best_eval["com_ang"]),
    )
    print("angHip(rad/degree)", hip_pitch_rad, HIP_PITCH_DEG)
    print(
        "angKnee(rad/degree)",
        np.deg2rad(best_knee_deg),
        best_knee_deg,
    )
    print(
        "angAnkle(rad/degree)",
        np.deg2rad(best_ankle_deg),
        best_ankle_deg,
    )
    print(
        "footAlignErrNorm(rad/degree)",
        best_eval["foot_align_err_norm"],
        rad_to_deg(best_eval["foot_align_err_norm"]),
    )
    print(
        "footAlignErrLeft(rad/degree)",
        best_eval["foot_align_err_left"],
        rad_to_deg(best_eval["foot_align_err_left"]),
    )
    print(
        "footAlignErrRight(rad/degree)",
        best_eval["foot_align_err_right"],
        rad_to_deg(best_eval["foot_align_err_right"]),
    )
    print("torso_to_base", best_eval["torso_to_base"])
    print("torso_to_left_foot", best_eval["torso_to_left_foot"])
    print("torso_to_right_foot", best_eval["torso_to_right_foot"])
    print("torso_to_left_foot_dist", best_eval["torso_to_left_foot_dist"])
    print("torso_to_right_foot_dist", best_eval["torso_to_right_foot_dist"])
    print("init_pos_l", best_eval["pos_left_foot"])
    print("init_pos_r", best_eval["pos_right_foot"])
    print(
        "kneeSearchScore(rad/degree)",
        best_knee_score,
        rad_to_deg(best_knee_score),
    )
    print(
        "ankleSearchScore(rad/degree)",
        best_ankle_score,
        rad_to_deg(best_ankle_score),
    )


if __name__ == "__main__":
    main()
