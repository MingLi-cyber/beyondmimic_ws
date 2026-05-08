#!/usr/bin/env python3
"""
PM01 Fight Strategy - MuJoCo Simulation.

对照 motion_tracking_controller/scripts/pm01_mujoco_play.py 的推理逻辑，
适配 129 维观测的 fight 策略（不含 motion_anchor_pos_b 和 base_lin_vel）。
"""

import argparse
import time

import mujoco
import mujoco.viewer
import numpy as np
import torch
import yaml

# ── 关节定义（与 pm01_mujoco_play.py 完全一致）──────────────────────────

PM01_JOINT_NAMES = (
    "J00_HIP_PITCH_L", "J01_HIP_ROLL_L", "J02_HIP_YAW_L",
    "J03_KNEE_PITCH_L", "J04_ANKLE_PITCH_L", "J05_ANKLE_ROLL_L",
    "J06_HIP_PITCH_R", "J07_HIP_ROLL_R", "J08_HIP_YAW_R",
    "J09_KNEE_PITCH_R", "J10_ANKLE_PITCH_R", "J11_ANKLE_ROLL_R",
    "J12_WAIST_YAW",
    "J13_SHOULDER_PITCH_L", "J14_SHOULDER_ROLL_L", "J15_SHOULDER_YAW_L",
    "J16_ELBOW_PITCH_L", "J17_ELBOW_YAW_L",
    "J18_SHOULDER_PITCH_R", "J19_SHOULDER_ROLL_R", "J20_SHOULDER_YAW_R",
    "J21_ELBOW_PITCH_R", "J22_ELBOW_YAW_R",
    "J23_HEAD_YAW",
)

# 策略/NPZ 使用的关节顺序（IsaacLab articulation order）
PM01_POLICY_JOINT_NAMES = (
    "J00_HIP_PITCH_L", "J06_HIP_PITCH_R", "J12_WAIST_YAW",
    "J01_HIP_ROLL_L", "J07_HIP_ROLL_R",
    "J13_SHOULDER_PITCH_L", "J18_SHOULDER_PITCH_R", "J23_HEAD_YAW",
    "J02_HIP_YAW_L", "J08_HIP_YAW_R",
    "J14_SHOULDER_ROLL_L", "J19_SHOULDER_ROLL_R",
    "J03_KNEE_PITCH_L", "J09_KNEE_PITCH_R",
    "J15_SHOULDER_YAW_L", "J20_SHOULDER_YAW_R",
    "J04_ANKLE_PITCH_L", "J10_ANKLE_PITCH_R",
    "J16_ELBOW_PITCH_L", "J21_ELBOW_PITCH_R",
    "J05_ANKLE_ROLL_L", "J11_ANKLE_ROLL_R",
    "J17_ELBOW_YAW_L", "J22_ELBOW_YAW_R",
)

_NAME_TO_XML = {n: i for i, n in enumerate(PM01_JOINT_NAMES)}
POLICY_TO_XML = np.array([_NAME_TO_XML[n] for n in PM01_POLICY_JOINT_NAMES], dtype=np.int64)
XML_TO_POLICY = np.array([PM01_POLICY_JOINT_NAMES.index(n) for n in PM01_JOINT_NAMES], dtype=np.int64)

NUM_JOINTS = 24
NUM_OBS = 129  # 无 motion_anchor_pos_b 和 base_lin_vel 的缩减版


# ── 工具函数 ────────────────────────────────────────────────────────────

def quat_normalize(q):
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q)
    return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64) if n < 1e-12 else q / n


def quat_to_rotmat(q):
    w, x, y, z = quat_normalize(q)
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ], dtype=np.float64)


def rotmat_to_rot6d(R):
    return R[:, :2].reshape(-1).astype(np.float32)


def build_motion_anchor_obs(robot_pos, robot_quat, ref_pos, ref_quat):
    """与 pm01_mujoco_play.build_motion_anchor_obs 完全一致"""
    R_robot = quat_to_rotmat(robot_quat)
    R_ref = quat_to_rotmat(ref_quat)
    pos_b = R_robot.T @ (ref_pos - robot_pos)
    ori_b = R_robot.T @ R_ref
    return pos_b.astype(np.float32), rotmat_to_rot6d(ori_b)


def pd_control(target_q, q, kp, target_dq, dq, kd):
    return (target_q - q) * kp + (target_dq - dq) * kd


# ── 主程序 ──────────────────────────────────────────────────────────────

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--config_file", type=str, required=True)
    args = parser.parse_args()

    with open(args.config_file, "r") as f:
        cfg = yaml.safe_load(f)

    policy_path = cfg["policy_file"]
    xml_path = cfg["robot_xml_path"]
    motion_file = cfg["motion_file_path"]

    sim_duration = cfg["simulation_duration"]
    sim_dt = cfg["simulation_dt"]
    control_decimation = cfg["control_decimation"]
    control_dt = sim_dt * control_decimation

    # 以下参数在 XML 顺序，与 fight.yaml 完全一致
    default_joint_pos = np.array(cfg["default_joint_pos"], dtype=np.float32)
    kp = np.array(cfg["joint_kp"], dtype=np.float32)
    kd = np.array(cfg["joint_kd"], dtype=np.float32)
    action_scale = np.array(cfg["action_scale"], dtype=np.float32)

    # 重排到策略顺序（与 pm01_mujoco_play.line394-395 一致）
    default_joint_pos_policy = default_joint_pos[POLICY_TO_XML]
    action_scale_policy = action_scale[POLICY_TO_XML]

    # ── 加载模型 ─────────────────────────────────────────────────────

    m = mujoco.MjModel.from_xml_path(xml_path)
    d = mujoco.MjData(m)
    m.opt.timestep = sim_dt

    full_model = torch.jit.load(policy_path)
    policy = full_model.actor
    policy.eval()

    # ── 加载 npz ──────────────────────────────────────────────────────

    npz = np.load(motion_file)
    npz_joint_pos = np.asarray(npz["joint_pos"], dtype=np.float32)
    npz_joint_vel = np.asarray(npz["joint_vel"], dtype=np.float32)
    npz_body_pos = np.asarray(npz["body_pos_w"], dtype=np.float32)
    npz_body_quat = np.asarray(npz["body_quat_w"], dtype=np.float32)
    npz_frames = npz_joint_pos.shape[0]

    # 首帧参考
    first_frame = {
        "joint_pos": npz_joint_pos[0],
        "body_pos_w": npz_body_pos[0],
        "body_quat_w": npz_body_quat[0],
    }

    # LINK_BASE body id
    body_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "LINK_BASE")

    # ── 状态变量 ──────────────────────────────────────────────────────

    state = {
        "timestep": 0,
        "last_action": np.zeros(NUM_JOINTS, dtype=np.float32),
        "target_pos": default_joint_pos.copy(),
        "target_vel": np.zeros(NUM_JOINTS, dtype=np.float32),
        "obs": np.zeros(NUM_OBS, dtype=np.float32),
        "counter": 0,
        "mode": "policy",  # "warmup" | "policy"
    }

    def reset():
        state["timestep"] = 0
        state["last_action"].fill(0)
        state["target_pos"] = default_joint_pos.copy()
        state["target_vel"].fill(0)
        state["obs"].fill(0)
        state["counter"] = 0
        state["mode"] = "policy"

    # ── 观测组装（对应 pm01_mujoco_play.build_observation，去掉 135 维里的
    #    motion_anchor_pos_b 和 base_lin_vel，缩减为 129 维）─────────────

    def build_observation(ref):
        qpos = d.qpos.copy()
        qvel = d.qvel.copy()

        # robot state
        base_pos = qpos[:3].astype(np.float32)
        base_quat = quat_normalize(qpos[3:7]).astype(np.float32)
        joint_pos = qpos[7:7+NUM_JOINTS].astype(np.float32)
        joint_vel = qvel[6:6+NUM_JOINTS].astype(np.float32)
        base_ang_vel = qvel[3:6].astype(np.float32)

        # reference
        ref_jp = np.asarray(ref["joint_pos"], dtype=np.float32)
        ref_jv = np.asarray(ref["joint_vel"], dtype=np.float32)
        ref_bp = np.asarray(ref["body_pos_w"], dtype=np.float32)
        ref_bq = np.asarray(ref["body_quat_w"], dtype=np.float32)

        # motion anchor ori (body index 0 = LINK_BASE)
        _, ma_ori_b = build_motion_anchor_obs(
            robot_pos=base_pos, robot_quat=base_quat,
            ref_pos=ref_bp[0], ref_quat=ref_bq[0],
        )

        # reorder robot state to policy order
        jp_policy = joint_pos[POLICY_TO_XML]
        jv_policy = joint_vel[POLICY_TO_XML]

        return np.concatenate([
            ref_jp,                                    # 0:24   command (policy order)
            ref_jv,                                    # 24:48
            ma_ori_b,                                  # 48:54  motion_anchor_ori_b
            base_ang_vel,                              # 54:57  base_ang_vel
            jp_policy - default_joint_pos_policy,      # 57:81  joint_pos_rel (policy)
            jv_policy,                                 # 81:105 joint_vel (policy)
            state["last_action"],                      # 105:129 last_action (policy)
        ], dtype=np.float32)

    # ── 动作解码（对应 pm01_mujoco_play.step_controller.line597-601）─────

    def decode_action(raw_action):
        """raw_action: policy 顺序 → 写回 XML 顺序的 target_pos"""
        target = default_joint_pos.copy()
        target_policy = default_joint_pos_policy + action_scale_policy * raw_action
        target[POLICY_TO_XML] = target_policy
        return target

    # ── 仿真循环 ──────────────────────────────────────────────────────

    with mujoco.viewer.launch_passive(m, d) as viewer:
        wall_start = time.time()

        while viewer.is_running() and time.time() - wall_start < sim_duration:
            step_start = time.time()

            # r 键复位
            if state["counter"] > 0 and d.time == 0:
                reset()

            # PD
            q_now = d.qpos[7:7+NUM_JOINTS]
            qv_now = d.qvel[6:6+NUM_JOINTS]
            tau = pd_control(state["target_pos"], q_now, kp,
                             state["target_vel"], qv_now, kd)
            d.ctrl[:] = tau
            mujoco.mj_step(m, d)

            state["counter"] += 1

            if state["counter"] % control_decimation == 0:
                t = state["timestep"]

                # 首帧对齐：把机器人 root 放到参考首帧位置
                if t == 0:
                    ref_root = first_frame["body_pos_w"][0].astype(np.float64)
                    ref_quat = quat_normalize(first_frame["body_quat_w"][0])
                    d.qpos[:3] = ref_root
                    d.qpos[3:7] = ref_quat
                    d.qvel[:6] = 0.0
                    # 对齐关节到参考首帧
                    ref_jp = first_frame["joint_pos"].astype(np.float64)
                    j_init = default_joint_pos.copy()
                    j_init[POLICY_TO_XML] = ref_jp
                    d.qpos[7:7+NUM_JOINTS] = j_init
                    d.qvel[6:6+NUM_JOINTS] = 0.0
                    mujoco.mj_forward(m, d)

                # 构建当前参考
                ref = {
                    "joint_pos": npz_joint_pos[t],
                    "joint_vel": npz_joint_vel[t],
                    "body_pos_w": npz_body_pos[t],
                    "body_quat_w": npz_body_quat[t],
                }

                obs = build_observation(ref)
                state["obs"] = obs

                obs_t = torch.from_numpy(obs).unsqueeze(0)
                raw = policy(obs_t).detach().numpy().squeeze()
                state["last_action"] = raw.astype(np.float32)
                state["target_pos"] = decode_action(raw)
                state["target_vel"] = np.zeros(NUM_JOINTS, dtype=np.float32)

                state["timestep"] += 1

                viewer.sync()

                elapsed = time.time() - step_start
                if elapsed < control_dt:
                    time.sleep(control_dt - elapsed)

        print(f"[INFO] Simulation finished. time_step={state['timestep']}")
