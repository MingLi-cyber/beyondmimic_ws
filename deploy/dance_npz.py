#!/usr/bin/env python3
"""Same as ros2_deploy_dance_mimic.py but reads reference trajectory directly from NPZ instead of policy.pt."""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import numpy as np

# Keep Torch runtime predictable on ROS2 machines that also load MKL/OpenMP.
os.environ.setdefault("MKL_THREADING_LAYER", "GNU")
os.environ.setdefault("MKL_SERVICE_FORCE_INTEL", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")

import torch

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

try:
    from interface_protocol.msg import ImuInfo, JointCommand, JointState
except ModuleNotFoundError as err:
    if err.name == "interface_protocol":
        raise ModuleNotFoundError(
            "Cannot import interface_protocol. Source the EngineAI ROS2 workspace first, "
            "for example: source /home/dex/beyondmimic_ws/engineai_ros2_workspace/install/setup.bash"
        ) from err
    raise


ASSETS_DIR = Path("/home/dex/beyondmimic_ws/assets")
DEFAULT_POLICY_PATH = ASSETS_DIR / "policies" / "dance" / "policy.pt"
DEFAULT_TRAJECTORY_PATH = ASSETS_DIR / "motions" / "dance_refined_pm01.npz"

NUM_ACTIONS = 24
OBS_DIM = 129

PM01_JOINT_NAMES_ROS = (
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

PM01_JOINT_NAMES_POLICY = (
    "J00_HIP_PITCH_L",
    "J06_HIP_PITCH_R",
    "J12_WAIST_YAW",
    "J01_HIP_ROLL_L",
    "J07_HIP_ROLL_R",
    "J13_SHOULDER_PITCH_L",
    "J18_SHOULDER_PITCH_R",
    "J23_HEAD_YAW",
    "J02_HIP_YAW_L",
    "J08_HIP_YAW_R",
    "J14_SHOULDER_ROLL_L",
    "J19_SHOULDER_ROLL_R",
    "J03_KNEE_PITCH_L",
    "J09_KNEE_PITCH_R",
    "J15_SHOULDER_YAW_L",
    "J20_SHOULDER_YAW_R",
    "J04_ANKLE_PITCH_L",
    "J10_ANKLE_PITCH_R",
    "J16_ELBOW_PITCH_L",
    "J21_ELBOW_PITCH_R",
    "J05_ANKLE_ROLL_L",
    "J11_ANKLE_ROLL_R",
    "J17_ELBOW_YAW_L",
    "J22_ELBOW_YAW_R",
)

ROS_NAME_TO_INDEX = {name: index for index, name in enumerate(PM01_JOINT_NAMES_ROS)}

# Indexing a ROS-order vector by POLICY_TO_ROS produces policy/IsaacLab order.
POLICY_TO_ROS = np.array([ROS_NAME_TO_INDEX[name] for name in PM01_JOINT_NAMES_POLICY], dtype=np.int64)
ROS_TO_POLICY = np.argsort(POLICY_TO_ROS)

# rl_dance_example/default.yaml values in policy joint order.
# q_des = default_joint_pos + action_scale * action.
# fmt: off
DEFAULT_JOINT_POS_POLICY = np.array(
    [
        -0.06,   # J00_HIP_PITCH_L
        -0.06,   # J06_HIP_PITCH_R
         0.0,    # J12_WAIST_YAW
         0.0,    # J01_HIP_ROLL_L
         0.0,    # J07_HIP_ROLL_R
         0.0,    # J13_SHOULDER_PITCH_L
         0.0,    # J18_SHOULDER_PITCH_R
         0.0,    # J23_HEAD_YAW
         0.0,    # J02_HIP_YAW_L
         0.0,    # J08_HIP_YAW_R
         0.15,   # J14_SHOULDER_ROLL_L
        -0.15,   # J19_SHOULDER_ROLL_R
         0.12,   # J03_KNEE_PITCH_L
         0.12,   # J09_KNEE_PITCH_R
         0.0,    # J15_SHOULDER_YAW_L
         0.0,    # J20_SHOULDER_YAW_R
        -0.06,   # J04_ANKLE_PITCH_L
        -0.06,   # J10_ANKLE_PITCH_R
        -0.25,   # J16_ELBOW_PITCH_L
        -0.25,   # J21_ELBOW_PITCH_R
         0.0,    # J05_ANKLE_ROLL_L
         0.0,    # J11_ANKLE_ROLL_R
         0.0,    # J17_ELBOW_YAW_L
         0.0,    # J22_ELBOW_YAW_R
    ],
    dtype=np.float32,
)

ACTION_SCALE_POLICY = np.array(
    [
        0.229,   # J00_HIP_PITCH_L
        0.229,   # J06_HIP_PITCH_R
        0.491,   # J12_WAIST_YAW
        0.229,   # J01_HIP_ROLL_L
        0.229,   # J07_HIP_ROLL_R
        0.491,   # J13_SHOULDER_PITCH_L
        0.491,   # J18_SHOULDER_PITCH_R
        0.491,   # J23_HEAD_YAW
        0.491,   # J02_HIP_YAW_L
        0.491,   # J08_HIP_YAW_R
        0.491,   # J14_SHOULDER_ROLL_L
        0.491,   # J19_SHOULDER_ROLL_R
        0.229,   # J03_KNEE_PITCH_L
        0.229,   # J09_KNEE_PITCH_R
        0.491,   # J15_SHOULDER_YAW_L
        0.491,   # J20_SHOULDER_YAW_R
        0.25,    # J04_ANKLE_PITCH_L
        0.25,    # J10_ANKLE_PITCH_R
        0.491,   # J16_ELBOW_PITCH_L
        0.491,   # J21_ELBOW_PITCH_R
        0.25,    # J05_ANKLE_ROLL_L
        0.25,    # J11_ANKLE_ROLL_R
        0.491,   # J17_ELBOW_YAW_L
        0.491,   # J22_ELBOW_YAW_R
    ],
    dtype=np.float32,
)

JOINT_STIFFNESS_POLICY = np.array(
    [
        178.84,  # J00_HIP_PITCH_L
        178.84,  # J06_HIP_PITCH_R
        26.45,   # J12_WAIST_YAW
        178.84,  # J01_HIP_ROLL_L
        178.84,  # J07_HIP_ROLL_R
        26.45,   # J13_SHOULDER_PITCH_L
        26.45,   # J18_SHOULDER_PITCH_R
        26.45,   # J23_HEAD_YAW
        60.0,    # J02_HIP_YAW_L
        60.0,    # J08_HIP_YAW_R
        26.45,   # J14_SHOULDER_ROLL_L
        26.45,   # J19_SHOULDER_ROLL_R
        178.84,  # J03_KNEE_PITCH_L
        178.84,  # J09_KNEE_PITCH_R
        26.45,   # J15_SHOULDER_YAW_L
        26.45,   # J20_SHOULDER_YAW_R
        50.0,    # J04_ANKLE_PITCH_L
        50.0,    # J10_ANKLE_PITCH_R
        26.45,   # J16_ELBOW_PITCH_L
        26.45,   # J21_ELBOW_PITCH_R
        50.0,    # J05_ANKLE_ROLL_L
        50.0,    # J11_ANKLE_ROLL_R
        26.45,   # J17_ELBOW_YAW_L
        26.45,   # J22_ELBOW_YAW_R
    ],
    dtype=np.float32,
)

JOINT_DAMPING_POLICY = np.array(
    [
        11.39,   # J00_HIP_PITCH_L
        11.39,   # J06_HIP_PITCH_R
        1.68,    # J12_WAIST_YAW
        11.39,   # J01_HIP_ROLL_L
        11.39,   # J07_HIP_ROLL_R
        1.68,    # J13_SHOULDER_PITCH_L
        1.68,    # J18_SHOULDER_PITCH_R
        1.68,    # J23_HEAD_YAW
        1.68,    # J02_HIP_YAW_L
        1.68,    # J08_HIP_YAW_R
        1.68,    # J14_SHOULDER_ROLL_L
        1.68,    # J19_SHOULDER_ROLL_R
        7.0,     # J03_KNEE_PITCH_L
        7.0,     # J09_KNEE_PITCH_R
        1.68,    # J15_SHOULDER_YAW_L
        1.68,    # J20_SHOULDER_YAW_R
        1.68,    # J04_ANKLE_PITCH_L
        1.68,    # J10_ANKLE_PITCH_R
        1.68,    # J16_ELBOW_PITCH_L
        1.68,    # J21_ELBOW_PITCH_R
        1.68,    # J05_ANKLE_ROLL_L
        1.68,    # J11_ANKLE_ROLL_R
        1.68,    # J17_ELBOW_YAW_L
        1.68,    # J22_ELBOW_YAW_R
    ],
    dtype=np.float32,
)
# fmt: on

# Ready-phase PD gains from pm01_native_sdk pd_stand/default.yaml, ROS order.
# Used only during _run_ready to smoothly guide the robot to the first reference frame.
READY_STIFFNESS_ROS = np.array(
    [
        200.0,  # J00_HIP_PITCH_L
        200.0,  # J01_HIP_ROLL_L
        380.0,  # J02_HIP_YAW_L
        450.0,  # J03_KNEE_PITCH_L
        400.0,  # J04_ANKLE_PITCH_L
        200.0,  # J05_ANKLE_ROLL_L
        200.0,  # J06_HIP_PITCH_R
        200.0,  # J07_HIP_ROLL_R
        380.0,  # J08_HIP_YAW_R
        450.0,  # J09_KNEE_PITCH_R
        400.0,  # J10_ANKLE_PITCH_R
        200.0,  # J11_ANKLE_ROLL_R
        200.0,  # J12_WAIST_YAW
        250.0,  # J13_SHOULDER_PITCH_L
        250.0,  # J14_SHOULDER_ROLL_L
        250.0,  # J15_SHOULDER_YAW_L
        250.0,  # J16_ELBOW_PITCH_L
        250.0,  # J17_ELBOW_YAW_L
        250.0,  # J18_SHOULDER_PITCH_R
        250.0,  # J19_SHOULDER_ROLL_R
        250.0,  # J20_SHOULDER_YAW_R
        250.0,  # J21_ELBOW_PITCH_R
        250.0,  # J22_ELBOW_YAW_R
        100.0,  # J23_HEAD_YAW
    ],
    dtype=np.float32,
)

READY_DAMPING_ROS = np.array(
    [
        5.0,  # J00_HIP_PITCH_L
        5.0,  # J01_HIP_ROLL_L
        5.0,  # J02_HIP_YAW_L
        5.0,  # J03_KNEE_PITCH_L
        2.0,  # J04_ANKLE_PITCH_L
        2.0,  # J05_ANKLE_ROLL_L
        5.0,  # J06_HIP_PITCH_R
        5.0,  # J07_HIP_ROLL_R
        5.0,  # J08_HIP_YAW_R
        5.0,  # J09_KNEE_PITCH_R
        2.0,  # J10_ANKLE_PITCH_R
        2.0,  # J11_ANKLE_ROLL_R
        1.0,  # J12_WAIST_YAW
        1.0,  # J13_SHOULDER_PITCH_L
        1.0,  # J14_SHOULDER_ROLL_L
        1.0,  # J15_SHOULDER_YAW_L
        1.0,  # J16_ELBOW_PITCH_L
        1.0,  # J17_ELBOW_YAW_L
        1.0,  # J18_SHOULDER_PITCH_R
        1.0,  # J19_SHOULDER_ROLL_R
        1.0,  # J20_SHOULDER_YAW_R
        1.0,  # J21_ELBOW_PITCH_R
        1.0,  # J22_ELBOW_YAW_R
        1.0,  # J23_HEAD_YAW
    ],
    dtype=np.float32,
)


def quat_normalize(quat_wxyz: np.ndarray) -> np.ndarray:
    quat_wxyz = np.asarray(quat_wxyz, dtype=np.float32)
    norm = float(np.linalg.norm(quat_wxyz))
    if norm < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)
    return quat_wxyz / norm


def quat_to_rotmat(quat_wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = quat_normalize(quat_wxyz)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float32,
    )


def yaw_rotmat(yaw: float) -> np.ndarray:
    c = float(np.cos(yaw))
    s = float(np.sin(yaw))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)


def quintic_interpolate(
    start: np.ndarray,
    end: np.ndarray,
    duration: float,
    elapsed: float,
) -> tuple[np.ndarray, np.ndarray]:
    if duration <= 1e-8:
        return end.astype(np.float32), np.zeros_like(end, dtype=np.float32)

    phase = float(np.clip(elapsed / duration, 0.0, 1.0))
    phase2 = phase * phase
    phase3 = phase2 * phase
    phase4 = phase3 * phase
    phase5 = phase4 * phase
    blend = 10.0 * phase3 - 15.0 * phase4 + 6.0 * phase5
    blend_dot = (30.0 * phase2 - 60.0 * phase3 + 30.0 * phase4) / duration

    pos = start + blend * (end - start)
    vel = blend_dot * (end - start)
    return pos.astype(np.float32), vel.astype(np.float32)


def vector3_to_np(msg_vec) -> np.ndarray:
    return np.array([msg_vec.x, msg_vec.y, msg_vec.z], dtype=np.float32)


def extract_quat_wxyz(imu_msg) -> np.ndarray:
    quat = getattr(imu_msg, "quaternion", None)
    if quat is None:
        quat = getattr(imu_msg, "orientation")
    return quat_normalize(np.array([quat.w, quat.x, quat.y, quat.z], dtype=np.float32))


def set_torque_feedforward(cmd: JointCommand, values: list[float]) -> None:
    if hasattr(cmd, "feed_forward_torque"):
        cmd.feed_forward_torque = values
    elif hasattr(cmd, "torque_feedforward"):
        cmd.torque_feedforward = values


class PM01DanceMimicDeployNode(Node):
    def __init__(
        self,
        policy_path: Path,
        trajectory_path: Path | None,
        imu_topic: str,
        joint_state_topic: str,
        joint_command_topic: str,
        simulation_dt: float,
        control_decimation: int,
        ready_duration: float,
        start_step: int,
        auto_stop: bool,
        base_ang_vel_scale: float,
        joint_vel_scale: float,
    ):
        super().__init__("pm01_dance_mimic_deploy")

        if not policy_path.is_file():
            raise FileNotFoundError(f"Policy file not found: {policy_path}")

        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.policy = torch.jit.load(str(policy_path), map_location=self.device)
        self.policy.eval().to(self.device)

        self.trajectory_path = trajectory_path
        self._load_npz_trajectory(trajectory_path)
        self.auto_stop = auto_stop

        self.simulation_dt = float(simulation_dt)
        self.control_decimation = max(1, int(control_decimation))
        self.control_period = self.simulation_dt * self.control_decimation
        self.ready_duration = max(0.0, float(ready_duration))
        self.start_step = max(0, int(start_step))
        self.policy_step = self.start_step
        self.step_counter = 0

        self.base_ang_vel_scale = float(base_ang_vel_scale)
        self.joint_vel_scale = float(joint_vel_scale)

        self.default_joint_pos_policy = DEFAULT_JOINT_POS_POLICY.copy()
        self.action_scale_policy = ACTION_SCALE_POLICY.copy()
        self.joint_stiffness_policy = JOINT_STIFFNESS_POLICY.copy()
        self.joint_damping_policy = JOINT_DAMPING_POLICY.copy()

        self.default_joint_pos_ros = self.default_joint_pos_policy[ROS_TO_POLICY]
        self.joint_stiffness_ros = self.joint_stiffness_policy[ROS_TO_POLICY]
        self.joint_damping_ros = self.joint_damping_policy[ROS_TO_POLICY]

        self.last_action_policy = np.zeros(NUM_ACTIONS, dtype=np.float32)
        self.imu_data = None
        self.joint_data = None

        self.has_yaw_alignment = False
        self.ref_init_yaw_rot = np.eye(3, dtype=np.float32)
        self.body_init_yaw_rot = np.eye(3, dtype=np.float32)

        self.first_ref_joint_policy = self._get_reference(0)["joint_pos"]
        self.ready_start_ros: np.ndarray | None = None
        self.ready_elapsed = 0.0
        self.mode = "ready" if self.ready_duration > 0.0 else "policy"

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(ImuInfo, imu_topic, self.imu_callback, qos_profile)
        self.create_subscription(JointState, joint_state_topic, self.joint_callback, qos_profile)
        self.pub_cmd = self.create_publisher(JointCommand, joint_command_topic, 10)

        self._warm_up_policy()
        self.get_logger().info(
            "Loaded PM01 dance mimic policy: path=%s, device=%s, obs_dim=%d, control_period=%.4fs, "
            "decimation=%d, mode=%s, motion_frames=%s"
            % (
                str(policy_path),
                self.device,
                OBS_DIM,
                self.control_period,
                self.control_decimation,
                self.mode,
                self.motion_frame_count if self.motion_frame_count > 0 else "embedded/clamped",
            )
        )

    # ----------------------------------------------------------------
    #  Only difference from ros2_deploy_dance_mimic.py:
    #    _load_npz_trajectory   – load full reference from NPZ once
    #    _get_reference         – index into NPZ arrays instead of policy.forward(zero_obs)
    # ----------------------------------------------------------------

    def _load_npz_trajectory(self, trajectory_path: Path | None) -> None:
        if trajectory_path is None or not trajectory_path.is_file():
            self.motion_frame_count = 0
            self._npz_joint_pos = None
            self._npz_joint_vel = None
            self._npz_body_quat_w = None
            return
        with np.load(str(trajectory_path)) as data:
            self.motion_frame_count = int(data["joint_pos"].shape[0])
            self._npz_joint_pos = data["joint_pos"].astype(np.float32)      # [T, 24] policy order
            self._npz_joint_vel = data["joint_vel"].astype(np.float32)
            self._npz_body_quat_w = data["body_quat_w"].astype(np.float32)  # [T, 4] wxyz

    def _get_reference(self, step: int) -> dict[str, np.ndarray]:
        s = min(step, self.motion_frame_count - 1) if self.motion_frame_count > 0 else 0
        return {
            "joint_pos": self._npz_joint_pos[s].copy(),
            "joint_vel": self._npz_joint_vel[s].copy(),
            "body_quat_w": self._npz_body_quat_w[s].copy(),
        }

    # ----------------------------------------------------------------
    #  Below this line is identical to ros2_deploy_dance_mimic.py
    # ----------------------------------------------------------------

    def _time_step_tensor(self, step: int) -> torch.Tensor:
        return torch.tensor([[float(step)]], dtype=torch.float32, device=self.device)

    def _forward_policy(self, obs: np.ndarray, step: int):
        obs_tensor = torch.from_numpy(obs.reshape(1, -1).astype(np.float32)).to(self.device)
        with torch.no_grad():
            output = self.policy(obs_tensor, self._time_step_tensor(step))
        if not isinstance(output, (tuple, list)) or len(output) < 2:
            raise RuntimeError("Expected policy.pt to return actions (at minimum).")
        return output

    def _warm_up_policy(self) -> None:
        dummy_obs = np.zeros(OBS_DIM, dtype=np.float32)
        output = self._forward_policy(dummy_obs, self.start_step)
        actions = output[0].squeeze(0)
        if actions.ndim != 1 or actions.shape[0] != NUM_ACTIONS:
            raise RuntimeError(f"Policy action shape mismatch: expected ({NUM_ACTIONS},), got {tuple(actions.shape)}")
        self.get_logger().info("Neural network warmed up and ready.")

    def imu_callback(self, msg: ImuInfo) -> None:
        self.imu_data = msg

    def joint_callback(self, msg: JointState) -> None:
        self.joint_data = msg
        if self.imu_data is None:
            return

        self.step_counter += 1
        if self.step_counter % self.control_decimation == 0:
            self.update()

    def _joint_arrays_ros(self) -> tuple[np.ndarray, np.ndarray] | None:
        if self.joint_data is None:
            return None
        if len(self.joint_data.position) < NUM_ACTIONS or len(self.joint_data.velocity) < NUM_ACTIONS:
            return None
        q_ros = np.asarray(self.joint_data.position[:NUM_ACTIONS], dtype=np.float32)
        dq_ros = np.asarray(self.joint_data.velocity[:NUM_ACTIONS], dtype=np.float32)
        return q_ros, dq_ros

    def _update_yaw_alignment(self, base_quat_wxyz: np.ndarray, ref_anchor_quat_wxyz: np.ndarray) -> None:
        if self.has_yaw_alignment:
            return

        ref_rot_w = quat_to_rotmat(ref_anchor_quat_wxyz)
        body_rot_w = quat_to_rotmat(base_quat_wxyz)
        ref_yaw = float(np.arctan2(ref_rot_w[1, 0], ref_rot_w[0, 0]))
        body_yaw = float(np.arctan2(body_rot_w[1, 0], body_rot_w[0, 0]))

        self.ref_init_yaw_rot = yaw_rotmat(ref_yaw)
        self.body_init_yaw_rot = yaw_rotmat(body_yaw)
        self.has_yaw_alignment = True

    def _motion_anchor_ori_b(self, base_quat_wxyz: np.ndarray, ref_anchor_quat_wxyz: np.ndarray) -> np.ndarray:
        body_rot_w = quat_to_rotmat(base_quat_wxyz)
        ref_rot_w = quat_to_rotmat(ref_anchor_quat_wxyz)

        ref_aligned = self.ref_init_yaw_rot.T @ ref_rot_w
        body_aligned = self.body_init_yaw_rot.T @ body_rot_w
        anchor_ori_rot_b = body_aligned.T @ ref_aligned
        return anchor_ori_rot_b[:, :2].reshape(-1).astype(np.float32)

    def _build_observation(
        self,
        q_ros: np.ndarray,
        dq_ros: np.ndarray,
        base_quat_wxyz: np.ndarray,
        base_ang_vel: np.ndarray,
        reference: dict[str, np.ndarray],
    ) -> np.ndarray:
        ref_anchor_quat = reference["body_quat_w"]
        if ref_anchor_quat.ndim > 1:
            ref_anchor_quat = ref_anchor_quat[0]
        self._update_yaw_alignment(base_quat_wxyz, ref_anchor_quat)

        q_policy = q_ros[POLICY_TO_ROS]
        dq_policy = dq_ros[POLICY_TO_ROS]
        joint_pos_obs = q_policy - self.default_joint_pos_policy
        joint_vel_obs = dq_policy * self.joint_vel_scale

        obs = np.concatenate(
            [
                reference["joint_pos"],
                reference["joint_vel"],
                self._motion_anchor_ori_b(base_quat_wxyz, ref_anchor_quat),
                base_ang_vel * self.base_ang_vel_scale,
                joint_pos_obs,
                joint_vel_obs,
                self.last_action_policy,
            ],
            dtype=np.float32,
        )
        if obs.shape != (OBS_DIM,):
            raise RuntimeError(f"Observation shape mismatch: expected ({OBS_DIM},), got {obs.shape}")
        return obs

    def _action_policy_to_ros(self, action_policy: np.ndarray) -> np.ndarray:
        target_policy = self.default_joint_pos_policy + self.action_scale_policy * action_policy
        return target_policy[ROS_TO_POLICY].astype(np.float32)

    def _build_joint_command(
        self,
        position_ros: np.ndarray,
        velocity_ros: np.ndarray | None = None,
        stiffness_ros: np.ndarray | None = None,
        damping_ros: np.ndarray | None = None,
    ) -> JointCommand:
        velocity = np.zeros(NUM_ACTIONS, dtype=np.float32) if velocity_ros is None else velocity_ros.astype(np.float32)
        zeros = [0.0] * NUM_ACTIONS

        _stiffness = stiffness_ros if stiffness_ros is not None else self.joint_stiffness_ros
        _damping = damping_ros if damping_ros is not None else self.joint_damping_ros

        cmd = JointCommand()
        if hasattr(cmd, "header"):
            cmd.header.stamp = self.get_clock().now().to_msg()
        if hasattr(cmd, "name"):
            cmd.name = list(PM01_JOINT_NAMES_ROS)
        cmd.position = [float(value) for value in position_ros[:NUM_ACTIONS]]
        cmd.velocity = [float(value) for value in velocity[:NUM_ACTIONS]]
        set_torque_feedforward(cmd, zeros)
        if hasattr(cmd, "torque"):
            cmd.torque = zeros
        cmd.stiffness = [float(value) for value in _stiffness]
        cmd.damping = [float(value) for value in _damping]
        if hasattr(cmd, "parallel_parser_type"):
            cmd.parallel_parser_type = 0
        return cmd

    def _run_ready(self, q_ros: np.ndarray) -> None:
        if self.ready_start_ros is None:
            self.ready_start_ros = q_ros.copy()
            self.ready_elapsed = 0.0
            self.get_logger().info("Ready interpolation started.")

        ready_target_ros = self.first_ref_joint_policy[ROS_TO_POLICY]
        q_des, qd_des = quintic_interpolate(
            self.ready_start_ros,
            ready_target_ros,
            self.ready_duration,
            self.ready_elapsed,
        )
        self.pub_cmd.publish(self._build_joint_command(q_des, qd_des, READY_STIFFNESS_ROS, READY_DAMPING_ROS))

        self.ready_elapsed += self.control_period
        if self.ready_elapsed >= self.ready_duration:
            self.mode = "policy"
            self.policy_step = self.start_step
            self.last_action_policy.fill(0.0)
            self.has_yaw_alignment = False
            self.get_logger().info("Ready interpolation finished. Entering policy mode.")

    def update(self) -> None:
        joint_arrays = self._joint_arrays_ros()
        if joint_arrays is None or self.imu_data is None:
            return

        q_ros, dq_ros = joint_arrays
        if self.mode == "ready":
            self._run_ready(q_ros)
            return

        if self.auto_stop and self.motion_frame_count > 0 and self.policy_step >= self.motion_frame_count:
            self.pub_cmd.publish(self._build_joint_command(q_ros))
            return

        step = self.policy_step
        if self.motion_frame_count > 0:
            step = min(step, self.motion_frame_count - 1)

        base_quat_wxyz = extract_quat_wxyz(self.imu_data)
        base_ang_vel = vector3_to_np(self.imu_data.angular_velocity)
        reference = self._get_reference(step)
        obs = self._build_observation(q_ros, dq_ros, base_quat_wxyz, base_ang_vel, reference)

        output = self._forward_policy(obs, step)
        action_policy = output[0].squeeze(0).detach().cpu().numpy().astype(np.float32)
        if action_policy.shape != (NUM_ACTIONS,):
            self.get_logger().error(f"Policy action shape mismatch at runtime: {action_policy.shape}")
            return

        self.last_action_policy = action_policy.copy()
        action_ros = self._action_policy_to_ros(action_policy)
        self.pub_cmd.publish(self._build_joint_command(action_ros))
        self.policy_step += 1


def parse_args(argv: list[str]) -> tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(
        description="Deploy PM01 dance mimic TorchScript policy over ROS2 hardware topics."
    )
    parser.add_argument("--policy-path", type=Path, default=DEFAULT_POLICY_PATH)
    parser.add_argument("--trajectory-path", type=Path, default=DEFAULT_TRAJECTORY_PATH)
    parser.add_argument("--imu-topic", default="/hardware/imu_info")
    parser.add_argument("--joint-state-topic", default="/hardware/joint_state")
    parser.add_argument("--joint-command-topic", default="/hardware/joint_command")
    parser.add_argument("--simulation-dt", type=float, default=0.001)
    parser.add_argument("--control-decimation", type=int, default=20)
    parser.add_argument("--ready-duration", type=float, default=3.0)
    parser.add_argument("--start-step", type=int, default=0)
    parser.add_argument("--auto-stop", action="store_true")
    parser.add_argument("--base-ang-vel-scale", type=float, default=1.0)
    parser.add_argument("--joint-vel-scale", type=float, default=1.0)
    return parser.parse_known_args(argv)


def main(args=None) -> None:
    parsed_args, ros_args = parse_args(sys.argv[1:] if args is None else args)

    node = None
    try:
        rclpy.init(args=ros_args)
        node = PM01DanceMimicDeployNode(
            policy_path=parsed_args.policy_path.resolve(),
            trajectory_path=parsed_args.trajectory_path.resolve() if parsed_args.trajectory_path else None,
            imu_topic=parsed_args.imu_topic,
            joint_state_topic=parsed_args.joint_state_topic,
            joint_command_topic=parsed_args.joint_command_topic,
            simulation_dt=parsed_args.simulation_dt,
            control_decimation=parsed_args.control_decimation,
            ready_duration=parsed_args.ready_duration,
            start_step=parsed_args.start_step,
            auto_stop=parsed_args.auto_stop,
            base_ang_vel_scale=parsed_args.base_ang_vel_scale,
            joint_vel_scale=parsed_args.joint_vel_scale,
        )
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
