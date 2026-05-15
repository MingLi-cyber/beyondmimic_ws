#!/usr/bin/env python3
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import numpy as np
import yaml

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

NUM_ACTIONS = 24
OBS_DIM = 129


def _load_config(mimic_name: str) -> dict:
    """Load motion config from deploy/config/<mimic_name>.yaml.

    Loads default.yaml first (joint layout, ready PD), then overlays the
    motion-specific config. Returns a dict with resolved paths, policy-order
    numpy arrays, joint name tuples, and ROS/policy index mappings.
    """
    config_dir = Path(__file__).resolve().parent / "config"
    base_path = config_dir / "default.yaml"
    motion_path = config_dir / f"{mimic_name}.yaml"

    if not base_path.is_file():
        raise FileNotFoundError(f"Base config not found: {base_path}")
    if not motion_path.is_file():
        available = [
            p.stem for p in sorted(config_dir.glob("*.yaml"))
            if p.stem != "default"
        ]
        raise FileNotFoundError(
            f"Config not found: {motion_path}\nAvailable: {available}"
        )

    with open(base_path) as f:
        cfg = yaml.safe_load(f)
    with open(motion_path) as f:
        cfg.update(yaml.safe_load(f))

    # Extract joint name tuples.
    joint_names_ros = tuple(cfg.pop("joint_names_ros"))
    joint_names_policy = tuple(cfg.pop("joint_names_policy"))
    cfg["joint_names_ros"] = joint_names_ros
    cfg["joint_names_policy"] = joint_names_policy

    # Build ROS ↔ policy index mappings.
    ros_name_to_index = {name: i for i, name in enumerate(joint_names_ros)}
    cfg["policy_to_ros"] = np.array(
        [ros_name_to_index[name] for name in joint_names_policy], dtype=np.int64
    )
    cfg["ros_to_policy"] = np.argsort(cfg["policy_to_ros"])

    # Convert joint-name-keyed dicts to policy-order numpy arrays.
    for key in ("default_joint_pos_policy", "action_scale_policy",
                "joint_stiffness_policy", "joint_damping_policy"):
        cfg[key] = np.array(
            [float(cfg[key][name]) for name in joint_names_policy], dtype=np.float32,
        )

    # Build ready PD arrays in ROS order.
    cfg["ready_stiffness_ros"] = np.array(
        [float(cfg["ready_stiffness"][name]) for name in joint_names_ros], dtype=np.float32,
    )
    cfg["ready_damping_ros"] = np.array(
        [float(cfg["ready_damping"][name]) for name in joint_names_ros], dtype=np.float32,
    )

    # Resolve asset-relative paths.
    cfg["policy_path"] = ASSETS_DIR / cfg["policy_subpath"]
    cfg["trajectory_path"] = ASSETS_DIR / cfg["trajectory_subpath"]
    return cfg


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


class PM01MimicDeployNode(Node):
    def __init__(
        self,
        config: dict,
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
        super().__init__(config["ros_node_name"])

        self._joint_names_ros = config["joint_names_ros"]
        self._policy_to_ros = config["policy_to_ros"]
        self._ros_to_policy = config["ros_to_policy"]
        self._ready_stiffness_ros = config["ready_stiffness_ros"]
        self._ready_damping_ros = config["ready_damping_ros"]

        if not policy_path.is_file():
            raise FileNotFoundError(f"Policy file not found: {policy_path}")

        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.policy = torch.jit.load(str(policy_path), map_location=self.device)
        self.policy.eval().to(self.device)

        self.trajectory_path = trajectory_path
        self.motion_frame_count = self._load_motion_frame_count(trajectory_path)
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

        self.default_joint_pos_policy = config["default_joint_pos_policy"].copy()
        self.action_scale_policy = config["action_scale_policy"].copy()
        self.joint_stiffness_policy = config["joint_stiffness_policy"].copy()
        self.joint_damping_policy = config["joint_damping_policy"].copy()

        self.default_joint_pos_ros = self.default_joint_pos_policy[self._ros_to_policy]
        self.joint_stiffness_ros = self.joint_stiffness_policy[self._ros_to_policy]
        self.joint_damping_ros = self.joint_damping_policy[self._ros_to_policy]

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
            config["log_message"]
            + ": path=%s, device=%s, obs_dim=%d, control_period=%.4fs, "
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

    def _load_motion_frame_count(self, trajectory_path: Path | None) -> int:
        if trajectory_path is None or not trajectory_path.is_file():
            return 0
        with np.load(str(trajectory_path)) as data:
            if "joint_pos" not in data:
                return 0
            joint_pos = data["joint_pos"]
            return int(joint_pos.shape[0]) if joint_pos.ndim >= 1 else 0

    def _time_step_tensor(self, step: int) -> torch.Tensor:
        return torch.tensor([[float(step)]], dtype=torch.float32, device=self.device)

    def _forward_policy(self, obs: np.ndarray, step: int):
        obs_tensor = torch.from_numpy(obs.reshape(1, -1).astype(np.float32)).to(self.device)
        with torch.no_grad():
            output = self.policy(obs_tensor, self._time_step_tensor(step))
        if not isinstance(output, (tuple, list)) or len(output) < 5:
            raise RuntimeError("Expected policy.pt to return actions plus embedded motion reference tensors.")
        return output

    def _get_reference(self, step: int) -> dict[str, np.ndarray]:
        zero_obs = np.zeros(OBS_DIM, dtype=np.float32)
        output = self._forward_policy(zero_obs, step)
        return {
            "joint_pos": output[1].squeeze(0).detach().cpu().numpy().astype(np.float32),
            "joint_vel": output[2].squeeze(0).detach().cpu().numpy().astype(np.float32),
            "body_quat_w": output[4].squeeze(0).detach().cpu().numpy().astype(np.float32),
        }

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

        q_policy = q_ros[self._policy_to_ros]
        dq_policy = dq_ros[self._policy_to_ros]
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
        return target_policy[self._ros_to_policy].astype(np.float32)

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
            cmd.name = list(self._joint_names_ros)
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

        ready_target_ros = self.first_ref_joint_policy[self._ros_to_policy]
        q_des, qd_des = quintic_interpolate(
            self.ready_start_ros,
            ready_target_ros,
            self.ready_duration,
            self.ready_elapsed,
        )
        self.pub_cmd.publish(self._build_joint_command(
            q_des, qd_des, self._ready_stiffness_ros, self._ready_damping_ros,
        ))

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
        description="Deploy PM01 mimic TorchScript policy over ROS2 hardware topics."
    )
    parser.add_argument("--mimic", choices=["dance", "fight", "fight2"], default="dance",
                        help="Motion config to load from deploy/config/<name>.yaml")
    parser.add_argument("--policy-path", type=Path, default=None,
                        help="Override policy.pt path from config")
    parser.add_argument("--trajectory-path", type=Path, default=None,
                        help="Override trajectory NPZ path from config")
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

    config = _load_config(parsed_args.mimic)
    policy_path = (parsed_args.policy_path or config["policy_path"]).resolve()
    trajectory_path = parsed_args.trajectory_path or config["trajectory_path"]
    if trajectory_path is not None:
        trajectory_path = trajectory_path.resolve()

    node = None
    try:
        rclpy.init(args=ros_args)
        node = PM01MimicDeployNode(
            config=config,
            policy_path=policy_path,
            trajectory_path=trajectory_path,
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
