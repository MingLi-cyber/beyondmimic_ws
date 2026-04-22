#!/usr/bin/env python3

from __future__ import annotations

import argparse
import signal
import subprocess
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
import torch
from joint_interfaces.msg import JointCommand
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import Imu, JointState

try:
    from .l1_policy_debug import L1PolicyDebugPublishers
    from .l1_policy_runtime import (
        build_joint_layout_maps,
        extract_joint_arrays,
        get_gait_phase,
        get_projected_gravity,
        load_config,
        normalize_keyword_config,
        ramp,
        repo_root,
        resolve_repo_path,
        validate_joint_layout,
    )
except ImportError:
    from l1_policy_debug import L1PolicyDebugPublishers
    from l1_policy_runtime import (
        build_joint_layout_maps,
        extract_joint_arrays,
        get_gait_phase,
        get_projected_gravity,
        load_config,
        normalize_keyword_config,
        ramp,
        repo_root,
        resolve_repo_path,
        validate_joint_layout,
    )


class L1PolicyInferenceNode(Node):
    def __init__(self, config_path: Path):
        super().__init__("l1_policy_inference")

        self.config_path = config_path
        self.config = load_config(config_path)

        self.policy_path = resolve_repo_path(self.config["policy_file"])
        self.num_actions = int(self.config["num_actions"])
        self.num_observations = int(self.config["num_observations"])
        self.control_period = float(self.config["simulation_dt"]) * int(
            self.config["control_decimation"]
        )
        self.command_target = np.asarray(self.config["command"], dtype=np.float32)
        self.command = np.zeros_like(self.command_target)

        obs_scale = self.config["obs_scale"]
        self.lin_vel_scale = float(obs_scale["lin_vel"])
        self.ang_vel_scale = float(obs_scale["ang_vel"])
        self.dof_pos_scale = float(obs_scale["dof_pos"])
        self.dof_vel_scale = float(obs_scale["dof_vel"])
        self.quat_scale = float(obs_scale["quat"])
        self.action_scale_target = float(self.config["action_scale"])
        self.action_scale = np.zeros_like(self.action_scale_target)


        self.isaac_joint_names = [
            str(name) for name in self.config["isaac_joint_name"]
        ]
        self.default_joint_pos_keywords = normalize_keyword_config(
            self.config["default_joint_pos"], "default_joint_pos"
        )
        self.joint_kp_keywords = normalize_keyword_config(
            self.config["joint_kp"], "joint_kp"
        )
        self.joint_kd_keywords = normalize_keyword_config(
            self.config["joint_kd"], "joint_kd"
        )
        self.default_pos_by_name: dict[str, float] = {}
        self.kp_by_name: dict[str, float] = {}
        self.kd_by_name: dict[str, float] = {}
        self.default_pos_isaac: np.ndarray | None = None

        validate_joint_layout(self.isaac_joint_names, self.num_actions)

        self.gait_period = float(self.config["gait"]["period"])

        self.device = torch.device(
            "cuda" if torch.cuda.is_available() else "cpu"
        )
        self.policy = torch.jit.load(
            str(self.policy_path), map_location=self.device
        )
        self.policy.eval().to(self.device)

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.sub_imu = self.create_subscription(
            Imu, "/hardware/imu_info", self.imu_callback, qos
        )
        self.sub_joint = self.create_subscription(
            JointState, "/hardware/joint_state", self.joint_callback, qos
        )
        self.pub_cmd = self.create_publisher(
            JointCommand, "/hardware/joint_command", 10
        )
        self.debug_publishers = L1PolicyDebugPublishers(
            self, self.isaac_joint_names
        )

        self.imu_msg: Imu | None = None
        self.joint_state_msg: JointState | None = None
        self.last_action_isaac = np.zeros(self.num_actions, dtype=np.float32)
        self.action_filtered = np.zeros(self.num_actions, dtype=np.float32)
        self.control_step = 0
        self.reported_missing_joint_set = False
        self.reported_output_joint_order = False
        self.reported_bad_observation = False

        self.timer = self.create_timer(self.control_period, self.update)
        self.get_logger().info(f"Loaded policy from {self.policy_path}")
        self.get_logger().info(
            f"Control period: {self.control_period:.4f}s, actions: {self.num_actions}, "
            f"observations: {self.num_observations}"
        )

    def initialize_joint_layout(self, msg: JointState) -> bool:
        try:
            (
                self.default_pos_by_name,
                self.kp_by_name,
                self.kd_by_name,
                self.default_pos_isaac,
            ) = build_joint_layout_maps(
                list(msg.name),
                self.isaac_joint_names,
                self.num_actions,
                self.default_joint_pos_keywords,
                self.joint_kp_keywords,
                self.joint_kd_keywords,
            )
        except ValueError as exc:
            self.get_logger().error(str(exc))
            return False

        self.get_logger().info(
            "Initialized MuJoCo joint order from JointState.name: "
            + ", ".join(msg.name)
        )
        return True

    def imu_callback(self, msg: Imu) -> None:
        self.imu_msg = msg

    def joint_callback(self, msg: JointState) -> None:
        self.joint_state_msg = msg
        if self.default_pos_isaac is None:
            self.initialize_joint_layout(msg)

    def build_observation(self) -> np.ndarray | None:
        if (
            self.imu_msg is None
            or self.joint_state_msg is None
            or self.default_pos_isaac is None
        ):
            return None

        try:
            joint_pos_isaac, joint_vel_isaac = extract_joint_arrays(
                self.joint_state_msg, self.isaac_joint_names
            )
        except ValueError as exc:
            if not self.reported_missing_joint_set:
                self.get_logger().warn(str(exc))
                self.reported_missing_joint_set = True
            return None
        self.reported_missing_joint_set = False

        q = self.imu_msg.orientation
        quat = np.asarray([q.w, q.x, q.y, q.z], dtype=np.float32)
        projected_gravity = get_projected_gravity(quat)
        base_ang_vel = (
            np.asarray(
                [
                    self.imu_msg.angular_velocity.x,
                    self.imu_msg.angular_velocity.y,
                    self.imu_msg.angular_velocity.z,
                ],
                dtype=np.float32,
            )
            * self.ang_vel_scale
        )
        gait_phase = get_gait_phase(
            self.control_step, self.control_period, self.gait_period
        )
        self.debug_publishers.publish_observation_terms(
            base_ang_vel, projected_gravity, self.last_action_isaac, gait_phase
        )

        dof_pos = (
            joint_pos_isaac - self.default_pos_isaac
        ) * self.dof_pos_scale
        dof_vel = joint_vel_isaac * self.dof_vel_scale

        # obs_parts = [
        #     base_ang_vel,
        #     projected_gravity,
        #     self.command,
        #     dof_pos,
        #     dof_vel,
        #     self.last_action_isaac,
        #     gait_phase,
        # ]
        obs_parts = [
            dof_pos,
            dof_vel,
            self.last_action_isaac,
            base_ang_vel,
            self.command,
            projected_gravity,
        ]

        obs = np.concatenate(obs_parts, axis=0).astype(np.float32)
        if obs.shape[0] != self.num_observations:
            if not self.reported_bad_observation:
                self.get_logger().error(
                    f"Observation length mismatch: expected {self.num_observations}, got {obs.shape[0]}"
                )
                self.reported_bad_observation = True
            return None

        self.reported_bad_observation = False
        return obs

    def publish_joint_command(self, action_isaac: np.ndarray) -> None:
        if self.default_pos_isaac is None or self.joint_state_msg is None:
            return

        try:
            joint_pos_isaac, joint_vel_isaac = extract_joint_arrays(
                self.joint_state_msg, self.isaac_joint_names
            )
        except ValueError as exc:
            self.get_logger().warn(str(exc))
            return

        if not self.reported_output_joint_order:
            self.get_logger().info(
                "Publishing JointCommand in isaac_joint_name order: "
                + ", ".join(self.isaac_joint_names)
            )
            self.reported_output_joint_order = True

        cmd = JointCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(self.isaac_joint_names)
        # self.action_filtered = 0.2 * action_isaac + 0.8 * self.action_filtered
        # cmd_pos_isaac = self.default_pos_isaac + self.action_filtered * self.action_scale
        self.action_scale = ramp(self.action_scale, self.action_scale_target, 0.01)
        cmd_pos_isaac = self.default_pos_isaac + action_isaac * self.action_scale
        kp_isaac = np.asarray(
            [self.kp_by_name[name] for name in self.isaac_joint_names],
            dtype=np.float32,
        )
        kd_isaac = np.asarray(
            [self.kd_by_name[name] for name in self.isaac_joint_names],
            dtype=np.float32,
        )
        cmd_torque_isaac = kp_isaac * (cmd_pos_isaac - joint_pos_isaac) - kd_isaac * joint_vel_isaac

        cmd.position = [float(value) for value in cmd_pos_isaac]
        cmd.velocity = [0.0] * self.num_actions
        cmd.torque = [float(value) for value in cmd_torque_isaac]
        cmd.torque_feedforward = [0.0] * self.num_actions
        cmd.stiffness = [float(value) for value in kp_isaac]
        cmd.damping = [float(value) for value in kd_isaac]
        self.pub_cmd.publish(cmd)
        self.debug_publishers.publish_joint_command(cmd)

    def update(self) -> None:
        # self.command = ramp(self.command, self.command_target, 0.01)
        obs = self.build_observation()
        if obs is None:
            return

        with torch.inference_mode():
            action_isaac = (
                self.policy(torch.from_numpy(obs).unsqueeze(0).to(self.device))
                .squeeze(0)
                .detach()
                .cpu()
                .numpy()
                .astype(np.float32)
            )

        if action_isaac.shape[0] != self.num_actions:
            self.get_logger().error(
                f"Policy output size mismatch: expected {self.num_actions}, got {action_isaac.shape[0]}"
            )
            return

        self.last_action_isaac = action_isaac.copy()
        self.publish_joint_command(action_isaac)
        self.control_step += 1


def parse_args() -> argparse.Namespace:
    default_config = repo_root() / "src/deploy/config/l1/param/inference_99.yaml"
    parser = argparse.ArgumentParser(
        description="Run L1 TorchScript policy inference and publish JointCommand."
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=default_config,
        help=f"Path to inference yaml (default: {default_config})",
    )
    parser.add_argument(
        "--record-bag",
        action="store_true",
        default=True,
        help="Record all ROS topics to <repo_root>/data/sim/<timestamp>/",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config_path = args.config.resolve()

    bag_proc = None
    if args.record_bag:
        bag_dir = (
            repo_root()
            / "data"
            / "sim"
            / datetime.now().strftime("%Y%m%d_%H%M%S")
        )
        bag_dir.parent.mkdir(parents=True, exist_ok=True)
        bag_proc = subprocess.Popen(
            ["ros2", "bag", "record", "-a", "-o", str(bag_dir)],
        )

    rclpy.init()
    node = L1PolicyInferenceNode(config_path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if bag_proc is not None and bag_proc.poll() is None:
            bag_proc.send_signal(signal.SIGINT)
            bag_proc.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
