#!/usr/bin/env python3
from __future__ import annotations

import argparse
import signal
import sys
import time

try:
    import numpy as np
except ModuleNotFoundError:
    np = None

try:
    import rclpy
    from builtin_interfaces.msg import Duration
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
except ModuleNotFoundError:
    rclpy = None
    Duration = None
    JointState = None
    Float64MultiArray = None
    JointTrajectory = None
    JointTrajectoryPoint = None

    class Node:  # type: ignore[no-redef]
        pass


def ensure_runtime_dependencies() -> None:
    missing = []
    if np is None:
        missing.append("numpy")
    if (
        rclpy is None
        or Duration is None
        or JointState is None
        or Float64MultiArray is None
        or JointTrajectory is None
        or JointTrajectoryPoint is None
    ):
        missing.append("ROS 2 Python packages (rclpy, sensor_msgs, std_msgs, trajectory_msgs, builtin_interfaces)")
    if missing:
        raise RuntimeError(
            "pm01_real_warmup.py runtime dependencies are missing: "
            + ", ".join(missing)
            + ". Run this script from a ROS2 environment that also has numpy installed."
        )


def parse_float_list(raw_value: str) -> np.ndarray:
    values = [float(value.strip()) for value in raw_value.split(",") if value.strip()]
    return np.asarray(values, dtype=np.float32)


def quintic_interpolate(q0: np.ndarray, q1: np.ndarray, duration: float, t: float) -> np.ndarray:
    if duration <= 1e-8:
        return q1.astype(np.float32)
    tau = np.clip(t / duration, 0.0, 1.0)
    tau2 = tau * tau
    tau3 = tau2 * tau
    tau4 = tau3 * tau
    tau5 = tau4 * tau
    s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5
    return (q0 + s * (q1 - q0)).astype(np.float32)


class PM01RealWarmupNode(Node):
    def __init__(
        self,
        joint_state_topic: str,
        command_topic: str,
        command_type: str,
        joint_names: list[str],
        q_goal: np.ndarray,
        control_hz: float,
        duration: float,
        hold_duration: float,
        bias_threshold: float,
        position_tolerance: float,
        wait_timeout: float,
    ):
        super().__init__("pm01_real_warmup")
        self.joint_names = joint_names
        self.q_goal = q_goal.astype(np.float32)
        self.control_hz = control_hz
        self.duration = duration
        self.hold_duration = hold_duration
        self.bias_threshold = bias_threshold
        self.position_tolerance = position_tolerance
        self.wait_timeout = wait_timeout
        self.command_topic = command_topic
        self.command_type = command_type
        self.current_joint_positions: dict[str, float] = {}
        self.q_init: np.ndarray | None = None
        self.subscription = self.create_subscription(JointState, joint_state_topic, self._joint_state_callback, 10)
        self.publisher = None
        if command_topic:
            if command_type == "joint_state":
                self.publisher = self.create_publisher(JointState, command_topic, 10)
            elif command_type == "float64_multi_array":
                self.publisher = self.create_publisher(Float64MultiArray, command_topic, 10)
            elif command_type == "joint_trajectory":
                self.publisher = self.create_publisher(JointTrajectory, command_topic, 10)
            else:
                raise ValueError(
                    "Unsupported command_type='"
                    + command_type
                    + "'. Use joint_state, float64_multi_array, or joint_trajectory."
                )

    def _joint_state_callback(self, msg: JointState) -> None:
        for name, position in zip(msg.name, msg.position):
            self.current_joint_positions[name] = position

    def get_current_joint_positions(self) -> np.ndarray | None:
        if not all(name in self.current_joint_positions for name in self.joint_names):
            return None
        return np.asarray([self.current_joint_positions[name] for name in self.joint_names], dtype=np.float32)

    def wait_for_initial_state(self) -> np.ndarray:
        deadline = time.monotonic() + self.wait_timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            current = self.get_current_joint_positions()
            if current is not None:
                self.q_init = current
                max_bias = float(np.max(np.abs(current - self.q_goal)))
                if max_bias > self.bias_threshold:
                    self.get_logger().warning(
                        f"Warmup initial bias is large: max |q_init-q_goal| = {max_bias:.3f} rad "
                        f"> threshold {self.bias_threshold:.3f} rad. Continue anyway."
                    )
                else:
                    self.get_logger().info(f"Warmup initial bias: max |q_init-q_goal| = {max_bias:.3f} rad")
                return current
        raise TimeoutError(f"Timed out waiting for full joint state on {self.subscription.topic_name}")

    def publish_command(self, q_cmd: np.ndarray) -> None:
        if self.publisher is None:
            return
        if self.command_type == "joint_state":
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(self.joint_names)
            msg.position = q_cmd.tolist()
            self.publisher.publish(msg)
            return
        if self.command_type == "float64_multi_array":
            msg = Float64MultiArray()
            msg.data = q_cmd.tolist()
            self.publisher.publish(msg)
            return
        msg = JointTrajectory()
        msg.joint_names = list(self.joint_names)
        point = JointTrajectoryPoint()
        point.positions = q_cmd.tolist()
        point.time_from_start = Duration(sec=0, nanosec=int(1e9 / max(self.control_hz, 1.0)))
        msg.points = [point]
        self.publisher.publish(msg)

    def run(self) -> int:
        self.wait_for_initial_state()
        if self.publisher is None:
            self.get_logger().warning(
                "No command_topic configured. Warmup node will monitor interpolation timing and joint convergence only."
            )
        period = 1.0 / max(self.control_hz, 1e-6)
        start = time.monotonic()
        total_duration = self.duration + self.hold_duration
        while True:
            now = time.monotonic()
            elapsed = now - start
            if elapsed >= total_duration:
                break
            rclpy.spin_once(self, timeout_sec=0.0)
            if elapsed <= self.duration:
                q_cmd = quintic_interpolate(self.q_init, self.q_goal, self.duration, elapsed)
            else:
                q_cmd = self.q_goal
            self.publish_command(q_cmd)
            sleep_time = period - (time.monotonic() - now)
            if sleep_time > 0:
                time.sleep(sleep_time)

        deadline = time.monotonic() + max(period, 0.1)
        current = self.get_current_joint_positions()
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            latest = self.get_current_joint_positions()
            if latest is not None:
                current = latest
        if current is None:
            self.get_logger().warning("No joint state available at warmup exit; cannot evaluate final error.")
            return 0
        max_error = float(np.max(np.abs(current - self.q_goal)))
        if max_error > self.position_tolerance:
            self.get_logger().warning(
                f"Warmup finished with max |q-q_goal| = {max_error:.3f} rad, above tolerance {self.position_tolerance:.3f}. Continue anyway."
            )
        else:
            self.get_logger().info(f"Warmup converged within tolerance: max error = {max_error:.3f} rad")
        return 0


def main() -> None:
    parser = argparse.ArgumentParser(description="Run PM01 joint-space warmup as a standalone ROS2 node.")
    parser.add_argument("--joint-state-topic", required=True, help="Joint state topic providing current PM01 joint positions.")
    parser.add_argument(
        "--command-topic",
        default="",
        help="Optional topic used to publish warmup targets. Leave empty for monitor-only mode.",
    )
    parser.add_argument(
        "--command-type",
        default="joint_state",
        choices=("joint_state", "float64_multi_array", "joint_trajectory"),
        help="Message type used on --command-topic.",
    )
    parser.add_argument("--joint-names", required=True, help="Comma-separated PM01 joint names in command order.")
    parser.add_argument("--target", required=True, help="Comma-separated warmup joint target in the same order as --joint-names.")
    parser.add_argument("--control-hz", type=float, default=50.0, help="Warmup publish frequency.")
    parser.add_argument("--duration", type=float, default=2.0, help="Interpolation duration in seconds.")
    parser.add_argument("--hold-duration", type=float, default=0.2, help="Target hold duration after interpolation.")
    parser.add_argument("--bias-threshold", type=float, default=1.5, help="Warn if max |q_init-q_goal| exceeds this threshold.")
    parser.add_argument("--position-tolerance", type=float, default=0.08, help="Final max position error tolerance.")
    parser.add_argument("--wait-timeout", type=float, default=30.0, help="Timeout while waiting for initial full joint state.")
    args = parser.parse_args()

    ensure_runtime_dependencies()

    joint_names = [name.strip() for name in args.joint_names.split(",") if name.strip()]
    q_goal = parse_float_list(args.target)
    if q_goal.shape != (len(joint_names),):
        raise ValueError(
            f"Target dimension mismatch: got {q_goal.shape}, expected ({len(joint_names)},)"
        )

    rclpy.init()
    node = PM01RealWarmupNode(
        joint_state_topic=args.joint_state_topic,
        command_topic=args.command_topic,
        command_type=args.command_type,
        joint_names=joint_names,
        q_goal=q_goal,
        control_hz=args.control_hz,
        duration=args.duration,
        hold_duration=args.hold_duration,
        bias_threshold=args.bias_threshold,
        position_tolerance=args.position_tolerance,
        wait_timeout=args.wait_timeout,
    )

    def _handle_signal(signum, _frame):
        node.get_logger().info(f"Received signal {signum}, shutting down warmup node.")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(130)

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    try:
        raise SystemExit(node.run())
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
