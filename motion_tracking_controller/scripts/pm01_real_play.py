#!/usr/bin/env python3
from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

try:
    import yaml
except ModuleNotFoundError:
    yaml = None

try:
    import numpy as np
except ModuleNotFoundError:
    np = None

try:
    import rclpy
    from builtin_interfaces.msg import Duration
    from controller_manager_msgs.srv import SwitchController
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
except ModuleNotFoundError:
    rclpy = None
    Duration = None
    SwitchController = None
    JointState = None

    class Node:  # type: ignore[no-redef]
        pass

WORKSPACE_ROOT = Path("/home/dex/beyondmimic_ws")
DEFAULT_CONFIG_PATH = WORKSPACE_ROOT / "motion_tracking_controller" / "config" / "pm01" / "real_play" / "walk_wse.yaml"
DEFAULT_WARMUP_SCRIPT = WORKSPACE_ROOT / "motion_tracking_controller" / "scripts" / "pm01_real_warmup.py"
PM01_DESCRIPTION_CANDIDATES = (
    WORKSPACE_ROOT / "pm01_native_sdk" / "assets" / "resource" / "robot" / "pm01_edu" / "urdf" / "serial_pm01_edu.urdf",
    WORKSPACE_ROOT / "GMR" / "assets" / "engineai_pm01" / "urdf" / "serial_pm_v2.urdf",
)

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

PM01_POLICY_JOINT_NAMES = (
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

# Mapping between policy output order and MuJoCo/robot joint order.
NAME_TO_MUJOCO_INDEX = {name: idx for idx, name in enumerate(PM01_JOINT_NAMES)}
POLICY_TO_MUJOCO = tuple(NAME_TO_MUJOCO_INDEX[name] for name in PM01_POLICY_JOINT_NAMES)


@dataclass
class PM01RealPlayConfig:
    """Runtime configuration for real-robot play/warmup handoff."""

    name: str
    robot_type: str
    launch_file: Path
    policy_path: Path
    motion_file: Path
    network_interface: str
    pm01_description_path: str
    controller_manager_name: str
    joint_state_topic: str
    control_hz: float
    start_step: int
    warmup_command_topic: str
    warmup_command_type: str
    warmup_wait_timeout: float
    warmup_duration: float
    warmup_hold_duration: float
    warmup_bias_threshold: float
    warmup_position_tolerance: float
    default_joint_pos: np.ndarray


def resolve_config_path(path_str: str, config_dir: Path) -> Path:
    """Resolve absolute paths with fallback to config-dir and workspace-root relative paths."""
    path = Path(path_str)
    if path.is_absolute():
        return path
    config_relative = (config_dir / path).resolve()
    if config_relative.exists():
        return config_relative
    return (WORKSPACE_ROOT / path).resolve()


def _require_joint_vector(data: dict, key: str) -> np.ndarray:
    """Load and validate a fixed-length joint vector in MuJoCo joint order."""
    value = np.asarray(data[key], dtype=np.float32)
    if value.shape != (len(PM01_JOINT_NAMES),):
        raise ValueError(
            f"Config key '{key}' must have {len(PM01_JOINT_NAMES)} values in MuJoCo joint order; got shape {value.shape}."
        )
    return value


def load_real_play_config(config_path: Path) -> PM01RealPlayConfig:
    """Parse YAML and build a strongly-typed runtime config object."""
    config_path = config_path.resolve()
    with config_path.open("r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)

    if not isinstance(raw, dict):
        raise ValueError(f"Invalid config format in {config_path}: expected a YAML mapping.")

    config_dir = config_path.parent
    return PM01RealPlayConfig(
        name=str(raw.get("name", config_path.stem)),
        robot_type=str(raw.get("robot_type", "pm01")),
        launch_file=resolve_config_path(raw["launch_file"], config_dir),
        policy_path=resolve_config_path(raw["policy_path"], config_dir),
        motion_file=resolve_config_path(raw["motion_file"], config_dir),
        network_interface=str(raw.get("network_interface", "")),
        pm01_description_path=str(raw.get("pm01_description_path", "")),
        controller_manager_name=str(raw.get("controller_manager_name", "/controller_manager")),
        joint_state_topic=str(raw.get("joint_state_topic", "/joint_states")),
        control_hz=float(raw.get("control_hz", 50.0)),
        start_step=int(raw.get("start_step", 0)),
        warmup_command_topic=str(raw.get("warmup_command_topic", "")),
        warmup_command_type=str(raw.get("warmup_command_type", "joint_state")),
        warmup_wait_timeout=float(raw.get("warmup_wait_timeout", 30.0)),
        warmup_duration=float(raw.get("warmup_duration", 2.0)),
        warmup_hold_duration=float(raw.get("warmup_hold_duration", 0.2)),
        warmup_bias_threshold=float(raw.get("warmup_bias_threshold", 1.5)),
        warmup_position_tolerance=float(raw.get("warmup_position_tolerance", 0.08)),
        default_joint_pos=_require_joint_vector(raw, "default_joint_pos"),
    )


def load_motion_first_joint_pos(motion_file: Path) -> np.ndarray:
    """Load first motion frame joint targets from npz (policy joint order)."""
    data = np.load(motion_file)
    if "joint_pos" not in data:
        raise KeyError(f"Motion file {motion_file} is missing key 'joint_pos'")
    joint_pos = np.asarray(data["joint_pos"], dtype=np.float32)
    if joint_pos.ndim != 2 or joint_pos.shape[1] != len(PM01_POLICY_JOINT_NAMES):
        raise ValueError(
            f"Motion file {motion_file} has invalid joint_pos shape {joint_pos.shape}; "
            f"expected (T, {len(PM01_POLICY_JOINT_NAMES)})"
        )
    if joint_pos.shape[0] == 0:
        raise ValueError(f"Motion file {motion_file} contains no frames")
    return joint_pos[0]


def build_standby_target(default_joint_pos: np.ndarray, motion_first_joint_pos: np.ndarray) -> np.ndarray:
    """Inject policy joint targets into default full-body joint vector."""
    target = default_joint_pos.copy()
    target[POLICY_TO_MUJOCO] = motion_first_joint_pos
    return target


def ensure_runtime_dependencies() -> None:
    """Fail fast with actionable dependency error messages."""
    missing = []
    if yaml is None:
        missing.append("PyYAML")
    if np is None:
        missing.append("numpy")
    if rclpy is None or Duration is None or SwitchController is None or JointState is None:
        missing.append("ROS 2 Python packages (rclpy, controller_manager_msgs, sensor_msgs, builtin_interfaces)")
    if missing:
        missing_str = ", ".join(missing)
        raise RuntimeError(
            "pm01_real_play.py runtime dependencies are missing: "
            f"{missing_str}. Run this script from a ROS2 environment that also has numpy installed."
        )


def resolve_pm01_description_path(config_path: str) -> Path | None:
    """Select explicit description path or fallback to known candidates."""
    if config_path:
        candidate = Path(config_path).expanduser().resolve()
        return candidate
    for candidate in PM01_DESCRIPTION_CANDIDATES:
        if candidate.is_file():
            return candidate
    return None


def encode_float_list(values: np.ndarray) -> str:
    """Encode ndarray as comma-separated float string for ROS2 launch CLI args."""
    return ",".join(f"{float(value):.8f}" for value in values.tolist())


class PM01RealPlayNode(Node):
    def __init__(self, joint_state_topic: str, controller_manager_name: str):
        super().__init__("pm01_real_play")
        # Latest joint sample cache keyed by joint name.
        self.joint_positions: dict[str, float] = {}
        self.subscription = self.create_subscription(JointState, joint_state_topic, self._joint_state_callback, 10)
        self.switch_client = self.create_client(
            SwitchController, f"{controller_manager_name.rstrip('/')}/switch_controller"
        )

    def _joint_state_callback(self, msg: JointState) -> None:
        # Keep the newest value for each named joint.
        for name, position in zip(msg.name, msg.position):
            self.joint_positions[name] = position

    def get_current_joint_positions(self) -> np.ndarray | None:
        # Return only when all PM01 joints are observed.
        if not all(name in self.joint_positions for name in PM01_JOINT_NAMES):
            return None
        return np.array([self.joint_positions[name] for name in PM01_JOINT_NAMES], dtype=np.float32)

    def wait_for_joint_state(self, timeout_sec: float, launch_proc: subprocess.Popen) -> np.ndarray:
        """Wait until full PM01 joint state is available while launch process is alive."""
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if launch_proc.poll() is not None:
                raise RuntimeError("real.launch.py exited before joint_states became available")
            rclpy.spin_once(self, timeout_sec=0.1)
            current = self.get_current_joint_positions()
            if current is not None:
                return current
        raise TimeoutError(f"Timed out waiting for full PM01 joint state on {self.subscription.topic_name}")

    def run_warmup_monitor(
        self,
        launch_proc: subprocess.Popen,
        q_goal: np.ndarray,
        duration: float,
        hold_duration: float,
        tolerance: float,
    ) -> np.ndarray:
        """Monitor warmup convergence and optionally hold for a short settle period."""
        warmup_deadline = time.monotonic() + duration
        current = self.get_current_joint_positions()
        while time.monotonic() < warmup_deadline:
            if launch_proc.poll() is not None:
                raise RuntimeError("real.launch.py exited during warmup")
            rclpy.spin_once(self, timeout_sec=0.05)
            latest = self.get_current_joint_positions()
            if latest is not None:
                current = latest

        if current is None:
            raise RuntimeError("Did not receive any PM01 joint state during warmup")

        max_error = float(np.max(np.abs(current - q_goal)))
        if max_error > tolerance:
            self.get_logger().warning(
                f"Warmup ended with max |q-q_goal| = {max_error:.3f} rad, above tolerance {tolerance:.3f}. Continue anyway."
            )
        else:
            self.get_logger().info(f"Warmup converged within tolerance: max error = {max_error:.3f} rad")

        hold_deadline = time.monotonic() + hold_duration
        while time.monotonic() < hold_deadline:
            if launch_proc.poll() is not None:
                raise RuntimeError("real.launch.py exited during warmup hold")
            rclpy.spin_once(self, timeout_sec=0.05)
            latest = self.get_current_joint_positions()
            if latest is not None:
                current = latest

        return current

    def switch_to_walking(self, timeout_sec: float = 5.0) -> None:
        """Switch controllers: standby_controller -> walking_controller."""
        if not self.switch_client.wait_for_service(timeout_sec=timeout_sec):
            raise TimeoutError(f"SwitchController service not available: {self.switch_client.srv_name}")

        req = SwitchController.Request()
        req.activate_controllers = ["walking_controller"]
        req.deactivate_controllers = ["standby_controller"]
        req.strictness = 2
        req.activate_asap = True
        req.timeout = Duration(sec=int(timeout_sec), nanosec=int((timeout_sec % 1.0) * 1e9))

        future = self.switch_client.call_async(req)
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if future.done():
                result = future.result()
                if result is None or not result.ok:
                    raise RuntimeError("controller_manager switch_controller returned failure")
                self.get_logger().info("Activated walking_controller and deactivated standby_controller")
                return
        raise TimeoutError("Timed out waiting for switch_controller response")


def terminate_process_group(proc: subprocess.Popen | None) -> None:
    """Try graceful shutdown first, then escalate signal strength."""
    if proc is None or proc.poll() is not None:
        return

    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=5.0)
    except Exception:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=5.0)
        except Exception:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except Exception:
                pass


def build_launch_command(config: PM01RealPlayConfig, standby_target: np.ndarray, pm01_description_path: Path | None) -> list[str]:
    """Build ros2 launch command with runtime overrides."""
    launch_cmd = [
        "ros2",
        "launch",
        str(config.launch_file),
        f"robot_type:={config.robot_type}",
        f"policy_path:={config.policy_path}",
        f"start_step:={config.start_step}",
        f"standby_target:={encode_float_list(standby_target)}",
    ]
    if config.network_interface:
        launch_cmd.append(f"network_interface:={config.network_interface}")
    if pm01_description_path is not None:
        launch_cmd.append(f"pm01_description_path:={pm01_description_path}")
    return launch_cmd


def build_warmup_command(config: PM01RealPlayConfig, standby_target: np.ndarray) -> list[str]:
    """Build warmup subprocess command that drives or monitors standby convergence."""
    warmup_cmd = [
        sys.executable,
        str(DEFAULT_WARMUP_SCRIPT),
        "--joint-state-topic",
        config.joint_state_topic,
        "--joint-names",
        ",".join(PM01_JOINT_NAMES),
        "--target",
        encode_float_list(standby_target),
        "--control-hz",
        str(config.control_hz),
        "--duration",
        str(config.warmup_duration),
        "--hold-duration",
        str(config.warmup_hold_duration),
        "--bias-threshold",
        str(config.warmup_bias_threshold),
        "--position-tolerance",
        str(config.warmup_position_tolerance),
        "--wait-timeout",
        str(config.warmup_wait_timeout),
    ]
    if config.warmup_command_topic:
        warmup_cmd.extend(["--command-topic", config.warmup_command_topic])
        warmup_cmd.extend(["--command-type", config.warmup_command_type])
    return warmup_cmd


def wait_for_warmup_process(
    node: PM01RealPlayNode,
    warmup_proc: subprocess.Popen,
    launch_proc: subprocess.Popen,
) -> None:
    """Spin ROS callbacks until warmup subprocess exits or launch dies."""
    while warmup_proc.poll() is None:
        if launch_proc.poll() is not None:
            raise RuntimeError("real.launch.py exited while warmup node was running")
        rclpy.spin_once(node, timeout_sec=0.1)

    if warmup_proc.returncode != 0:
        raise RuntimeError(f"pm01_real_warmup.py exited with code {warmup_proc.returncode}")


def main() -> None:
    """Entry point: validate config, launch stack, warmup, then handoff to walking controller."""
    parser = argparse.ArgumentParser(
        description="Run PM01 real-robot warmup + walking_controller handoff using the ROS2 controller stack."
    )
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH, help="YAML config for PM01 real play.")
    parser.add_argument("--policy-path", type=Path, default=None, help="Override ONNX policy path.")
    parser.add_argument("--motion-file", type=Path, default=None, help="Override motion npz path.")
    parser.add_argument("--start-step", type=int, default=None, help="Override walking_controller.motion.start_step.")
    parser.add_argument("--warmup-duration", type=float, default=None, help="Override warmup duration in seconds.")
    args = parser.parse_args()

    ensure_runtime_dependencies()

    config = load_real_play_config(args.config)
    if args.policy_path is not None:
        config.policy_path = args.policy_path.resolve()
    if args.motion_file is not None:
        config.motion_file = args.motion_file.resolve()
    if args.start_step is not None:
        config.start_step = args.start_step
    if args.warmup_duration is not None:
        config.warmup_duration = args.warmup_duration

    if config.robot_type != "pm01":
        raise ValueError(f"pm01_real_play.py only supports robot_type=pm01, got {config.robot_type}")
    if not DEFAULT_WARMUP_SCRIPT.is_file():
        raise FileNotFoundError(f"Warmup script not found: {DEFAULT_WARMUP_SCRIPT}")
    if not config.launch_file.is_file():
        raise FileNotFoundError(f"Launch file not found: {config.launch_file}")
    if not config.policy_path.is_file():
        raise FileNotFoundError(f"ONNX policy not found: {config.policy_path}")
    if not config.motion_file.is_file():
        raise FileNotFoundError(f"Motion file not found: {config.motion_file}")

    motion_first_joint_pos = load_motion_first_joint_pos(config.motion_file)
    standby_target = build_standby_target(config.default_joint_pos, motion_first_joint_pos)
    pm01_description_path = resolve_pm01_description_path(config.pm01_description_path)
    if pm01_description_path is not None and not pm01_description_path.is_file():
        raise FileNotFoundError(f"PM01 description path not found: {pm01_description_path}")
    if pm01_description_path is not None:
        description_text = pm01_description_path.read_text(encoding="utf-8", errors="ignore")
        if "<ros2_control" not in description_text:
            print(
                "[WARN] The selected PM01 description does not contain a <ros2_control> block. "
                "Launch parameter plumbing is ready, but the real robot hardware interface may still fail until "
                "you provide a PM01 ros2_control-compatible description."
            )
    else:
        print(
            "[WARN] No PM01 description file was found. "
            "Pass --config with pm01_description_path set to a ros2_control-compatible PM01 URDF/xacro if launch fails."
        )
    launch_cmd = build_launch_command(config, standby_target, pm01_description_path)

    print(f"[INFO] Using PM01 real play config: {config.name}")
    print(f"[INFO]   launch_file: {config.launch_file}")
    print(f"[INFO]   policy: {config.policy_path}")
    print(f"[INFO]   motion: {config.motion_file}")
    print(f"[INFO]   controller_manager: {config.controller_manager_name}")
    print(f"[INFO]   joint_state_topic: {config.joint_state_topic}")
    print(f"[INFO]   warmup_command_topic: {config.warmup_command_topic or '<monitor-only>'}")
    print(f"[INFO]   warmup_command_type: {config.warmup_command_type}")
    print(f"[INFO]   warmup_duration: {config.warmup_duration}")
    print(f"[INFO]   warmup_hold_duration: {config.warmup_hold_duration}")

    launch_proc: subprocess.Popen | None = None
    warmup_proc: subprocess.Popen | None = None
    rclpy.init()
    node = PM01RealPlayNode(config.joint_state_topic, config.controller_manager_name)

    def _handle_signal(signum, _frame):
        print(f"[INFO] Received signal {signum}, shutting down.")
        terminate_process_group(warmup_proc)
        terminate_process_group(launch_proc)
        try:
            node.destroy_node()
        finally:
            rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    try:
        # Start ROS2 launch stack in a new process group to allow group signal handling.
        launch_proc = subprocess.Popen(launch_cmd, preexec_fn=os.setsid)
        q_init = node.wait_for_joint_state(timeout_sec=config.warmup_wait_timeout, launch_proc=launch_proc)
        max_bias = float(np.max(np.abs(q_init - standby_target)))
        if max_bias > config.warmup_bias_threshold:
            node.get_logger().warning(
                f"Alignment joint bias is large: max |q_init-q_goal| = {max_bias:.3f} rad "
                f"> threshold {config.warmup_bias_threshold:.3f} rad. Continue anyway."
            )
        else:
            node.get_logger().info(f"Initial alignment bias: max |q_init-q_goal| = {max_bias:.3f} rad")

        node.get_logger().info("Standby warmup target is active. Monitoring convergence before controller handoff...")
        warmup_cmd = build_warmup_command(config, standby_target)
        # Run dedicated warmup helper to command/monitor target tracking.
        warmup_proc = subprocess.Popen(warmup_cmd, preexec_fn=os.setsid)
        wait_for_warmup_process(node=node, warmup_proc=warmup_proc, launch_proc=launch_proc)

        if not config.warmup_command_topic:
            node.get_logger().warning(
                "No warmup_command_topic is configured. The warmup node ran in monitor-only mode and the actual "
                "actuation path remained standby_controller.default_position from launch startup."
            )
        node.switch_to_walking()
        node.get_logger().info("PM01 real play is now in walking_controller mode. Press Ctrl-C to stop.")

        # Keep spinning until launch exits or user interrupts.
        while launch_proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.5)

        raise RuntimeError(f"real.launch.py exited with code {launch_proc.returncode}")
    finally:
        terminate_process_group(warmup_proc)
        terminate_process_group(launch_proc)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
