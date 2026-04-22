import argparse
import sys
from enum import Enum
from pathlib import Path

import numpy as np
import rclpy
import torch
from joint_interfaces.msg import JointCommand
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import Imu, JointState, Joy

REPO_ROOT = Path(__file__).resolve().parents[3]
NUM_ACTIONS = 24
NUM_OBSERVATIONS_LEGACY = 81
NUM_OBSERVATIONS_TRACKING = 129
OBSERVATION_DIM_CANDIDATES = (
    NUM_OBSERVATIONS_LEGACY,
    NUM_OBSERVATIONS_TRACKING,
)

DEFAULT_POLICY_BY_MOTION = {
    "fight": Path("src/deploy/config/pm01/mimic_assets/motions/fight/pt/policy.pt"),
    "wander": Path("src/deploy/config/pm01/mimic_assets/motions/wander/pt/policy.pt"),
}
VALID_MOTIONS = tuple(DEFAULT_POLICY_BY_MOTION.keys())

DEFAULT_TRAJECTORY_BY_MOTION = {
    "fight": Path(
        "src/deploy/config/pm01/mimic_assets/motions/fight/trajectory/fight_pm01.npz"
    ),
    "wander": Path(
        "src/deploy/config/pm01/mimic_assets/motions/wander/trajectory/wander_pm01.npz"
    ),
}
DEFAULT_CONFIG_PATH = Path("src/deploy/config/pm01/param/mimic_policy.yaml")
DEFAULT_BUTTON_INDEX_BY_PROFILE = {
    "dinput": {
        "lb": 4,
        "rb": 5,
        "x": 0,
        "a": 1,
        "b": 2,
        "y": 3,
        "start": 9,
    },
    "xinput": {
        "lb": 4,
        "rb": 5,
        "x": 2,
        "a": 0,
        "b": 1,
        "y": 3,
        "start": 7,
    },
}
DEFAULT_BUTTON_INDEX = DEFAULT_BUTTON_INDEX_BY_PROFILE["dinput"]
VALID_BUTTON_PROFILES = {"auto", "dinput", "xinput", "custom"}
VALID_INITIAL_STATES = {"idle", "passive", "pd_stand", "ready", "policy"}
SDK_DEFAULT_PD_STAND_DURATION = 3.0
SDK_DEFAULT_READY_DURATION = 2.0
RUNTIME_SNAPSHOT_KEYS = (
    "motion",
    "policy_path",
    "trajectory_path",
    "config",
    "policy",
    "policy_obs_dim",
    "policy_call_mode",
    "time_step_tensor_mode",
    "motion_frame_count",
    "motion_joint_pos_policy",
    "motion_joint_vel_policy",
    "motion_anchor_quat_w",
    "commands",
    "ros_to_nn_map",
    "nn_to_ros_map",
    "default_joint_pos_policy",
    "action_scale_policy",
    "joint_stiffness_policy",
    "joint_damping_policy",
    "dof_pos_scale",
    "is_tracking_policy",
    "dof_vel_scale",
    "ang_vel_scale",
    "default_joint_pos_ros",
    "joint_stiffness_ros",
    "joint_damping_ros",
    "legacy_action_scale_scalar",
    "button_index",
    "button_profile",
    "active_button_profile",
    "pd_stand_target_ros",
    "pd_stand_stiffness_ros",
    "pd_stand_damping_ros",
    "pd_stand_duration",
    "pd_stand_start_ros",
    "pd_stand_elapsed",
    "ready_duration",
    "ready_start_ros",
    "ready_target_ros",
    "ready_elapsed",
)


class ControlState(Enum):
    IDLE = "idle"
    PASSIVE = "passive"
    PD_STAND = "pd_stand"
    READY = "ready"
    POLICY = "policy"


def _resolve_path(path_arg: str, default_rel: Path) -> Path:
    if path_arg.strip():
        input_path = Path(path_arg)
        return input_path if input_path.is_absolute() else REPO_ROOT / input_path
    return REPO_ROOT / default_rel


def resolve_policy_path(motion: str, policy_path_arg: str) -> Path:
    return _resolve_path(policy_path_arg, DEFAULT_POLICY_BY_MOTION[motion])


def resolve_trajectory_path(motion: str, trajectory_path_arg: str) -> Path:
    return _resolve_path(trajectory_path_arg, DEFAULT_TRAJECTORY_BY_MOTION[motion])


def resolve_config_path(config_path_arg: str) -> Path:
    return _resolve_path(config_path_arg, DEFAULT_CONFIG_PATH)


def _import_yaml():
    try:
        import yaml  # type: ignore

        return yaml
    except ModuleNotFoundError as err:
        raise ModuleNotFoundError(
            "PyYAML is required for loading mimic config. "
            "Install it in policy_python env, e.g. `pip install pyyaml`."
        ) from err


def _require_list(config: dict, key: str, length: int):
    value = config.get(key)
    if not isinstance(value, list) or len(value) != length:
        raise RuntimeError(
            f"Invalid config key '{key}': expected list length {length}, got {value}"
        )
    return value


def _flatten_numeric_list(value, key: str):
    if not isinstance(value, list):
        raise RuntimeError(
            f"Invalid config key '{key}': expected list, got {value}"
        )
    flat = []
    for item in value:
        if isinstance(item, list):
            flat.extend(item)
        else:
            flat.append(item)
    for num in flat:
        if not isinstance(num, (int, float)):
            raise RuntimeError(
                f"Invalid config key '{key}': expected numeric values, got {flat}"
            )
    return flat


def load_mimic_config(config_path: Path, motion: str) -> dict:
    if not config_path.is_file():
        raise FileNotFoundError(f"Config file does not exist: {config_path}")

    yaml = _import_yaml()
    with config_path.open("r", encoding="utf-8") as f:
        root = yaml.safe_load(f)

    if not isinstance(root, dict):
        raise RuntimeError(f"Invalid YAML root in {config_path}: expected mapping.")

    ros_to_policy_index = _require_list(root, "ros_to_policy_index", NUM_ACTIONS)
    command_vector = _require_list(root, "command_vector", 3)

    legacy = root.get("legacy")
    if not isinstance(legacy, dict):
        raise RuntimeError("Missing 'legacy' section in mimic config.")

    motions = root.get("motions")
    if not isinstance(motions, dict) or motion not in motions:
        raise RuntimeError(
            f"Missing motion '{motion}' in config motions: {list(motions.keys()) if isinstance(motions, dict) else motions}"
        )

    motion_cfg = motions[motion]
    if not isinstance(motion_cfg, dict):
        raise RuntimeError(f"Invalid motion config for '{motion}'.")

    state_machine = root.get("state_machine", {})
    if not isinstance(state_machine, dict):
        raise RuntimeError(
            f"Invalid config key 'state_machine': expected mapping, got {state_machine}"
        )

    initial_state = str(state_machine.get("initial_state", "idle")).strip().lower()
    if initial_state not in VALID_INITIAL_STATES:
        raise RuntimeError(
            f"Invalid initial_state '{initial_state}', expected one of {sorted(VALID_INITIAL_STATES)}"
        )

    button_index_cfg = state_machine.get("button_index", {})
    if not isinstance(button_index_cfg, dict):
        raise RuntimeError(
            f"Invalid config key 'state_machine.button_index': expected mapping, got {button_index_cfg}"
        )
    button_profile = str(state_machine.get("button_profile", "auto")).strip().lower()
    if button_profile not in VALID_BUTTON_PROFILES:
        raise RuntimeError(
            f"Invalid button_profile '{button_profile}', expected one of {sorted(VALID_BUTTON_PROFILES)}"
        )

    button_index = {}
    for name, default_idx in DEFAULT_BUTTON_INDEX.items():
        idx = button_index_cfg.get(name, default_idx)
        if not isinstance(idx, int) or idx < 0:
            raise RuntimeError(
                f"Invalid button index for '{name}': expected non-negative int, got {idx}"
            )
        button_index[name] = idx

    legacy_default_joint_pos_ros = _require_list(
        legacy, "default_joint_pos_ros", NUM_ACTIONS
    )
    legacy_joint_stiffness_ros = _require_list(
        legacy, "joint_stiffness_ros", NUM_ACTIONS
    )
    legacy_joint_damping_ros = _require_list(
        legacy, "joint_damping_ros", NUM_ACTIONS
    )

    pd_stand = root.get("pd_stand", {})
    if pd_stand is None:
        pd_stand = {}
    if not isinstance(pd_stand, dict):
        raise RuntimeError(
            f"Invalid config key 'pd_stand': expected mapping, got {pd_stand}"
        )

    pd_stand_target_ros = _flatten_numeric_list(
        pd_stand.get("desired_joint_pos_ros", legacy_default_joint_pos_ros),
        "pd_stand.desired_joint_pos_ros",
    )
    if len(pd_stand_target_ros) != NUM_ACTIONS:
        raise RuntimeError(
            "Invalid config key 'pd_stand.desired_joint_pos_ros': "
            f"expected length {NUM_ACTIONS}, got {len(pd_stand_target_ros)}"
        )

    pd_stand_stiffness_ros = _flatten_numeric_list(
        pd_stand.get("joint_stiffness_ros", legacy_joint_stiffness_ros),
        "pd_stand.joint_stiffness_ros",
    )
    if len(pd_stand_stiffness_ros) != NUM_ACTIONS:
        raise RuntimeError(
            "Invalid config key 'pd_stand.joint_stiffness_ros': "
            f"expected length {NUM_ACTIONS}, got {len(pd_stand_stiffness_ros)}"
        )

    pd_stand_damping_ros = _flatten_numeric_list(
        pd_stand.get("joint_damping_ros", legacy_joint_damping_ros),
        "pd_stand.joint_damping_ros",
    )
    if len(pd_stand_damping_ros) != NUM_ACTIONS:
        raise RuntimeError(
            "Invalid config key 'pd_stand.joint_damping_ros': "
            f"expected length {NUM_ACTIONS}, got {len(pd_stand_damping_ros)}"
        )

    pd_stand_duration = float(pd_stand.get("duration_s", SDK_DEFAULT_PD_STAND_DURATION))
    if pd_stand_duration <= 0.0:
        raise RuntimeError(
            "Invalid config key 'pd_stand.duration_s': expected > 0, "
            f"got {pd_stand_duration}"
        )

    ready = root.get("ready", {})
    if ready is None:
        ready = {}
    if not isinstance(ready, dict):
        raise RuntimeError(
            f"Invalid config key 'ready': expected mapping, got {ready}"
        )
    ready_duration = float(ready.get("duration_s", SDK_DEFAULT_READY_DURATION))
    if ready_duration <= 0.0:
        raise RuntimeError(
            "Invalid config key 'ready.duration_s': expected > 0, "
            f"got {ready_duration}"
        )

    return {
        "ros_to_policy_index": ros_to_policy_index,
        "command_vector": command_vector,
        "legacy_default_joint_pos_ros": legacy_default_joint_pos_ros,
        "legacy_action_scale_scalar": float(
            legacy.get("action_scale_scalar", 0.5)
        ),
        "legacy_dof_vel_scale": float(legacy.get("dof_vel_scale", 0.05)),
        "legacy_base_ang_vel_scale": float(
            legacy.get("base_ang_vel_scale", 0.2)
        ),
        "legacy_joint_stiffness_ros": legacy_joint_stiffness_ros,
        "legacy_joint_damping_ros": legacy_joint_damping_ros,
        "default_joint_pos_policy": _require_list(
            motion_cfg, "default_joint_pos_policy", NUM_ACTIONS
        ),
        "action_scale_policy": _require_list(
            motion_cfg, "action_scale_policy", NUM_ACTIONS
        ),
        "joint_stiffness_policy": _require_list(
            motion_cfg, "joint_stiffness_policy", NUM_ACTIONS
        ),
        "joint_damping_policy": _require_list(
            motion_cfg, "joint_damping_policy", NUM_ACTIONS
        ),
        "state_machine_button_profile": button_profile,
        "state_machine_initial_state": initial_state,
        "state_machine_button_index": button_index,
        "pd_stand_target_ros": pd_stand_target_ros,
        "pd_stand_stiffness_ros": pd_stand_stiffness_ros,
        "pd_stand_damping_ros": pd_stand_damping_ros,
        "pd_stand_duration": pd_stand_duration,
        "ready_duration": ready_duration,
    }


class PolicyInferenceNode(Node):
    def __init__(
        self,
        motion: str,
        policy_path: Path,
        trajectory_path: Path,
        config_path: Path,
        disable_joy_fsm: bool = False,
        auto_start_policy: bool = False,
        auto_return_pd_stand: bool = False,
    ):
        super().__init__("policy_inference_node")

        self.motion = motion
        self.motion_policy_paths = {
            key: REPO_ROOT / default_path
            for key, default_path in DEFAULT_POLICY_BY_MOTION.items()
        }
        self.motion_trajectory_paths = {
            key: REPO_ROOT / default_path
            for key, default_path in DEFAULT_TRAJECTORY_BY_MOTION.items()
        }
        self.motion_policy_paths[motion] = policy_path
        self.motion_trajectory_paths[motion] = trajectory_path

        self.policy_path = self.motion_policy_paths[motion]
        self.trajectory_path = self.motion_trajectory_paths[motion]
        self.config_path = config_path
        if not self.policy_path.is_file():
            raise FileNotFoundError(
                f"Policy file does not exist: {self.policy_path}"
            )
        self.config = load_mimic_config(self.config_path, self.motion)
        self.disable_joy_fsm = disable_joy_fsm
        self.auto_start_policy = auto_start_policy
        self.auto_return_pd_stand = auto_return_pd_stand
        self._auto_return_warned = False

        self.device = torch.device(
            "cuda" if torch.cuda.is_available() else "cpu"
        )
        self.control_period = 0.02
        self.policy_step_count = 0
        self.policy_obs_dim = NUM_OBSERVATIONS_LEGACY
        self.policy_call_mode = "obs_only"
        self.time_step_tensor_mode = "scalar"

        self.policy = torch.jit.load(str(self.policy_path), map_location=self.device)
        self.policy.eval().to(self.device)
        self._detect_policy_interface()

        self.motion_frame_count = 0
        self.motion_joint_pos_policy = None
        self.motion_joint_vel_policy = None
        self.motion_anchor_quat_w = None
        if self.policy_obs_dim == NUM_OBSERVATIONS_TRACKING:
            self._load_motion_trajectory()

        self._validate_policy_output_dim()

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.sub_imu = self.create_subscription(
            Imu, "/hardware/imu_info", self.imu_callback, qos_profile
        )
        self.sub_joint = self.create_subscription(
            JointState,
            "/hardware/joint_state",
            self.joint_callback,
            qos_profile,
        )
        self.sub_joy = None
        if not self.disable_joy_fsm:
            self.sub_joy = self.create_subscription(
                Joy,
                "/joy",
                self.joy_callback,
                qos_profile,
            )
        self.pub_cmd = self.create_publisher(
            JointCommand, "/hardware/joint_command", 10
        )

        self.imu_data = None
        self.joint_data = None
        self.joy_buttons = []
        self.action = np.zeros(NUM_ACTIONS, dtype=np.float32)
        self.zeros_gain = np.zeros(NUM_ACTIONS, dtype=np.float32)
        self.control_state = ControlState(
            self.config["state_machine_initial_state"]
        )
        self.prev_buttons = []

        self._apply_motion_config(self.config)

        self.has_yaw_alignment = False
        self.ref_init_yaw_rot = np.eye(3, dtype=np.float32)
        self.body_init_yaw_rot = np.eye(3, dtype=np.float32)

        self.timer = self.create_timer(self.control_period, self.update)

        if self.auto_start_policy:
            self.control_state = ControlState.POLICY

        self.get_logger().info(
            "Loaded TorchScript policy: motion=%s, policy_path=%s, control_period=%.4fs (%.1f Hz), "
            "obs_dim=%d, action_dim=%d, device=%s, call_mode=%s, time_step_mode=%s, trajectory_path=%s, "
            "config_path=%s, dq_scale=%.3f, w_scale=%.3f, control_state=%s, pd_stand_duration=%.3fs, ready_duration=%.3fs"
            % (
                self.motion,
                str(self.policy_path),
                self.control_period,
                1.0 / self.control_period,
                self.policy_obs_dim,
                NUM_ACTIONS,
                self.device,
                self.policy_call_mode,
                self.time_step_tensor_mode,
                str(self.trajectory_path)
                if self.policy_obs_dim == NUM_OBSERVATIONS_TRACKING
                else "N/A",
                str(self.config_path),
                self.dof_vel_scale,
                self.ang_vel_scale,
                self.control_state.value,
                self.pd_stand_duration,
                self.ready_duration,
            )
        )
        if self.disable_joy_fsm:
            self.get_logger().info(
                "Joy FSM disabled: startup state=%s, auto_return_pd_stand=%s"
                % (self.control_state.value, str(self.auto_return_pd_stand).lower())
            )
        else:
            self.get_logger().info(
                "Gamepad FSM controls: LB+RB->passive, LB+START->idle, LB+A->pd_stand, RB+A->ready, RB+Y->fight, RB+X->wander(ready only) (button_profile=%s)"
                % self.button_profile
            )

    def _flatten_tensors(self, output):
        if isinstance(output, torch.Tensor):
            return [output]

        if isinstance(output, (tuple, list)):
            tensors = []
            for item in output:
                tensors.extend(self._flatten_tensors(item))
            return tensors

        return []

    def _extract_action_tensor(self, output):
        tensors = self._flatten_tensors(output)
        if not tensors:
            raise RuntimeError(
                f"Unsupported policy output type: {type(output)}"
            )

        for tensor in tensors:
            if tensor.ndim >= 1 and tensor.shape[-1] == NUM_ACTIONS:
                return tensor

        return tensors[0]

    def _build_time_step_tensor_with_mode(
        self, mode: str, batch_size: int, time_value: float
    ):
        shape_by_mode = {
            "scalar": None,
            "vector": (1,),
            "batch_vector": (batch_size,),
            "batch_column": (batch_size, 1),
        }
        shape = shape_by_mode.get(mode)
        if mode not in shape_by_mode:
            raise RuntimeError(f"Unknown time_step tensor mode: {mode}")
        if shape is None:
            return torch.tensor(time_value, dtype=torch.float32, device=self.device)
        return torch.full(shape, time_value, dtype=torch.float32, device=self.device)

    def _build_time_step_tensor(self, batch_size: int):
        return self._build_time_step_tensor_with_mode(
            self.time_step_tensor_mode,
            batch_size,
            float(self.policy_step_count),
        )

    def _call_policy(self, obs_tensor: torch.Tensor):
        if self.policy_call_mode == "obs_only":
            return self.policy(obs_tensor)
        if self.policy_call_mode == "obs_and_time_step":
            time_step = self._build_time_step_tensor(obs_tensor.shape[0])
            return self.policy(obs_tensor, time_step)
        raise RuntimeError(f"Unknown policy call mode: {self.policy_call_mode}")

    def _detect_policy_interface(self):
        candidate_time_modes = [
            "scalar",
            "vector",
            "batch_vector",
            "batch_column",
        ]
        probe_errors = []

        for obs_dim in OBSERVATION_DIM_CANDIDATES:
            dummy_obs = torch.zeros((1, obs_dim), dtype=torch.float32, device=self.device)

            try:
                with torch.no_grad():
                    self.policy(dummy_obs)
                self.policy_obs_dim = obs_dim
                self.policy_call_mode = "obs_only"
                return
            except RuntimeError as err_obs_only:
                err_msg = str(err_obs_only)
                if "missing value for argument 'time_step'" not in err_msg:
                    probe_errors.append(
                        f"obs_dim={obs_dim}, mode=obs_only, error={err_obs_only}"
                    )
                    continue

            for time_mode in candidate_time_modes:
                try:
                    with torch.no_grad():
                        self.policy(
                            dummy_obs,
                            self._build_time_step_tensor_with_mode(
                                time_mode, batch_size=1, time_value=0.0
                            ),
                        )
                    self.policy_obs_dim = obs_dim
                    self.policy_call_mode = "obs_and_time_step"
                    self.time_step_tensor_mode = time_mode
                    return
                except RuntimeError as err_with_time:
                    probe_errors.append(
                        "obs_dim=%d, mode=obs_and_time_step(%s), error=%s"
                        % (obs_dim, time_mode, err_with_time)
                    )

        raise RuntimeError(
            "Failed to infer policy interface. Supported obs dims are %s. "
            "Common causes: wrong PT file or mismatched observation definition.\n%s"
            % (OBSERVATION_DIM_CANDIDATES, "\n".join(probe_errors[-4:]))
        )

    def _load_motion_trajectory(self):
        if not self.trajectory_path.is_file():
            raise FileNotFoundError(
                "Policy expects 129-dim tracking observation, but trajectory file does not exist: "
                f"{self.trajectory_path}"
            )

        with np.load(str(self.trajectory_path)) as trajectory:
            required_keys = ("joint_pos", "joint_vel", "body_quat_w")
            for key in required_keys:
                if key not in trajectory:
                    raise RuntimeError(
                        f"Trajectory file missing required key '{key}': {self.trajectory_path}"
                    )
            joint_pos = trajectory["joint_pos"].astype(np.float32)
            joint_vel = trajectory["joint_vel"].astype(np.float32)
            body_quat_w = trajectory["body_quat_w"].astype(np.float32)

        if (
            joint_pos.ndim != 2
            or joint_pos.shape[1] < NUM_ACTIONS
            or joint_vel.ndim != 2
            or joint_vel.shape[1] < NUM_ACTIONS
        ):
            raise RuntimeError(
                f"Trajectory joint shape invalid: joint_pos={joint_pos.shape}, joint_vel={joint_vel.shape}"
            )

        if body_quat_w.ndim != 3 or body_quat_w.shape[2] != 4:
            raise RuntimeError(
                f"Trajectory body_quat_w shape invalid: {body_quat_w.shape}, expected [T, B, 4]"
            )

        frame_count = min(joint_pos.shape[0], joint_vel.shape[0], body_quat_w.shape[0])
        if frame_count <= 0:
            raise RuntimeError(f"Trajectory contains no frames: {self.trajectory_path}")

        self.motion_frame_count = frame_count
        self.motion_joint_pos_policy = joint_pos[:frame_count, :NUM_ACTIONS]
        self.motion_joint_vel_policy = joint_vel[:frame_count, :NUM_ACTIONS]
        self.motion_anchor_quat_w = body_quat_w[:frame_count, 0, :]

    def _run_policy_action(self, obs_tensor: torch.Tensor):
        with torch.no_grad():
            output = self._call_policy(obs_tensor)
        return self._extract_action_tensor(output)

    def _validate_policy_output_dim(self):
        dummy_obs = np.zeros((1, self.policy_obs_dim), dtype=np.float32)
        action_tensor = self._run_policy_action(
            torch.from_numpy(dummy_obs).to(self.device)
        )
        action = action_tensor.squeeze(0)

        if action.ndim != 1 or action.shape[0] != NUM_ACTIONS:
            raise RuntimeError(
                "Policy output size mismatch at startup: "
                f"expected {NUM_ACTIONS}, got shape={tuple(action.shape)}"
            )

    def imu_callback(self, msg: Imu):
        self.imu_data = msg

    def joint_callback(self, msg: JointState):
        self.joint_data = msg

    def joy_callback(self, msg: Joy):
        buttons = list(msg.buttons)
        self._resolve_button_profile(buttons)
        self._handle_state_transitions(buttons)
        self.prev_buttons = buttons
        self.joy_buttons = buttons

    def _resolve_button_profile(self, buttons):
        if self.button_profile == "custom":
            self.active_button_profile = "custom"
            return
        profile = self.button_profile
        if profile == "auto":
            # Heuristic:
            # - 10 buttons: dinput (F710 D mode)
            # - >=11 buttons: xinput (Xbox/F710 X mode)
            profile = "xinput" if len(buttons) >= 11 else "dinput"
        if profile not in DEFAULT_BUTTON_INDEX_BY_PROFILE:
            return
        if self.active_button_profile == profile:
            return
        self.button_index = DEFAULT_BUTTON_INDEX_BY_PROFILE[profile].copy()
        self.active_button_profile = profile
        self.get_logger().info(
            "Resolved gamepad profile: %s (buttons=%d, mapping=%s)"
            % (profile, len(buttons), self.button_index)
        )

    def _is_pressed(self, buttons, name: str) -> bool:
        idx = self.button_index[name]
        return 0 <= idx < len(buttons) and buttons[idx] == 1

    def _combo_pressed(self, buttons, combo) -> bool:
        return all(self._is_pressed(buttons, name) for name in combo)

    def _combo_rising(self, buttons, combo) -> bool:
        if not self._combo_pressed(buttons, combo):
            return False
        return not self._combo_pressed(self.prev_buttons, combo)

    def _reset_pd_stand_state(self):
        self.pd_stand_start_ros = None
        self.pd_stand_elapsed = 0.0

    def _reset_ready_state(self):
        self.ready_start_ros = None
        self.ready_target_ros = None
        self.ready_elapsed = 0.0

    def _set_control_state(self, state: ControlState, trigger: str):
        if self.control_state == state:
            if state == ControlState.POLICY:
                self.policy_step_count = 0
                self.has_yaw_alignment = False
                self.action.fill(0.0)
                self.get_logger().info(
                    f"Control state remains policy (trigger: {trigger}), policy timeline reset."
                )
            return
        prev = self.control_state
        self.control_state = state
        if state == ControlState.PD_STAND:
            self._reset_pd_stand_state()
        if state == ControlState.READY:
            self._reset_ready_state()
        if state == ControlState.POLICY:
            self.policy_step_count = 0
            self.has_yaw_alignment = False
            self.action.fill(0.0)
        self.get_logger().info(
            f"Control state transition: {prev.value} -> {state.value} (trigger: {trigger})"
        )

    def _snapshot_runtime(self):
        snapshot = {key: getattr(self, key) for key in RUNTIME_SNAPSHOT_KEYS}
        snapshot["button_index"] = self.button_index.copy()
        return snapshot

    def _restore_runtime(self, snapshot):
        for key in RUNTIME_SNAPSHOT_KEYS:
            value = snapshot[key]
            if key == "button_index":
                value = value.copy()
            setattr(self, key, value)

    def _apply_motion_config(self, config: dict):
        self.config = config
        self.commands = np.asarray(self.config["command_vector"], dtype=np.float32)

        self.ros_to_nn_map = self.config["ros_to_policy_index"]
        self.nn_to_ros_map = np.argsort(self.ros_to_nn_map).tolist()

        self.default_joint_pos_policy = np.asarray(
            self.config["default_joint_pos_policy"], dtype=np.float32
        )
        self.action_scale_policy = np.asarray(
            self.config["action_scale_policy"], dtype=np.float32
        )
        self.joint_stiffness_policy = np.asarray(
            self.config["joint_stiffness_policy"], dtype=np.float32
        )
        self.joint_damping_policy = np.asarray(
            self.config["joint_damping_policy"], dtype=np.float32
        )

        self.dof_pos_scale = 1.0
        self.is_tracking_policy = self.policy_obs_dim == NUM_OBSERVATIONS_TRACKING
        if self.is_tracking_policy:
            self.dof_vel_scale = 1.0
            self.ang_vel_scale = 1.0
            self.default_joint_pos_ros = self.default_joint_pos_policy[
                self.nn_to_ros_map
            ]
            self.joint_stiffness_ros = self.joint_stiffness_policy[
                self.nn_to_ros_map
            ]
            self.joint_damping_ros = self.joint_damping_policy[
                self.nn_to_ros_map
            ]
            self.legacy_action_scale_scalar = 0.0
        else:
            self.dof_vel_scale = float(self.config["legacy_dof_vel_scale"])
            self.ang_vel_scale = float(self.config["legacy_base_ang_vel_scale"])
            self.default_joint_pos_ros = np.asarray(
                self.config["legacy_default_joint_pos_ros"], dtype=np.float32
            )
            self.joint_stiffness_ros = np.asarray(
                self.config["legacy_joint_stiffness_ros"], dtype=np.float32
            )
            self.joint_damping_ros = np.asarray(
                self.config["legacy_joint_damping_ros"], dtype=np.float32
            )
            self.legacy_action_scale_scalar = float(
                self.config["legacy_action_scale_scalar"]
            )

        self.button_index = self.config["state_machine_button_index"].copy()
        self.button_profile = self.config["state_machine_button_profile"]
        self.active_button_profile = "custom"
        if self.joy_buttons:
            self._resolve_button_profile(self.joy_buttons)
        self.pd_stand_target_ros = np.asarray(
            self.config["pd_stand_target_ros"], dtype=np.float32
        )
        self.pd_stand_stiffness_ros = np.asarray(
            self.config["pd_stand_stiffness_ros"], dtype=np.float32
        )
        self.pd_stand_damping_ros = np.asarray(
            self.config["pd_stand_damping_ros"], dtype=np.float32
        )
        self.pd_stand_duration = float(self.config["pd_stand_duration"])
        self._reset_pd_stand_state()
        self.ready_duration = float(self.config["ready_duration"])
        self._reset_ready_state()

    def _load_motion_runtime(self, motion: str):
        if motion not in VALID_MOTIONS:
            raise RuntimeError(
                f"Unsupported motion '{motion}', expected one of {VALID_MOTIONS}"
            )

        target_policy_path = self.motion_policy_paths[motion]
        target_trajectory_path = self.motion_trajectory_paths[motion]
        if not target_policy_path.is_file():
            raise FileNotFoundError(
                f"Policy file does not exist for motion '{motion}': {target_policy_path}"
            )

        target_config = load_mimic_config(self.config_path, motion)
        target_policy = torch.jit.load(str(target_policy_path), map_location=self.device)
        target_policy.eval().to(self.device)

        self.motion = motion
        self.policy_path = target_policy_path
        self.trajectory_path = target_trajectory_path
        self.policy = target_policy

        self._detect_policy_interface()

        self.motion_frame_count = 0
        self.motion_joint_pos_policy = None
        self.motion_joint_vel_policy = None
        self.motion_anchor_quat_w = None
        if self.policy_obs_dim == NUM_OBSERVATIONS_TRACKING:
            self._load_motion_trajectory()

        self._validate_policy_output_dim()
        self._apply_motion_config(target_config)

    def _switch_motion_and_enter_policy(self, target_motion: str, trigger: str):
        if self.motion == target_motion:
            self._set_control_state(ControlState.POLICY, trigger)
            return

        snapshot = self._snapshot_runtime()
        try:
            self._load_motion_runtime(target_motion)
        except Exception as err:
            self._restore_runtime(snapshot)
            self.get_logger().error(
                f"Hot switch failed ({snapshot['motion']} -> {target_motion}, trigger: {trigger}): {err}"
            )
            return

        self.get_logger().info(
            "Hot switched motion: %s -> %s (trigger: %s), policy_path=%s, obs_dim=%d"
            % (
                snapshot["motion"],
                self.motion,
                trigger,
                str(self.policy_path),
                self.policy_obs_dim,
            )
        )
        self._set_control_state(ControlState.POLICY, trigger)

    def _handle_state_transitions(self, buttons):
        if self._combo_rising(buttons, ("lb", "rb")):
            self._set_control_state(ControlState.PASSIVE, "LB+RB")
            return

        if (
            self.control_state == ControlState.PASSIVE
            and self._combo_rising(buttons, ("lb", "start"))
        ):
            self._set_control_state(ControlState.IDLE, "LB+START")
            return

        if (
            self.control_state == ControlState.PASSIVE
            and self._combo_rising(buttons, ("lb", "a"))
        ):
            self._set_control_state(ControlState.PD_STAND, "LB+A")
            return

        if (
            self.control_state == ControlState.PD_STAND
            and self._combo_rising(buttons, ("rb", "a"))
        ):
            self._set_control_state(ControlState.READY, "RB+A")
            return

        if (
            self.control_state == ControlState.PD_STAND
            and self._combo_rising(buttons, ("rb", "y"))
        ):
            self._switch_motion_and_enter_policy("fight", "RB+Y")
            return

        if (
            self.control_state in (ControlState.READY, ControlState.POLICY)
            and self._combo_rising(buttons, ("lb", "a"))
        ):
            self._set_control_state(ControlState.PD_STAND, "LB+A")
            return

        if self.control_state in (ControlState.READY, ControlState.POLICY):
            if self._combo_rising(buttons, ("rb", "y")):
                self._switch_motion_and_enter_policy("fight", "RB+Y")
                return
            if self._combo_rising(buttons, ("rb", "x")):
                if self.control_state == ControlState.READY:
                    self._switch_motion_and_enter_policy("wander", "RB+X")
                else:
                    self.get_logger().info(
                        "Ignored RB+X: must enter READY before switching to 'wander'."
                    )
                return

    def _should_auto_return_to_pd_stand(self) -> bool:
        if not self.auto_return_pd_stand:
            return False
        if self.policy_obs_dim == NUM_OBSERVATIONS_TRACKING:
            return self.policy_step_count >= self.motion_frame_count
        if not self._auto_return_warned:
            self.get_logger().warning(
                "auto_return_pd_stand enabled but current policy is non-tracking (obs_dim=%d); no natural end detected."
                % self.policy_obs_dim
            )
            self._auto_return_warned = True
        return False

    def get_gravity_orientation(self, quaternion):
        qw = quaternion[0]
        qx = quaternion[1]
        qy = quaternion[2]
        qz = quaternion[3]

        gravity_orientation = np.zeros(3)

        gravity_orientation[0] = 2 * (-qz * qx + qw * qy)
        gravity_orientation[1] = -2 * (qz * qy + qw * qx)
        gravity_orientation[2] = 1 - 2 * (qw * qw + qz * qz)

        return gravity_orientation

    def _quat_to_rotmat(self, quat_wxyz):
        w, x, y, z = quat_wxyz
        return np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ],
            dtype=np.float32,
        )

    def _yaw_rotmat(self, yaw):
        c = np.cos(yaw)
        s = np.sin(yaw)
        return np.array(
            [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32
        )

    def _update_tracking_yaw_alignment(self, base_quat_w):
        if self.has_yaw_alignment:
            return
        if self.motion_anchor_quat_w is None or self.motion_anchor_quat_w.shape[0] == 0:
            return

        ref_rot_w = self._quat_to_rotmat(self.motion_anchor_quat_w[0])
        body_rot_w = self._quat_to_rotmat(np.asarray(base_quat_w, dtype=np.float32))

        ref_yaw = np.arctan2(ref_rot_w[1, 0], ref_rot_w[0, 0])
        body_yaw = np.arctan2(body_rot_w[1, 0], body_rot_w[0, 0])

        self.ref_init_yaw_rot = self._yaw_rotmat(ref_yaw)
        self.body_init_yaw_rot = self._yaw_rotmat(body_yaw)
        self.has_yaw_alignment = True

    def _motion_anchor_ori_b(self, base_quat_w, motion_anchor_quat_w):
        body_rot_w = self._quat_to_rotmat(np.asarray(base_quat_w, dtype=np.float32))
        ref_rot_w = self._quat_to_rotmat(motion_anchor_quat_w)

        if self.has_yaw_alignment:
            ref_aligned = self.ref_init_yaw_rot.T @ ref_rot_w
            body_aligned = self.body_init_yaw_rot.T @ body_rot_w
        else:
            ref_aligned = ref_rot_w
            body_aligned = body_rot_w

        anchor_ori_rot_b = body_aligned.T @ ref_aligned
        return anchor_ori_rot_b[:, :2].reshape(-1)

    def _build_legacy_obs(self, qj, dqj, base_ang_vel, projected_gravity):
        obs = np.zeros(NUM_OBSERVATIONS_LEGACY, dtype=np.float32)
        obs[0:24] = qj[self.ros_to_nn_map]
        obs[24:48] = dqj[self.ros_to_nn_map]
        obs[48:72] = self.action
        obs[72:75] = base_ang_vel
        obs[75:78] = self.commands
        obs[78:81] = projected_gravity
        return obs

    def _build_tracking_obs(self, qj, dqj, base_ang_vel, base_quat_w):
        if self.motion_frame_count <= 0:
            raise RuntimeError("Tracking observation requested, but motion frame count is 0.")

        self._update_tracking_yaw_alignment(base_quat_w)
        frame_idx = min(self.policy_step_count, self.motion_frame_count - 1)
        ref_joint_pos = self.motion_joint_pos_policy[frame_idx]
        ref_joint_vel = self.motion_joint_vel_policy[frame_idx]

        command = np.concatenate((ref_joint_pos, ref_joint_vel), axis=0)

        motion_anchor_ori_b = self._motion_anchor_ori_b(
            base_quat_w,
            self.motion_anchor_quat_w[frame_idx],
        )

        obs = np.zeros(NUM_OBSERVATIONS_TRACKING, dtype=np.float32)
        obs[0:48] = command
        obs[48:54] = motion_anchor_ori_b
        obs[54:57] = base_ang_vel
        obs[57:81] = qj[self.ros_to_nn_map]
        obs[81:105] = dqj[self.ros_to_nn_map]
        obs[105:129] = self.action
        return obs

    def _build_obs(self, qj, dqj, base_ang_vel, projected_gravity, base_quat_w):
        if self.policy_obs_dim == NUM_OBSERVATIONS_LEGACY:
            return self._build_legacy_obs(qj, dqj, base_ang_vel, projected_gravity)
        if self.policy_obs_dim == NUM_OBSERVATIONS_TRACKING:
            return self._build_tracking_obs(qj, dqj, base_ang_vel, base_quat_w)
        raise RuntimeError(f"Unsupported policy_obs_dim: {self.policy_obs_dim}")

    def _map_action_to_ros(self, action_nn: np.ndarray) -> np.ndarray:
        if self.is_tracking_policy:
            q_des_policy = (
                self.default_joint_pos_policy + action_nn * self.action_scale_policy
            )
            return q_des_policy[self.nn_to_ros_map]
        return (
            action_nn[self.nn_to_ros_map] * self.legacy_action_scale_scalar
            + self.default_joint_pos_ros
        )

    def _ready_pose_ros(self) -> np.ndarray:
        if self.is_tracking_policy and self.motion_frame_count > 0:
            return self.motion_joint_pos_policy[0][self.nn_to_ros_map]
        return self.default_joint_pos_ros

    def _build_joint_command(
        self,
        action_ros: np.ndarray,
        velocity_ros: np.ndarray | None = None,
        stiffness: np.ndarray | None = None,
        damping: np.ndarray | None = None,
    ) -> JointCommand:
        cmd_stiffness = self.joint_stiffness_ros if stiffness is None else stiffness
        cmd_damping = self.joint_damping_ros if damping is None else damping
        cmd_velocity = (
            np.zeros(NUM_ACTIONS, dtype=np.float32)
            if velocity_ros is None
            else velocity_ros
        )

        cmd = JointCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.position = [float(a) for a in action_ros[:NUM_ACTIONS]]
        cmd.velocity = [float(v) for v in cmd_velocity[:NUM_ACTIONS]]
        cmd.torque_feedforward = [0.0] * NUM_ACTIONS
        cmd.torque = [0.0] * NUM_ACTIONS
        cmd.stiffness = [float(val) for val in cmd_stiffness[:NUM_ACTIONS]]
        cmd.damping = [float(val) for val in cmd_damping[:NUM_ACTIONS]]
        return cmd

    def _quintic_interpolate(self, start, end, period, phase):
        t = np.clip(phase / period, 0.0, 1.0)
        r = ((6.0 * t - 15.0) * t + 10.0) * t * t * t
        rd = ((30.0 * t - 60.0) * t + 30.0) * t * t
        pos = start + (end - start) * r
        vel = (end - start) * (rd / period)
        return pos, vel

    def update(self):
        if self.imu_data is None or self.joint_data is None:
            return

        q = self.imu_data.orientation
        base_quat_w = [q.w, q.x, q.y, q.z]
        projected_gravity = self.get_gravity_orientation(base_quat_w).astype(
            np.float32
        )

        base_ang_vel = (
            np.array(
                [
                    self.imu_data.angular_velocity.x,
                    self.imu_data.angular_velocity.y,
                    self.imu_data.angular_velocity.z,
                ],
                dtype=np.float32,
            )
            * self.ang_vel_scale
        )

        joint_pos = self.joint_data.position
        joint_vel = self.joint_data.velocity
        if len(joint_pos) < NUM_ACTIONS or len(joint_vel) < NUM_ACTIONS:
            return

        joint_pos_ros = np.asarray(joint_pos[:NUM_ACTIONS], dtype=np.float32)
        joint_vel_ros = np.asarray(joint_vel[:NUM_ACTIONS], dtype=np.float32)

        qj = (joint_pos_ros - self.default_joint_pos_ros) * self.dof_pos_scale
        dqj = joint_vel_ros * self.dof_vel_scale

        if self.control_state == ControlState.IDLE:
            return

        if self.control_state == ControlState.PASSIVE:
            self.pub_cmd.publish(
                self._build_joint_command(
                    joint_pos_ros, stiffness=self.zeros_gain, damping=self.zeros_gain
                )
            )
            return

        if self.control_state == ControlState.PD_STAND:
            if self.pd_stand_start_ros is None:
                self.pd_stand_start_ros = joint_pos_ros.copy()
                self.pd_stand_elapsed = 0.0
            phase = min(self.pd_stand_elapsed, self.pd_stand_duration)
            q_des, qd_des = self._quintic_interpolate(
                self.pd_stand_start_ros,
                self.pd_stand_target_ros,
                self.pd_stand_duration,
                phase,
            )
            self.pub_cmd.publish(
                self._build_joint_command(
                    q_des,
                    velocity_ros=qd_des,
                    stiffness=self.pd_stand_stiffness_ros,
                    damping=self.pd_stand_damping_ros,
                )
            )
            self.pd_stand_elapsed += self.control_period
            return

        if self.control_state == ControlState.READY:
            if self.ready_start_ros is None:
                self.ready_start_ros = joint_pos_ros.copy()
                self.ready_target_ros = self._ready_pose_ros().copy()
                self.ready_elapsed = 0.0
            phase = min(self.ready_elapsed, self.ready_duration)
            q_des, qd_des = self._quintic_interpolate(
                self.ready_start_ros,
                self.ready_target_ros,
                self.ready_duration,
                phase,
            )
            self.pub_cmd.publish(
                self._build_joint_command(
                    q_des,
                    velocity_ros=qd_des,
                    stiffness=self.joint_stiffness_ros,
                    damping=self.joint_damping_ros,
                )
            )
            self.ready_elapsed += self.control_period
            return

        if self.control_state != ControlState.POLICY:
            self.get_logger().error(
                f"Unknown control state: {self.control_state.value}"
            )
            return

        try:
            obs = self._build_obs(
                qj, dqj, base_ang_vel, projected_gravity, base_quat_w
            )
        except RuntimeError as err:
            self.get_logger().error(
                f"Failed to build observation: {err}"
            )
            return

        x = torch.from_numpy(obs).unsqueeze(0).to(self.device)
        action_tensor = self._run_policy_action(x)
        action_nn = action_tensor.squeeze(0).detach().cpu().numpy()

        if action_nn.ndim != 1 or action_nn.shape[0] != NUM_ACTIONS:
            self.get_logger().error(
                "Policy output size mismatch at runtime: "
                f"expected {NUM_ACTIONS}, got shape={tuple(action_nn.shape)}"
            )
            return

        self.action = action_nn.copy()
        action_ros = self._map_action_to_ros(action_nn)
        self.pub_cmd.publish(self._build_joint_command(action_ros))
        self.policy_step_count += 1
        if self._should_auto_return_to_pd_stand():
            self._set_control_state(
                ControlState.PD_STAND, "AUTO_POLICY_FINISHED"
            )
            self.get_logger().info(
                "Policy finished at step=%d/%d, switched to PD_STAND."
                % (self.policy_step_count, self.motion_frame_count)
            )


def parse_args(cli_args):
    parser = argparse.ArgumentParser(
        description="Run PM01 TorchScript policy inference and publish JointCommand."
    )
    parser.add_argument(
        "--motion",
        choices=["fight", "wander"],
        default="wander",
        help="Choose which mimic policy to run.",
    )
    parser.add_argument(
        "--policy-path",
        default="",
        help=(
            "Optional policy path (absolute or repo-relative). "
            "If empty, use built-in path by --motion."
        ),
    )
    parser.add_argument(
        "--trajectory-path",
        default="",
        help=(
            "Optional trajectory .npz path (absolute or repo-relative). "
            "Only required by 129-dim tracking policies."
        ),
    )
    parser.add_argument(
        "--config-path",
        default="",
        help=(
            "Optional mimic policy config yaml path (absolute or repo-relative). "
            "If empty, use built-in default path."
        ),
    )
    parser.add_argument(
        "--disable-joy-fsm",
        action="store_true",
        help="Disable joystick FSM subscription and transitions.",
    )
    parser.add_argument(
        "--auto-start-policy",
        action="store_true",
        help="Start directly in policy state after node startup.",
    )
    parser.add_argument(
        "--auto-return-pd-stand",
        action="store_true",
        help="Auto switch to PD_STAND when tracking policy trajectory is finished.",
    )
    return parser.parse_known_args(cli_args)


def main(args=None):
    parsed_args, ros_args = parse_args(args)
    policy_path = resolve_policy_path(parsed_args.motion, parsed_args.policy_path)
    trajectory_path = resolve_trajectory_path(
        parsed_args.motion, parsed_args.trajectory_path
    )
    config_path = resolve_config_path(parsed_args.config_path)

    node = None
    try:
        rclpy.init(args=ros_args)
        node = PolicyInferenceNode(
            parsed_args.motion,
            policy_path,
            trajectory_path,
            config_path,
            disable_joy_fsm=parsed_args.disable_joy_fsm,
            auto_start_policy=parsed_args.auto_start_policy,
            auto_return_pd_stand=parsed_args.auto_return_pd_stand,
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
    main(sys.argv[1:])
