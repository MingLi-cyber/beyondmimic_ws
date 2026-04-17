#!/usr/bin/env python3
from __future__ import annotations

import argparse
import time
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort
import yaml

try:
    import mujoco.viewer
except ImportError:
    mujoco.viewer = None

# Standard PM01 MuJoCo player for full-observation policies.
# This script matches policies trained with Tracking-Flat-PM01-v0 / Fight / Walk-Play style
# setups where the policy observation includes motion_anchor_pos_b and base_lin_vel.

WORKSPACE_ROOT = Path("/home/dex/beyondmimic_ws")
DEFAULT_CONFIG_PATH = WORKSPACE_ROOT / "motion_tracking_controller" / "config" / "pm01" / "mujoco_play" / "fight.yaml"
GHOST_PREFIX = "ghost_"
REFERENCE_YAW_OFFSET_DEG = 90.0
TRAIN_POLICY_DT = 0.02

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

# ONNX / NPZ joint order follows IsaacLab articulation order, not the URDF declaration order above.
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

NAME_TO_MUJOCO_INDEX = {name: idx for idx, name in enumerate(PM01_JOINT_NAMES)}
POLICY_TO_MUJOCO = np.array([NAME_TO_MUJOCO_INDEX[name] for name in PM01_POLICY_JOINT_NAMES], dtype=np.int64)


@dataclass
class PM01PlayConfig:
    name: str
    xml_path: Path
    policy_path: Path
    motion_file: Path
    control_hz: float
    sim_duration: float
    warmup_duration: float
    warmup_bias_threshold: float
    warmup_target: str
    startup_reference_hold_duration: float
    reference_yaw_offset_deg: float
    reference_z_offset: float
    default_joint_pos: np.ndarray
    kp: np.ndarray
    kd: np.ndarray
    action_scale: np.ndarray


def resolve_config_path(path_str: str, config_dir: Path) -> Path:
    path = Path(path_str)
    if path.is_absolute():
        return path
    config_relative = (config_dir / path).resolve()
    if config_relative.exists():
        return config_relative
    return (WORKSPACE_ROOT / path).resolve()


def _require_joint_vector(data: dict, key: str) -> np.ndarray:
    value = np.asarray(data[key], dtype=np.float32)
    if value.shape != (len(PM01_JOINT_NAMES),):
        raise ValueError(
            f"Config key '{key}' must have {len(PM01_JOINT_NAMES)} values in MuJoCo joint order; got shape {value.shape}."
        )
    return value


def load_play_config(config_path: Path) -> PM01PlayConfig:
    config_path = config_path.resolve()
    with config_path.open("r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)

    if not isinstance(raw, dict):
        raise ValueError(f"Invalid config format in {config_path}: expected a YAML mapping.")

    config_dir = config_path.parent
    return PM01PlayConfig(
        name=str(raw.get("name", config_path.stem)),
        xml_path=resolve_config_path(raw["xml_path"], config_dir),
        policy_path=resolve_config_path(raw["policy_path"], config_dir),
        motion_file=resolve_config_path(raw["motion_file"], config_dir),
        control_hz=float(raw.get("control_hz", 50.0)),
        sim_duration=float(raw.get("sim_duration", 12.0)),
        warmup_duration=float(raw.get("warmup_duration", 2.0)),
        warmup_bias_threshold=float(raw.get("warmup_bias_threshold", 1.5)),
        warmup_target=str(raw.get("warmup_target", "reference_first_frame")),
        startup_reference_hold_duration=float(raw.get("startup_reference_hold_duration", 0.0)),
        reference_yaw_offset_deg=float(raw.get("reference_yaw_offset_deg", REFERENCE_YAW_OFFSET_DEG)),
        reference_z_offset=float(raw.get("reference_z_offset", 0.0)),
        default_joint_pos=_require_joint_vector(raw, "default_joint_pos"),
        kp=_require_joint_vector(raw, "kp"),
        kd=_require_joint_vector(raw, "kd"),
        action_scale=_require_joint_vector(raw, "action_scale"),
    )


def _rename_subtree(elem: ET.Element, prefix: str) -> None:
    for node in elem.iter():
        for key in ("name", "joint", "site", "target", "body1", "body2"):
            if key in node.attrib:
                node.attrib[key] = prefix + node.attrib[key]
        if node.tag == "freejoint":
            node.attrib["name"] = prefix + "freejoint"


def _prepare_ghost_subtree(body_elem: ET.Element) -> ET.Element:
    ghost = ET.fromstring(ET.tostring(body_elem, encoding="unicode"))
    _rename_subtree(ghost, GHOST_PREFIX)
    ghost.attrib["name"] = GHOST_PREFIX + body_elem.attrib["name"]

    for parent in ghost.iter():
        children = list(parent)
        for child in children:
            if child.tag == "geom":
                if "mesh" not in child.attrib:
                    parent.remove(child)
                    continue
                child.attrib["contype"] = "0"
                child.attrib["conaffinity"] = "0"
                child.attrib["group"] = "1"
                child.attrib["rgba"] = "0.2 0.6 1.0 0.22"
    return ghost


def _find_body_by_name(root: ET.Element, body_name: str) -> ET.Element | None:
    for body in root.iter("body"):
        if body.attrib.get("name") == body_name:
            return body
    return None


def _ensure_leg_collision_capsules(root: ET.Element) -> int:
    # The default PM01 MuJoCo model has sparse lower-body collision geoms.
    # Add capsules on thigh/shank segments so crossed legs can physically collide.
    specs = [
        ("LINK_HIP_YAW_L", "auto_collision_thigh_l", "0.0 0.0 -0.02 -0.026 0.0 -0.23", "0.045"),
        ("LINK_HIP_YAW_R", "auto_collision_thigh_r", "0.0 0.0 -0.02 -0.026 0.0 -0.23", "0.045"),
        ("LINK_KNEE_PITCH_L", "auto_collision_shank_l", "0.0 0.0 -0.02 -0.026 0.0 -0.34", "0.040"),
        ("LINK_KNEE_PITCH_R", "auto_collision_shank_r", "0.0 0.0 -0.02 -0.026 0.0 -0.34", "0.040"),
    ]

    inserted = 0
    for body_name, geom_name, fromto, radius in specs:
        body_elem = _find_body_by_name(root, body_name)
        if body_elem is None:
            print(f"[WARN] Cannot add supplemental collision geom: body '{body_name}' not found.")
            continue
        if any(child.tag == "geom" and child.attrib.get("name") == geom_name for child in body_elem):
            continue

        ET.SubElement(
            body_elem,
            "geom",
            {
                "name": geom_name,
                "type": "capsule",
                "fromto": fromto,
                "size": radius,
                "contype": "1",
                "conaffinity": "1",
                "group": "3",
                "friction": "0.8 0.005 0.0001",
                "rgba": "0.15 0.85 0.25 0.25",
            },
        )
        inserted += 1
    return inserted


def create_augmented_pm01_xml(src_xml: Path, add_leg_collision_capsules: bool = True) -> Path:
    base_model = mujoco.MjModel.from_xml_path(str(src_xml))
    tmp_dir = Path(tempfile.mkdtemp(prefix="pm01_ghost_"))
    expanded_xml = tmp_dir / "expanded.xml"
    mujoco.mj_saveLastXML(str(expanded_xml), base_model)

    tree = ET.parse(expanded_xml)
    root = tree.getroot()
    worldbody = root.find("worldbody")
    if worldbody is None:
        raise RuntimeError("MuJoCo XML has no worldbody.")

    base_body = None
    for child in worldbody.findall("body"):
        if child.attrib.get("name") == "LINK_BASE":
            base_body = child
            break
    if base_body is None:
        raise RuntimeError("LINK_BASE not found in MuJoCo XML worldbody.")

    if add_leg_collision_capsules:
        inserted = _ensure_leg_collision_capsules(root)
        if inserted > 0:
            print(f"[INFO] Added {inserted} supplemental lower-body collision geoms for self-collision realism.")

    ghost_body = _prepare_ghost_subtree(base_body)
    worldbody.append(ghost_body)

    augmented_xml = tmp_dir / "pm01_with_ghost.xml"
    tree.write(augmented_xml, encoding="unicode")
    return augmented_xml


def quat_normalize(quat_wxyz: np.ndarray) -> np.ndarray:
    quat_wxyz = np.asarray(quat_wxyz, dtype=np.float64)
    norm = np.linalg.norm(quat_wxyz)
    if norm < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return quat_wxyz / norm


def quat_to_rotmat(quat_wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = quat_normalize(quat_wxyz)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def quat_mul(q1_wxyz: np.ndarray, q2_wxyz: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = np.asarray(q1_wxyz, dtype=np.float64)
    w2, x2, y2, z2 = np.asarray(q2_wxyz, dtype=np.float64)
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=np.float64,
    )


def yaw_quat_wxyz(yaw_deg: float) -> np.ndarray:
    yaw_rad = np.deg2rad(yaw_deg)
    half = 0.5 * yaw_rad
    return np.array([np.cos(half), 0.0, 0.0, np.sin(half)], dtype=np.float64)


def rotmat_to_rot6d(rotmat: np.ndarray) -> np.ndarray:
    return rotmat[:, :2].reshape(-1).astype(np.float32)


def build_motion_anchor_obs(
    robot_pos_w: np.ndarray,
    robot_quat_wxyz: np.ndarray,
    ref_pos_w: np.ndarray,
    ref_quat_wxyz: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    robot_rot = quat_to_rotmat(robot_quat_wxyz)
    ref_rot = quat_to_rotmat(ref_quat_wxyz)
    pos_b = robot_rot.T @ (ref_pos_w - robot_pos_w)
    ori_b = robot_rot.T @ ref_rot
    return pos_b.astype(np.float32), rotmat_to_rot6d(ori_b)


def quintic_interpolate(
    q0: np.ndarray,
    q1: np.ndarray,
    duration: float,
    t: float,
) -> tuple[np.ndarray, np.ndarray]:
    if duration <= 1e-8:
        return q1.astype(np.float32), np.zeros_like(q1, dtype=np.float32)

    tau = np.clip(t / duration, 0.0, 1.0)
    tau2 = tau * tau
    tau3 = tau2 * tau
    tau4 = tau3 * tau
    tau5 = tau4 * tau

    s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5
    ds = (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / duration

    q = q0 + s * (q1 - q0)
    qd = ds * (q1 - q0)
    return q.astype(np.float32), qd.astype(np.float32)


def load_motion_first_frame(motion_file: Path) -> dict[str, np.ndarray]:
    data = np.load(motion_file)
    required = ("joint_pos", "body_pos_w", "body_quat_w")
    missing = [key for key in required if key not in data]
    if missing:
        raise KeyError(f"Motion file {motion_file} is missing keys: {missing}")
    return {
        "joint_pos": np.asarray(data["joint_pos"][0], dtype=np.float32),
        "body_pos_w": np.asarray(data["body_pos_w"][0], dtype=np.float32),
        "body_quat_w": np.asarray(data["body_quat_w"][0], dtype=np.float32),
    }


class PM01MujocoPlayer:
    def __init__(
        self,
        config: PM01PlayConfig,
        headless: bool,
        show_ghost: bool = True,
        add_leg_collision_capsules: bool = True,
    ):
        self.config = config
        self.xml_path = config.xml_path
        self.policy_path = config.policy_path
        self.motion_file = config.motion_file
        self.headless = headless
        self.show_ghost = show_ghost
        self.sim_duration = config.sim_duration
        self.warmup_duration = config.warmup_duration
        self.warmup_bias_threshold = config.warmup_bias_threshold
        self.reference_yaw_offset_deg = config.reference_yaw_offset_deg
        self.reference_z_offset = config.reference_z_offset
        self.reference_world_quat_offset = yaw_quat_wxyz(config.reference_yaw_offset_deg)
        self.reference_world_rot_offset = quat_to_rotmat(self.reference_world_quat_offset)

        self.runtime_xml_path = create_augmented_pm01_xml(
            self.xml_path, add_leg_collision_capsules=add_leg_collision_capsules
        )
        self.model = mujoco.MjModel.from_xml_path(str(self.runtime_xml_path))
        self.data = mujoco.MjData(self.model)
        self.session = ort.InferenceSession(str(self.policy_path), providers=["CPUExecutionProvider"])
        self.obs_dim = int(self.session.get_inputs()[0].shape[1])
        self.motion_first_frame = self.align_motion_first_frame(load_motion_first_frame(self.motion_file))
        self.control_dt = 1.0 / self.config.control_hz
        self.decimation = max(1, int(round(self.control_dt / self.model.opt.timestep)))
        self.control_dt = self.decimation * self.model.opt.timestep
        self.default_joint_pos = self.config.default_joint_pos.astype(np.float32)
        self.kp = self.config.kp.astype(np.float32)
        self.kd = self.config.kd.astype(np.float32)
        self.action_scale = self.config.action_scale.astype(np.float32)
        self.default_joint_pos_policy = self.default_joint_pos[POLICY_TO_MUJOCO]
        self.action_scale_policy = self.action_scale[POLICY_TO_MUJOCO]

        self.num_joints = len(PM01_JOINT_NAMES)
        if self.model.nq < 7 + self.num_joints:
            raise RuntimeError(f"Unexpected nq={self.model.nq}, expected at least {7 + self.num_joints}.")
        if self.model.nv < 6 + self.num_joints:
            raise RuntimeError(f"Unexpected nv={self.model.nv}, expected at least {6 + self.num_joints}.")

        self.qpos0 = self.data.qpos.copy()
        self.qvel0 = self.data.qvel.copy()
        ghost_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"{GHOST_PREFIX}LINK_BASE")
        if ghost_body_id < 0:
            raise RuntimeError("ghost_LINK_BASE was not found in the augmented MuJoCo model.")
        ghost_root_joint_id = int(self.model.body_jntadr[ghost_body_id])
        if ghost_root_joint_id < 0:
            raise RuntimeError("ghost_LINK_BASE has no root joint in the augmented MuJoCo model.")
        self.ghost_root_qposadr = int(self.model.jnt_qposadr[ghost_root_joint_id])
        self.ghost_root_dofadr = int(self.model.jnt_dofadr[ghost_root_joint_id])
        self.ghost_joint_qposadr = np.array(
            [int(self.model.joint(f"{GHOST_PREFIX}{name}").qposadr[0]) for name in PM01_JOINT_NAMES], dtype=np.int64
        )
        self.ghost_joint_dofadr = np.array(
            [int(self.model.joint(f"{GHOST_PREFIX}{name}").dofadr[0]) for name in PM01_JOINT_NAMES], dtype=np.int64
        )

        self.last_action = np.zeros(self.num_joints, dtype=np.float32)
        self.time_step = 0
        self.target_pos = self.default_joint_pos.copy()
        self.target_vel = np.zeros(self.num_joints, dtype=np.float32)
        self.current_reference: dict[str, np.ndarray] | None = None
        self.reference_init_joint_pos_mujoco = self.default_joint_pos.copy()
        self.startup_reference_hold_steps = max(0, int(round(self.config.startup_reference_hold_duration / self.control_dt)))
        self.remaining_reference_hold_steps = self.startup_reference_hold_steps

        self.base_lock_enabled = False
        self.mode = "ground_warmup"  # ground_warmup / policy
        self.base_lock_xy = True
        self.base_lock_ori = True
        self.base_lock_pos_w = np.zeros(3, dtype=np.float64)
        self.base_lock_quat_wxyz = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.playback_speed = 1.0

        if abs(self.control_dt - TRAIN_POLICY_DT) > 1e-6:
            print(
                f"[WARN] MuJoCo control_dt={self.control_dt:.4f}s differs from training policy dt={TRAIN_POLICY_DT:.4f}s. "
                "Reference playback speed will not match IsaacLab."
            )

    def align_reference_frame(self, reference: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
        aligned = dict(reference)

        if "body_pos_w" in aligned:
            body_pos_w = np.asarray(aligned["body_pos_w"], dtype=np.float64)
            body_pos_w = body_pos_w @ self.reference_world_rot_offset.T
            body_pos_w[:, 2] += self.reference_z_offset
            aligned["body_pos_w"] = body_pos_w.astype(np.float32)

        if "body_quat_w" in aligned:
            body_quat_w = np.asarray(aligned["body_quat_w"], dtype=np.float64)
            aligned["body_quat_w"] = np.stack(
                [quat_normalize(quat_mul(self.reference_world_quat_offset, quat)) for quat in body_quat_w],
                axis=0,
            ).astype(np.float32)

        return aligned

    def align_motion_first_frame(self, frame: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
        aligned = dict(frame)
        body_pos = np.asarray(frame["body_pos_w"], dtype=np.float64)
        body_pos = body_pos @ self.reference_world_rot_offset.T
        body_pos[:, 2] += self.reference_z_offset
        aligned["body_pos_w"] = body_pos.astype(np.float32)
        body_quat = np.asarray(frame["body_quat_w"], dtype=np.float64)
        aligned["body_quat_w"] = np.stack(
            [quat_normalize(quat_mul(self.reference_world_quat_offset, quat)) for quat in body_quat],
            axis=0,
        ).astype(np.float32)
        aligned["joint_pos"] = np.asarray(frame["joint_pos"], dtype=np.float32)
        return aligned

    def initialize_base_lock_pose(self) -> None:
        qpos = self.data.qpos.copy()
        self.base_lock_pos_w = qpos[:3].astype(np.float64)
        self.base_lock_quat_wxyz = quat_normalize(qpos[3:7]).astype(np.float64)
        self.base_lock_enabled = True

        self.data.qpos[:3] = self.base_lock_pos_w
        self.data.qpos[3:7] = self.base_lock_quat_wxyz
        self.data.qvel[:6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def configure_viewer_camera(self, viewer) -> None:
        root_pos = self.data.qpos[:3].astype(np.float64)
        viewer.cam.lookat[:] = root_pos
        viewer.cam.distance = 2.8
        viewer.cam.azimuth = 140.0
        viewer.cam.elevation = -18.0

    def apply_base_lock(self) -> None:
        if not self.base_lock_enabled:
            return

        if self.base_lock_xy:
            self.data.qpos[0] = self.base_lock_pos_w[0]
            self.data.qpos[1] = self.base_lock_pos_w[1]

        self.data.qpos[2] = self.base_lock_pos_w[2]

        if self.base_lock_ori:
            self.data.qpos[3:7] = self.base_lock_quat_wxyz

        self.data.qvel[:6] = 0.0

    def run_policy(self, obs: np.ndarray, time_step: int) -> dict[str, np.ndarray]:
        # The exported ONNX takes the current observation plus a motion time-step index.
        # Besides actions, it also returns the reference motion state for that time-step.
        outputs = self.session.run(
            None,
            {
                "obs": obs.reshape(1, -1).astype(np.float32),
                "time_step": np.array([[time_step]], dtype=np.float32),
            },
        )
        names = [output.name for output in self.session.get_outputs()]
        return {name: value[0] for name, value in zip(names, outputs, strict=True)}

    def get_robot_state(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        qpos = self.data.qpos.copy()
        qvel = self.data.qvel.copy()

        base_pos = qpos[:3].astype(np.float32)
        base_quat = quat_normalize(qpos[3:7]).astype(np.float32)
        joint_pos = qpos[7 : 7 + self.num_joints].astype(np.float32)
        joint_vel = qvel[6 : 6 + self.num_joints].astype(np.float32)

        vel_world = qvel[:3].astype(np.float64)
        base_rot = quat_to_rotmat(base_quat)
        base_lin_vel_b = (base_rot.T @ vel_world).astype(np.float32)
        base_ang_vel_b = qvel[3:6].astype(np.float32)
        return (
            base_pos,
            base_quat,
            base_lin_vel_b,
            base_ang_vel_b,
            joint_pos[POLICY_TO_MUJOCO],
            joint_vel[POLICY_TO_MUJOCO],
        )

    def build_observation(self, reference: dict[str, np.ndarray]) -> np.ndarray:
        base_pos, base_quat, base_lin_vel_b, base_ang_vel_b, joint_pos, joint_vel = self.get_robot_state()

        ref_joint_pos = reference["joint_pos"].astype(np.float32)
        ref_joint_vel = reference["joint_vel"].astype(np.float32)
        ref_body_pos = reference["body_pos_w"].astype(np.float32)
        ref_body_quat = reference["body_quat_w"].astype(np.float32)

        motion_anchor_pos_b, motion_anchor_ori_b = build_motion_anchor_obs(
            robot_pos_w=base_pos,
            robot_quat_wxyz=base_quat,
            ref_pos_w=ref_body_pos[0],
            ref_quat_wxyz=ref_body_quat[0],
        )

        return np.concatenate(
            [
                # command
                ref_joint_pos,
                ref_joint_vel,
                # full-observation terms
                motion_anchor_pos_b,
                motion_anchor_ori_b,
                base_lin_vel_b,
                base_ang_vel_b,
                # robot state
                joint_pos - self.default_joint_pos_policy,
                joint_vel,
                # previous action
                self.last_action,
            ],
            dtype=np.float32,
        )

    def step_controller(self) -> None:
        if self.remaining_reference_hold_steps > 0:
            self.current_reference = {
                "joint_pos": self.motion_first_frame["joint_pos"],
                "body_pos_w": self.motion_first_frame["body_pos_w"],
                "body_quat_w": self.motion_first_frame["body_quat_w"],
            }
            self.target_pos = self.reference_init_joint_pos_mujoco.copy()
            self.target_vel = np.zeros(self.num_joints, dtype=np.float32)
            self.remaining_reference_hold_steps -= 1
            return

        # First query the reference motion at the current time-step, then build the
        # observation from the robot state and that reference, and finally ask the
        # policy for the next action.
        reference = self.align_reference_frame(self.run_policy(np.zeros(self.obs_dim, dtype=np.float32), self.time_step))
        obs = self.build_observation(reference)
        policy_out = self.run_policy(obs, self.time_step)
        self.current_reference = reference

        self.last_action = policy_out["actions"].astype(np.float32)
        target_pos_policy = self.default_joint_pos_policy + self.action_scale_policy * self.last_action
        self.target_pos = self.default_joint_pos.copy()
        self.target_vel = np.zeros(self.num_joints, dtype=np.float32)
        self.target_pos[POLICY_TO_MUJOCO] = target_pos_policy
        self.time_step += 1

    def apply_reference_ghost(self) -> None:
        if (not self.show_ghost) or self.current_reference is None:
            return

        ref_root_pos = self.current_reference["body_pos_w"][0].astype(np.float64)
        ref_root_quat = quat_normalize(self.current_reference["body_quat_w"][0]).astype(np.float64)
        ref_joint_policy = self.current_reference["joint_pos"].astype(np.float64)
        ref_joint_mujoco = np.zeros(self.num_joints, dtype=np.float64)
        ref_joint_mujoco[POLICY_TO_MUJOCO] = ref_joint_policy

        self.data.qpos[self.ghost_root_qposadr : self.ghost_root_qposadr + 3] = ref_root_pos
        self.data.qpos[self.ghost_root_qposadr + 3 : self.ghost_root_qposadr + 7] = ref_root_quat
        self.data.qpos[self.ghost_joint_qposadr] = ref_joint_mujoco
        self.data.qvel[self.ghost_root_dofadr : self.ghost_root_dofadr + 6] = 0.0
        self.data.qvel[self.ghost_joint_dofadr] = 0.0

    def apply_pd(self) -> None:
        qpos = self.data.qpos[7 : 7 + self.num_joints]
        qvel = self.data.qvel[6 : 6 + self.num_joints]
        torque = self.kp * (self.target_pos - qpos) + self.kd * (self.target_vel - qvel)

        if self.model.nu >= self.num_joints:
            self.data.ctrl[: self.num_joints] = torque
        else:
            self.data.qfrc_applied[6 : 6 + self.num_joints] = torque

    def reset_state(self) -> None:
        self.last_action.fill(0.0)
        self.time_step = 0
        self.target_pos = self.default_joint_pos.copy()
        self.target_vel = np.zeros(self.num_joints, dtype=np.float32)
        self.remaining_reference_hold_steps = self.startup_reference_hold_steps

        self.mode = "ground_warmup"
        self.base_lock_enabled = False

        self.data.qpos[:] = self.qpos0
        self.data.qvel[:] = self.qvel0
        if self.model.nu > 0:
            self.data.ctrl[:] = 0.0
        self.data.qfrc_applied[:] = 0.0

        ref_frame = self.motion_first_frame
        ref_joint_policy = ref_frame["joint_pos"].astype(np.float32)
        self.reference_init_joint_pos_mujoco = self.default_joint_pos.copy()
        self.reference_init_joint_pos_mujoco[POLICY_TO_MUJOCO] = ref_joint_policy
        ref_root_pos = ref_frame["body_pos_w"][0].astype(np.float64)
        ref_root_quat = quat_normalize(ref_frame["body_quat_w"][0]).astype(np.float64)
        self.data.qpos[:3] = ref_root_pos
        self.data.qpos[3:7] = ref_root_quat
        self.data.qvel[:6] = 0.0

        self.current_reference = {
            "joint_pos": ref_joint_policy,
            "body_pos_w": ref_frame["body_pos_w"],
            "body_quat_w": ref_frame["body_quat_w"],
        }
        self.initialize_base_lock_pose()
        self.apply_reference_ghost()
        mujoco.mj_forward(self.model, self.data)

    def run_warmup(self, viewer=None) -> None:
        # Warmup moves the robot from the XML/default pose to the configured initial
        # target pose before the policy starts, so policy rollout does not begin from
        # an arbitrary MuJoCo reset pose.
        q_init = self.data.qpos[7 : 7 + self.num_joints].copy().astype(np.float32)
        if self.config.warmup_target == "reference_first_frame":
            q_goal = self.reference_init_joint_pos_mujoco.copy()
        elif self.config.warmup_target == "default_joint_pos":
            q_goal = self.default_joint_pos.copy()
        else:
            raise ValueError(
                f"Unsupported warmup_target='{self.config.warmup_target}'. "
                "Use 'reference_first_frame' or 'default_joint_pos'."
            )

        max_bias = float(np.max(np.abs(q_init - q_goal)))
        if max_bias > self.warmup_bias_threshold:
            print(
                f"[WARN] Warmup joint bias is large: max |q_init-q_goal| = {max_bias:.3f} rad "
                f"> threshold {self.warmup_bias_threshold:.3f} rad. Continue anyway in MuJoCo."
            )

        total_steps = int(np.ceil(self.warmup_duration / self.model.opt.timestep))

        self.last_action.fill(0.0)
        self.time_step = 0
        self.mode = "ground_warmup"
        self.base_lock_enabled = True

        for step in range(total_steps):
            phase = min(step * self.model.opt.timestep, self.warmup_duration)
            q_cmd, qd_cmd = quintic_interpolate(q_init, q_goal, self.warmup_duration, phase)

            self.target_pos = q_cmd
            self.target_vel = qd_cmd

            if viewer is not None:
                with viewer.lock():
                    if self.base_lock_enabled:
                        self.apply_base_lock()
                        mujoco.mj_forward(self.model, self.data)
                    self.apply_pd()
                    mujoco.mj_step(self.model, self.data)
                    if self.base_lock_enabled:
                        self.apply_base_lock()
                    self.apply_reference_ghost()
                    mujoco.mj_forward(self.model, self.data)
                viewer.sync()
                time.sleep(self.model.opt.timestep)
            else:
                if self.base_lock_enabled:
                    self.apply_base_lock()
                    mujoco.mj_forward(self.model, self.data)
                self.apply_pd()
                mujoco.mj_step(self.model, self.data)
                if self.base_lock_enabled:
                    self.apply_base_lock()
                self.apply_reference_ghost()
                mujoco.mj_forward(self.model, self.data)

        self.target_pos = q_goal.copy()
        self.target_vel = np.zeros_like(q_goal, dtype=np.float32)
        if self.base_lock_enabled:
            self.data.qpos[7 : 7 + self.num_joints] = q_goal
            self.data.qvel[6 : 6 + self.num_joints] = 0.0
            self.apply_base_lock()
            self.apply_reference_ghost()
            mujoco.mj_forward(self.model, self.data)
        self.base_lock_enabled = False
        self.mode = "policy"

    def _single_step(self, sim_step: int) -> int:
        if self.mode == "policy":
            if sim_step % self.decimation == 0:
                self.step_controller()
            self.apply_pd()
            mujoco.mj_step(self.model, self.data)
            self.apply_reference_ghost()
            mujoco.mj_forward(self.model, self.data)
            return sim_step + 1

        return sim_step

    def run(self) -> None:
        total_steps = int(self.sim_duration / self.model.opt.timestep)

        if not self.headless and mujoco.viewer is None:
            raise RuntimeError("mujoco.viewer is not available. Use --headless or install viewer support.")

        self.reset_state()

        if self.headless:
            print("[INFO] Ground warmup to configured default_joint_pos...")
            self.run_warmup(viewer=None)
            print("[INFO] Warmup finished. Entering policy...")

            sim_step = 0
            while sim_step < total_steps:
                sim_step = self._single_step(sim_step)
            return

        paused = False
        request_reset = False
        request_rewarmup = False
        sim_step = 0
        playback_step_carry = 0.0

        def key_callback(keycode: int) -> None:
            nonlocal paused, request_reset, request_rewarmup, sim_step, playback_step_carry

            try:
                key = chr(keycode).lower()
            except ValueError:
                return

            if key == " ":
                paused = not paused
                print(f"[INFO] {'Paused' if paused else 'Running'}")

            elif key == "r":
                request_reset = True

            elif key == "w":
                request_rewarmup = True

            elif key == "s" and paused:
                with viewer.lock():
                    sim_step = self._single_step(sim_step)
                viewer.sync()
                print("[INFO] Step once while paused")

            elif key in ("+", "="):
                self.playback_speed = min(self.playback_speed * 1.25, 240.0)
                playback_step_carry = 0.0
                print(f"[INFO] Playback speed: {self.playback_speed:.2f}x")

            elif key in ("-", "_"):
                self.playback_speed = max(self.playback_speed / 1.25, 0.1)
                playback_step_carry = 0.0
                print(f"[INFO] Playback speed: {self.playback_speed:.2f}x")

        with mujoco.viewer.launch_passive(self.model, self.data, key_callback=key_callback) as viewer:
            start = time.time()
            with viewer.lock():
                self.configure_viewer_camera(viewer)
            viewer.sync()

            print("[INFO] Ground warmup to configured default_joint_pos...")
            self.run_warmup(viewer=viewer)
            print("[INFO] Warmup finished. Robot stays on ground.")
            print("[INFO] Keys:")
            print("       r: reset and warmup again")
            print("       w: rerun warmup")
            print("       space: pause/resume")
            print("       s: single-step while paused")
            print("       +/-: decrease/increase playback speed")

            while viewer.is_running() and sim_step < total_steps:
                t0 = time.time()

                if request_reset:
                    with viewer.lock():
                        self.reset_state()
                        self.configure_viewer_camera(viewer)
                    request_reset = False
                    playback_step_carry = 0.0
                    print("[INFO] Reset complete, re-running warmup...")
                    self.run_warmup(viewer=viewer)
                    viewer.sync()
                    time.sleep(0.01)
                    continue

                if request_rewarmup:
                    with viewer.lock():
                        self.base_lock_enabled = False
                        self.initialize_base_lock_pose()
                    request_rewarmup = False
                    playback_step_carry = 0.0
                    print("[INFO] Re-running ground warmup...")
                    self.run_warmup(viewer=viewer)
                    viewer.sync()
                    time.sleep(0.01)
                    continue

                if not paused:
                    playback_step_carry += self.playback_speed
                    steps_this_tick = int(playback_step_carry)
                    playback_step_carry -= steps_this_tick
                    with viewer.lock():
                        for _ in range(steps_this_tick):
                            if sim_step >= total_steps:
                                break
                            sim_step = self._single_step(sim_step)

                viewer.sync()

                if paused:
                    time.sleep(0.01)
                    continue

                if self.playback_speed >= 1.0:
                    # When playback_speed > 1, speed comes from stepping multiple sim
                    # steps per viewer tick rather than only shortening sleep time.
                    target_wall_dt = self.model.opt.timestep
                else:
                    # For slow motion, keep the sim step count sparse and stretch wall
                    # time between viewer updates.
                    target_wall_dt = self.model.opt.timestep / self.playback_speed
                sleep_time = target_wall_dt - (time.time() - t0)
                if sleep_time > 0:
                    time.sleep(sleep_time)

            print(f"[INFO] Finished {sim_step} sim steps in {time.time() - start:.2f}s.")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run PM01 ONNX policy in MuJoCo with YAML-configured 50Hz control aligned to IsaacLab training."
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_CONFIG_PATH,
        help="YAML config for PM01 MuJoCo play. Examples: config/pm01/mujoco_play/fight.yaml or walk.yaml",
    )
    parser.add_argument("--sim-duration", type=float, default=None, help="Override simulation duration in seconds.")
    parser.add_argument("--warmup-duration", type=float, default=None, help="Override quintic PD warmup duration.")
    parser.add_argument("--control-hz", type=float, default=None, help="Override control frequency in Hz.")
    parser.add_argument(
        "--warmup-bias-threshold",
        type=float,
        default=None,
        help="Override the warning threshold for |current_joint - configured default_joint_pos|.",
    )
    parser.add_argument(
        "--reference-yaw-offset-deg",
        type=float,
        default=None,
        help="Override the world-frame yaw offset applied to the reference motion before ghost display and anchor observation.",
    )
    parser.add_argument(
        "--no-leg-collision-fix",
        action="store_true",
        help="Disable supplemental thigh/shank collision capsules for PM01 MuJoCo playback.",
    )
    parser.add_argument("--no-ghost", action="store_true", help="Disable rendering the reference ghost robot.")
    parser.add_argument("--headless", action="store_true", help="Run without viewer.")
    args = parser.parse_args()

    config = load_play_config(args.config)
    if args.sim_duration is not None:
        config.sim_duration = args.sim_duration
    if args.warmup_duration is not None:
        config.warmup_duration = args.warmup_duration
    if args.control_hz is not None:
        config.control_hz = args.control_hz
    if args.warmup_bias_threshold is not None:
        config.warmup_bias_threshold = args.warmup_bias_threshold
    if args.reference_yaw_offset_deg is not None:
        config.reference_yaw_offset_deg = args.reference_yaw_offset_deg

    if not config.xml_path.is_file():
        raise FileNotFoundError(f"MuJoCo XML not found: {config.xml_path}")
    if not config.policy_path.is_file():
        raise FileNotFoundError(f"ONNX policy not found: {config.policy_path}")
    if not config.motion_file.is_file():
        raise FileNotFoundError(f"Motion file not found: {config.motion_file}")

    print(f"[INFO] Using PM01 play config: {config.name}")
    print(f"[INFO]   XML: {config.xml_path}")
    print(f"[INFO]   policy: {config.policy_path}")
    print(f"[INFO]   motion: {config.motion_file}")
    print(f"[INFO]   control_hz: {config.control_hz}")

    player = PM01MujocoPlayer(
        config=config,
        headless=args.headless,
        show_ghost=not args.no_ghost,
        add_leg_collision_capsules=not args.no_leg_collision_fix,
    )
    player.run()


if __name__ == "__main__":
    main()
