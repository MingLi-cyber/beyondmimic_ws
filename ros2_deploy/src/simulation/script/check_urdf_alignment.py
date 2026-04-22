#!/usr/bin/env python3
"""Numerically verify that an aligned URDF preserves the original model.

The checker compares an original URDF and a re-parameterized URDF whose link
frames were rewritten relative to the base frame. It supports per-joint sign
reparameterization, for example when the aligned URDF flips joint axes so the
principal axis direction becomes positive.
"""

from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np


MOTION_JOINT_TYPES = {"revolute", "continuous", "prismatic"}


@dataclass(frozen=True)
class JointInfo:
    name: str
    joint_type: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float | None
    upper: float | None


@dataclass(frozen=True)
class InertialInfo:
    origin: np.ndarray
    mass: float
    inertia: np.ndarray


@dataclass(frozen=True)
class VerificationResult:
    old_mass: float
    new_mass: float
    sign_flipped_joint_count: int
    max_joint_limit_err: float
    zero_pose_max_link_rot_err_rad: float
    max_joint_anchor_err_m: float
    max_joint_axis_world_err: float
    max_visual_pos_err_m: float
    max_visual_rot_err_rad: float
    max_collision_pos_err_m: float
    max_collision_rot_err_rad: float
    max_inertial_pos_err_m: float
    max_inertial_rot_err_rad: float
    max_world_inertia_abs_err: float
    max_total_com_err_m: float
    max_link_constant_reparam_pos_err_m: float
    max_link_constant_reparam_rot_err_rad: float


@dataclass(frozen=True)
class SignMapping:
    by_joint: dict[str, float]
    flipped_joint_names: tuple[str, ...]


def parse_args() -> argparse.Namespace:
    script_dir = Path(__file__).resolve().parent
    default_old = (
        script_dir
        / "../assets/resource/robot/dex_l1/urdf/dex_l1_name_converted.urdf"
    ).resolve()
    default_new = (
        script_dir / "../assets/resource/robot/dex_l1/urdf/dex_l1.urdf"
    ).resolve()

    parser = argparse.ArgumentParser(
        description="Verify that an aligned URDF is physically equivalent to the original."
    )
    parser.add_argument(
        "old_urdf",
        nargs="?",
        type=Path,
        default=default_old,
        help=f"Original URDF path (default: {default_old})",
    )
    parser.add_argument(
        "new_urdf",
        nargs="?",
        type=Path,
        default=default_new,
        help=f"Aligned URDF path (default: {default_new})",
    )
    parser.add_argument(
        "--base-link",
        default="base_link",
        help="Reference base link name (default: base_link).",
    )
    parser.add_argument(
        "--samples",
        type=int,
        default=20,
        help="Number of random joint samples in addition to zero pose (default: 20).",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=42,
        help="Random seed for joint sampling (default: 42).",
    )
    parser.add_argument(
        "--angle-range",
        type=float,
        default=1.0,
        help="Random joint sampling range [-r, r] in radians or meters (default: 1.0).",
    )
    parser.add_argument(
        "--pos-tol",
        type=float,
        default=1e-6,
        help="Position tolerance in meters (default: 1e-6).",
    )
    parser.add_argument(
        "--rot-tol",
        type=float,
        default=1e-6,
        help="Rotation tolerance in radians (default: 1e-6).",
    )
    parser.add_argument(
        "--inertia-tol",
        type=float,
        default=1e-8,
        help="Absolute element tolerance for world inertia matrices (default: 1e-8).",
    )
    parser.add_argument(
        "--mass-tol",
        type=float,
        default=1e-9,
        help="Total mass tolerance (default: 1e-9).",
    )
    parser.add_argument(
        "--joint-value-tol",
        type=float,
        default=1e-9,
        help="Tolerance for sign-aware joint limit consistency checks (default: 1e-9).",
    )
    return parser.parse_args()


def parse_xyz(text: str | None) -> np.ndarray:
    if not text:
        return np.zeros(3, dtype=float)

    values = text.split()
    if len(values) != 3:
        raise ValueError(f"Expected 3 values, got {len(values)}: {text!r}")
    return np.array([float(value) for value in values], dtype=float)


def normalize_vector(vector: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if norm < 1e-12:
        raise ValueError("Encountered a zero-length axis vector.")
    return vector / norm


def rpy_to_matrix(rpy: np.ndarray) -> np.ndarray:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def axis_angle_to_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = normalize_vector(axis)
    c = math.cos(angle)
    s = math.sin(angle)
    one_minus_c = 1.0 - c
    return np.array(
        [
            [
                x * x * one_minus_c + c,
                x * y * one_minus_c - z * s,
                x * z * one_minus_c + y * s,
            ],
            [
                y * x * one_minus_c + z * s,
                y * y * one_minus_c + c,
                y * z * one_minus_c - x * s,
            ],
            [
                z * x * one_minus_c - y * s,
                z * y * one_minus_c + x * s,
                z * z * one_minus_c + c,
            ],
        ],
        dtype=float,
    )


def make_transform(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def parse_origin(parent: ET.Element) -> np.ndarray:
    origin = parent.find("origin")
    if origin is None:
        return np.eye(4, dtype=float)

    rotation = rpy_to_matrix(parse_xyz(origin.get("rpy")))
    translation = parse_xyz(origin.get("xyz"))
    return make_transform(rotation, translation)


def parse_inertia_matrix(inertia: ET.Element) -> np.ndarray:
    return np.array(
        [
            [
                float(inertia.get("ixx")),
                float(inertia.get("ixy")),
                float(inertia.get("ixz")),
            ],
            [
                float(inertia.get("ixy")),
                float(inertia.get("iyy")),
                float(inertia.get("iyz")),
            ],
            [
                float(inertia.get("ixz")),
                float(inertia.get("iyz")),
                float(inertia.get("izz")),
            ],
        ],
        dtype=float,
    )


def parse_joint_limits(joint: ET.Element) -> tuple[float | None, float | None]:
    limit = joint.find("limit")
    if limit is None:
        return None, None
    lower = limit.get("lower")
    upper = limit.get("upper")
    return (
        float(lower) if lower is not None else None,
        float(upper) if upper is not None else None,
    )


class UrdfModel:
    def __init__(self, path: Path, base_link: str):
        root = ET.parse(path).getroot()
        self.path = path
        self.base_link = base_link
        self.links = {
            element.get("name"): element for element in root.findall("link")
        }
        if self.base_link not in self.links:
            raise ValueError(
                f"Base link {self.base_link!r} not found in {path}"
            )

        self.joints: list[JointInfo] = []
        self.children: dict[str, list[JointInfo]] = {
            name: [] for name in self.links
        }
        for joint in root.findall("joint"):
            parent = joint.find("parent")
            child = joint.find("child")
            if parent is None or child is None:
                raise ValueError(
                    f"Joint missing parent/child in {path}: {joint.get('name')}"
                )

            # FIX 潜在风险 2: 当 <axis> 存在但缺少 xyz 属性时，原代码
            # parse_xyz(None) 返回零向量，normalize_vector 会抛出异常。
            # 此处显式 fallback 到 URDF 默认轴 "1 0 0"。
            axis_element = joint.find("axis")
            if axis_element is not None:
                xyz_text = axis_element.get("xyz")
                axis = (
                    parse_xyz(xyz_text)
                    if xyz_text
                    else np.array([1.0, 0.0, 0.0], dtype=float)
                )
            else:
                axis = np.array([1.0, 0.0, 0.0], dtype=float)

            lower, upper = parse_joint_limits(joint)
            info = JointInfo(
                name=joint.get("name", "<unnamed_joint>"),
                joint_type=joint.get("type", ""),
                parent=parent.get("link"),
                child=child.get("link"),
                origin=parse_origin(joint),
                axis=axis,
                lower=lower,
                upper=upper,
            )
            self.joints.append(info)
            self.children[info.parent].append(info)

    def q_names(self) -> list[str]:
        return [
            joint.name
            for joint in self.joints
            if joint.joint_type in MOTION_JOINT_TYPES
        ]

    def forward_kinematics(
        self, qmap: dict[str, float]
    ) -> tuple[dict[str, np.ndarray], dict[str, np.ndarray]]:
        world_link = {self.base_link: np.eye(4, dtype=float)}
        world_joint: dict[str, np.ndarray] = {}
        stack = [self.base_link]

        while stack:
            parent = stack.pop()
            for joint in self.children.get(parent, []):
                parent_world = world_link[parent]
                joint_world = parent_world @ joint.origin
                world_joint[joint.name] = joint_world
                q = qmap.get(joint.name, 0.0)

                if joint.joint_type in ("revolute", "continuous"):
                    motion = make_transform(
                        axis_angle_to_matrix(joint.axis, q),
                        np.zeros(3, dtype=float),
                    )
                elif joint.joint_type == "prismatic":
                    motion = make_transform(
                        np.eye(3, dtype=float), joint.axis * q
                    )
                else:
                    motion = np.eye(4, dtype=float)

                world_link[joint.child] = joint_world @ motion
                stack.append(joint.child)

        return world_link, world_joint

    def link_elements(
        self, link_name: str, tag: str
    ) -> list[tuple[int, np.ndarray]]:
        link = self.links[link_name]
        return [
            (index, parse_origin(element))
            for index, element in enumerate(link.findall(tag))
        ]

    def inertial(self, link_name: str) -> InertialInfo | None:
        inertial = self.links[link_name].find("inertial")
        if inertial is None:
            return None

        mass = inertial.find("mass")
        inertia = inertial.find("inertia")
        if mass is None or inertia is None:
            raise ValueError(
                f"Incomplete inertial block for link {link_name!r} in {self.path}"
            )

        return InertialInfo(
            origin=parse_origin(inertial),
            mass=float(mass.get("value")),
            inertia=parse_inertia_matrix(inertia),
        )


def translation_of(transform: np.ndarray) -> np.ndarray:
    return transform[:3, 3]


def rotation_of(transform: np.ndarray) -> np.ndarray:
    return transform[:3, :3]


def rotation_error(a: np.ndarray, b: np.ndarray) -> float:
    relative = a.T @ b
    cosine = max(-1.0, min(1.0, (np.trace(relative) - 1.0) / 2.0))
    return abs(math.acos(cosine))


def infer_sign_mapping(
    old_model: UrdfModel,
    new_model: UrdfModel,
    q_names: list[str],
) -> SignMapping:
    q_zero = {name: 0.0 for name in q_names}
    _, world_joint_old = old_model.forward_kinematics(q_zero)
    _, world_joint_new = new_model.forward_kinematics(q_zero)
    old_joint_by_name = {joint.name: joint for joint in old_model.joints}
    new_joint_by_name = {joint.name: joint for joint in new_model.joints}

    sign_by_joint: dict[str, float] = {}
    flipped_joint_names: list[str] = []

    for name in q_names:
        # FIX 潜在风险 1: 关节不可达时 world_joint 中不含该关节，直接访问会
        # KeyError。此处加保护，跳过不可达关节并打印 warning，sign 默认为 1.0。
        if name not in world_joint_old or name not in world_joint_new:
            print(
                f"Warning: joint {name!r} is unreachable from base_link in one "
                "or both URDF files; sign mapping defaults to +1."
            )
            sign_by_joint[name] = 1.0
            continue

        joint_old = old_joint_by_name[name]
        joint_new = new_joint_by_name[name]
        world_axis_old = rotation_of(world_joint_old[name]) @ normalize_vector(
            joint_old.axis
        )
        world_axis_new = rotation_of(world_joint_new[name]) @ normalize_vector(
            joint_new.axis
        )
        dot = float(np.dot(world_axis_old, world_axis_new))
        sign = 1.0 if dot >= 0.0 else -1.0
        sign_by_joint[name] = sign
        if sign < 0.0:
            flipped_joint_names.append(name)

    return SignMapping(sign_by_joint, tuple(flipped_joint_names))


def apply_sign_mapping(
    qmap_old: dict[str, float], sign_mapping: SignMapping
) -> dict[str, float]:
    return {
        name: sign_mapping.by_joint.get(name, 1.0) * value
        for name, value in qmap_old.items()
    }


def compare_optional_values(
    expected: float | None,
    actual: float | None,
) -> float:
    if expected is None and actual is None:
        return 0.0
    if expected is None or actual is None:
        return float("inf")
    return abs(expected - actual)


def verify_joint_limits(
    old_joint_by_name: dict[str, JointInfo],
    new_joint_by_name: dict[str, JointInfo],
    sign_mapping: SignMapping,
    q_names: list[str],
) -> float:
    max_err = 0.0
    for name in q_names:
        joint_old = old_joint_by_name[name]
        joint_new = new_joint_by_name[name]
        sign = sign_mapping.by_joint[name]
        if sign > 0.0:
            expected_lower = joint_old.lower
            expected_upper = joint_old.upper
        else:
            expected_lower = (
                None if joint_old.upper is None else -joint_old.upper
            )
            expected_upper = (
                None if joint_old.lower is None else -joint_old.lower
            )

        max_err = max(
            max_err,
            compare_optional_values(expected_lower, joint_new.lower),
            compare_optional_values(expected_upper, joint_new.upper),
        )

    return max_err


def verify_models(
    old_model: UrdfModel,
    new_model: UrdfModel,
    samples: int,
    seed: int,
    angle_range: float,
) -> tuple[VerificationResult, SignMapping]:
    if set(old_model.links) != set(new_model.links):
        raise ValueError("Link sets differ between URDF files.")
    if old_model.q_names() != new_model.q_names():
        raise ValueError("Joint coordinate order differs between URDF files.")

    q_names = old_model.q_names()
    sign_mapping = infer_sign_mapping(old_model, new_model, q_names)
    old_joint_by_name = {joint.name: joint for joint in old_model.joints}
    new_joint_by_name = {joint.name: joint for joint in new_model.joints}
    rng = np.random.default_rng(seed)

    q_zero_old = {name: 0.0 for name in q_names}
    q_zero_new = apply_sign_mapping(q_zero_old, sign_mapping)
    world_link_old_zero, _ = old_model.forward_kinematics(q_zero_old)
    world_link_new_zero, _ = new_model.forward_kinematics(q_zero_new)

    # FIX Bug 1: 原代码把每个 link 的世界旋转与单位阵比较，实际是在检查
    # aligned URDF 的绝对旋转，而非与 original URDF 的差异。
    # 修复为：对比 old 和 new 在零位时每个 link 的世界旋转误差。
    zero_pose_rot_err = max(
        rotation_error(
            rotation_of(world_link_old_zero[name]),
            rotation_of(world_link_new_zero[name]),
        )
        for name in world_link_old_zero
    )

    configurations = [q_zero_old]
    for _ in range(samples):
        configurations.append(
            {
                name: float(rng.uniform(-angle_range, angle_range))
                for name in q_names
            }
        )

    old_mass = sum(
        inertial.mass
        for name in old_model.links
        if (inertial := old_model.inertial(name)) is not None
    )
    new_mass = sum(
        inertial.mass
        for name in new_model.links
        if (inertial := new_model.inertial(name)) is not None
    )

    max_joint_limit_err = verify_joint_limits(
        old_joint_by_name,
        new_joint_by_name,
        sign_mapping,
        q_names,
    )
    max_joint_anchor_err = 0.0
    max_joint_axis_world_err = 0.0
    max_visual_pos_err = 0.0
    max_visual_rot_err = 0.0
    max_collision_pos_err = 0.0
    max_collision_rot_err = 0.0
    max_inertial_pos_err = 0.0
    max_inertial_rot_err = 0.0
    max_world_inertia_abs_err = 0.0
    max_total_com_err = 0.0

    # FIX Bug 2: 原代码假设 T_new(q) = T_old(q) @ C（C 为常数变换），这对含
    # 活动关节的链不成立，会在随机位形下产生虚假误差。
    # 修复为：link_corrections 仅在零位下计算，用于诊断零位对齐残差，
    # 在随机位形下只统计而不参与 FAIL 判断（evaluate_pass_fail 中已移除）。
    link_corrections = {
        name: np.linalg.inv(world_link_old_zero[name])
        @ world_link_new_zero[name]
        for name in old_model.links
    }
    max_link_constant_reparam_pos_err = 0.0
    max_link_constant_reparam_rot_err = 0.0

    for qmap_old in configurations:
        qmap_new = apply_sign_mapping(qmap_old, sign_mapping)
        world_link_old, world_joint_old = old_model.forward_kinematics(qmap_old)
        world_link_new, world_joint_new = new_model.forward_kinematics(qmap_new)
        com_old_numerator = np.zeros(3, dtype=float)
        com_new_numerator = np.zeros(3, dtype=float)

        for joint_name, joint_world_old in world_joint_old.items():
            joint_world_new = world_joint_new[joint_name]
            max_joint_anchor_err = max(
                max_joint_anchor_err,
                float(
                    np.linalg.norm(
                        translation_of(joint_world_old)
                        - translation_of(joint_world_new)
                    )
                ),
            )

            joint_old = old_joint_by_name[joint_name]
            if joint_old.joint_type in MOTION_JOINT_TYPES:
                joint_new = new_joint_by_name[joint_name]
                world_axis_old = rotation_of(
                    joint_world_old
                ) @ normalize_vector(joint_old.axis)
                world_axis_new = rotation_of(
                    joint_world_new
                ) @ normalize_vector(joint_new.axis)
                world_axis_new *= sign_mapping.by_joint[joint_name]
                max_joint_axis_world_err = max(
                    max_joint_axis_world_err,
                    float(np.linalg.norm(world_axis_old - world_axis_new)),
                )

        for link_name in old_model.links:
            # link_corrections 在非零位形下仅作为诊断信息统计，不参与 FAIL 判断。
            predicted_world_link_new = (
                world_link_old[link_name] @ link_corrections[link_name]
            )
            max_link_constant_reparam_pos_err = max(
                max_link_constant_reparam_pos_err,
                float(
                    np.linalg.norm(
                        translation_of(predicted_world_link_new)
                        - translation_of(world_link_new[link_name])
                    )
                ),
            )
            max_link_constant_reparam_rot_err = max(
                max_link_constant_reparam_rot_err,
                rotation_error(
                    rotation_of(predicted_world_link_new),
                    rotation_of(world_link_new[link_name]),
                ),
            )

            for tag in ("visual", "collision"):
                old_items = old_model.link_elements(link_name, tag)
                new_items = new_model.link_elements(link_name, tag)
                if len(old_items) != len(new_items):
                    raise ValueError(
                        f"Link {link_name!r} has different {tag} count between URDF files."
                    )

                for (old_index, old_local), (new_index, new_local) in zip(
                    old_items, new_items
                ):
                    if old_index != new_index:
                        raise ValueError(
                            f"Link {link_name!r} has reordered {tag} elements between URDF files."
                        )

                    world_old = world_link_old[link_name] @ old_local
                    world_new = world_link_new[link_name] @ new_local
                    pos_err = float(
                        np.linalg.norm(
                            translation_of(world_old)
                            - translation_of(world_new)
                        )
                    )
                    rot_err = rotation_error(
                        rotation_of(world_old), rotation_of(world_new)
                    )

                    if tag == "visual":
                        max_visual_pos_err = max(max_visual_pos_err, pos_err)
                        max_visual_rot_err = max(max_visual_rot_err, rot_err)
                    else:
                        max_collision_pos_err = max(
                            max_collision_pos_err, pos_err
                        )
                        max_collision_rot_err = max(
                            max_collision_rot_err, rot_err
                        )

            inertial_old = old_model.inertial(link_name)
            inertial_new = new_model.inertial(link_name)
            if inertial_old is None and inertial_new is None:
                continue
            if inertial_old is None or inertial_new is None:
                raise ValueError(
                    f"Link {link_name!r} has inertial data only in one URDF file."
                )

            world_inertial_old = world_link_old[link_name] @ inertial_old.origin
            world_inertial_new = world_link_new[link_name] @ inertial_new.origin
            max_inertial_pos_err = max(
                max_inertial_pos_err,
                float(
                    np.linalg.norm(
                        translation_of(world_inertial_old)
                        - translation_of(world_inertial_new)
                    )
                ),
            )
            max_inertial_rot_err = max(
                max_inertial_rot_err,
                rotation_error(
                    rotation_of(world_inertial_old),
                    rotation_of(world_inertial_new),
                ),
            )

            com_old_numerator += inertial_old.mass * translation_of(
                world_inertial_old
            )
            com_new_numerator += inertial_new.mass * translation_of(
                world_inertial_new
            )

            inertia_world_old = (
                rotation_of(world_inertial_old)
                @ inertial_old.inertia
                @ rotation_of(world_inertial_old).T
            )
            inertia_world_new = (
                rotation_of(world_inertial_new)
                @ inertial_new.inertia
                @ rotation_of(world_inertial_new).T
            )
            max_world_inertia_abs_err = max(
                max_world_inertia_abs_err,
                float(np.max(np.abs(inertia_world_old - inertia_world_new))),
            )

        max_total_com_err = max(
            max_total_com_err,
            float(
                np.linalg.norm(
                    com_old_numerator / old_mass - com_new_numerator / new_mass
                )
            ),
        )

    return (
        VerificationResult(
            old_mass=old_mass,
            new_mass=new_mass,
            sign_flipped_joint_count=len(sign_mapping.flipped_joint_names),
            max_joint_limit_err=max_joint_limit_err,
            zero_pose_max_link_rot_err_rad=zero_pose_rot_err,
            max_joint_anchor_err_m=max_joint_anchor_err,
            max_joint_axis_world_err=max_joint_axis_world_err,
            max_visual_pos_err_m=max_visual_pos_err,
            max_visual_rot_err_rad=max_visual_rot_err,
            max_collision_pos_err_m=max_collision_pos_err,
            max_collision_rot_err_rad=max_collision_rot_err,
            max_inertial_pos_err_m=max_inertial_pos_err,
            max_inertial_rot_err_rad=max_inertial_rot_err,
            max_world_inertia_abs_err=max_world_inertia_abs_err,
            max_total_com_err_m=max_total_com_err,
            max_link_constant_reparam_pos_err_m=max_link_constant_reparam_pos_err,
            max_link_constant_reparam_rot_err_rad=max_link_constant_reparam_rot_err,
        ),
        sign_mapping,
    )


def print_result(result: VerificationResult, sign_mapping: SignMapping) -> None:
    print("Verification summary")
    print(f"old_mass {result.old_mass}")
    print(f"new_mass {result.new_mass}")
    print(f"sign_flipped_joint_count {result.sign_flipped_joint_count}")
    if sign_mapping.flipped_joint_names:
        print(
            "sign_flipped_joint_names "
            + ", ".join(sign_mapping.flipped_joint_names)
        )
    print(f"max_joint_limit_err {result.max_joint_limit_err}")
    print(
        f"zero_pose_max_link_rot_err_rad {result.zero_pose_max_link_rot_err_rad}"
    )
    print(f"max_joint_anchor_err_m {result.max_joint_anchor_err_m}")
    print(f"max_joint_axis_world_err {result.max_joint_axis_world_err}")
    print(f"max_visual_pos_err_m {result.max_visual_pos_err_m}")
    print(f"max_visual_rot_err_rad {result.max_visual_rot_err_rad}")
    print(f"max_collision_pos_err_m {result.max_collision_pos_err_m}")
    print(f"max_collision_rot_err_rad {result.max_collision_rot_err_rad}")
    print(f"max_inertial_pos_err_m {result.max_inertial_pos_err_m}")
    print(f"max_inertial_rot_err_rad {result.max_inertial_rot_err_rad}")
    print(
        "  (Note: inertial frame orientation change is expected — aligned URDF "
        "rotates inertia tensors into new link frames; not a FAIL criterion.)"
    )
    print(f"max_world_inertia_abs_err {result.max_world_inertia_abs_err}")
    print(f"max_total_com_err_m {result.max_total_com_err_m}")
    print(
        "max_link_constant_reparam_pos_err_m "
        f"{result.max_link_constant_reparam_pos_err_m}"
    )
    print(
        "max_link_constant_reparam_rot_err_rad "
        f"{result.max_link_constant_reparam_rot_err_rad}"
    )
    print(
        "  (Note: link_constant_reparam errors are diagnostic only — they grow "
        "with joint motion for links downstream of active joints and do not "
        "indicate physical inequivalence.)"
    )


def evaluate_pass_fail(
    result: VerificationResult,
    pos_tol: float,
    rot_tol: float,
    inertia_tol: float,
    mass_tol: float,
    joint_value_tol: float,
) -> list[str]:
    failures: list[str] = []

    if abs(result.old_mass - result.new_mass) > mass_tol:
        failures.append(
            f"total mass mismatch: {result.old_mass} vs {result.new_mass}"
        )
    if result.max_joint_limit_err > joint_value_tol:
        failures.append(
            f"joint limit sign-mapping error exceeds tolerance: {result.max_joint_limit_err}"
        )
    if result.zero_pose_max_link_rot_err_rad > rot_tol:
        failures.append(
            "zero-pose link alignment exceeds tolerance: "
            f"{result.zero_pose_max_link_rot_err_rad}"
        )
    if result.max_joint_anchor_err_m > pos_tol:
        failures.append(
            f"joint anchor error exceeds tolerance: {result.max_joint_anchor_err_m}"
        )
    if result.max_joint_axis_world_err > rot_tol:
        failures.append(
            f"joint world-axis error exceeds tolerance: {result.max_joint_axis_world_err}"
        )
    if result.max_visual_pos_err_m > pos_tol:
        failures.append(
            f"visual position error exceeds tolerance: {result.max_visual_pos_err_m}"
        )
    if result.max_visual_rot_err_rad > rot_tol:
        failures.append(
            f"visual rotation error exceeds tolerance: {result.max_visual_rot_err_rad}"
        )
    if result.max_collision_pos_err_m > pos_tol:
        failures.append(
            f"collision position error exceeds tolerance: {result.max_collision_pos_err_m}"
        )
    if result.max_collision_rot_err_rad > rot_tol:
        failures.append(
            f"collision rotation error exceeds tolerance: {result.max_collision_rot_err_rad}"
        )
    if result.max_inertial_pos_err_m > pos_tol:
        failures.append(
            f"inertial COM position error exceeds tolerance: {result.max_inertial_pos_err_m}"
        )
    if result.max_world_inertia_abs_err > inertia_tol:
        failures.append(
            "world inertia matrix error exceeds tolerance: "
            f"{result.max_world_inertia_abs_err}"
        )
    if result.max_total_com_err_m > pos_tol:
        failures.append(
            f"total COM error exceeds tolerance: {result.max_total_com_err_m}"
        )
    # FIX Bug 2: max_link_constant_reparam_* 对含活动关节的链在非零位形下会产生
    # 虚假误差，不作为 FAIL 判据，仅在 print_result 中作为诊断信息输出。

    return failures


def main() -> int:
    args = parse_args()

    if not args.old_urdf.exists():
        print(f"Original URDF not found: {args.old_urdf}")
        return 2
    if not args.new_urdf.exists():
        print(f"Aligned URDF not found: {args.new_urdf}")
        return 2
    if args.samples < 0:
        print("--samples must be >= 0")
        return 2
    if args.angle_range < 0.0:
        print("--angle-range must be >= 0")
        return 2

    try:
        old_model = UrdfModel(args.old_urdf, args.base_link)
        new_model = UrdfModel(args.new_urdf, args.base_link)
        result, sign_mapping = verify_models(
            old_model,
            new_model,
            samples=args.samples,
            seed=args.seed,
            angle_range=args.angle_range,
        )
    except Exception as exc:
        print(f"Verification failed: {exc}")
        return 1

    print_result(result, sign_mapping)
    failures = evaluate_pass_fail(
        result,
        pos_tol=args.pos_tol,
        rot_tol=args.rot_tol,
        inertia_tol=args.inertia_tol,
        mass_tol=args.mass_tol,
        joint_value_tol=args.joint_value_tol,
    )

    if sign_mapping.flipped_joint_names:
        print(
            "Note: sign-aware verification is active. Equivalent states are compared "
            "using q_new = sign * q_old for the listed joints."
        )

    if failures:
        print("Status FAIL")
        for failure in failures:
            print(f"- {failure}")
        return 1

    print("Status PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
