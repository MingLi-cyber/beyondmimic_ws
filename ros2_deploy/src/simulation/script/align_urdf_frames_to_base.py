#!/usr/bin/env python3
"""Align URDF link and joint frames to the base frame at zero pose.

This script rewrites a tree-structured URDF so that every reachable link frame
has the same orientation as the selected base link when all joint positions are
zero. To preserve the robot's geometry and dynamics, it also updates:

- joint origin poses
- joint axes
- visual and collision origins
- inertial origins
- inertia tensors

By default, the script also prefers positive principal joint-axis directions for
single-DoF joints. When a joint axis is flipped for this canonicalization, the
joint coordinate convention is flipped as well, so lower/upper limits and other
sign-dependent joint metadata are updated accordingly.

The physical robot remains the same; only the local coordinate expressions are
changed.
"""

from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np


EPS = 1e-12
AXIS_JOINT_TYPES = {"revolute", "continuous", "prismatic", "planar"}
SIGN_CANONICAL_JOINT_TYPES = {"revolute", "continuous", "prismatic"}


@dataclass(frozen=True)
class JointInfo:
    element: ET.Element
    name: str
    joint_type: str
    parent: str
    child: str


@dataclass(frozen=True)
class OutputSnapConfig:
    axis_zero_threshold: float
    axis_unit_threshold: float
    inertia_zero_threshold: float
    inertia_unit_threshold: float
    origin_xyz_zero_threshold: float
    angle_canonical_threshold: float
    zero_small_inertia_diagonal: bool


def parse_args() -> argparse.Namespace:
    script_dir = Path(__file__).resolve().parent
    default_input = (
        script_dir
        / "../assets/resource/robot/dex_l1/urdf/dex_l1_name_converted.urdf"
    ).resolve()
    default_output = (
        script_dir / "../assets/resource/robot/dex_l1/urdf/dex_l1.urdf"
    ).resolve()

    parser = argparse.ArgumentParser(
        description=(
            "Rewrite a URDF so all link/joint frames are aligned with the "
            "base frame at zero pose."
        )
    )
    parser.add_argument(
        "input_urdf",
        nargs="?",
        type=Path,
        default=default_input,
        help=f"Input URDF path (default: {default_input})",
    )
    parser.add_argument(
        "output_urdf",
        nargs="?",
        type=Path,
        default=default_output,
        help=f"Output URDF path (default: {default_output})",
    )
    parser.add_argument(
        "--base-link",
        default="base_link",
        help="Reference base link name (default: base_link).",
    )
    parser.add_argument(
        "--preserve-inertial-frame",
        action="store_true",
        help=(
            "Keep each inertial frame's physical orientation by updating "
            "<inertial><origin rpy>. By default, inertial frames are aligned "
            "with the new link frames and the numeric inertia tensors are "
            "rotated accordingly."
        ),
    )
    parser.add_argument(
        "--keep-axis-sign",
        action="store_true",
        help=(
            "Do not canonicalize single-DoF joint axes to prefer a positive "
            "principal direction."
        ),
    )
    parser.add_argument(
        "--axis-zero-threshold",
        type=float,
        default=1e-5,
        help=(
            "Snap axis components with absolute value <= threshold to 0 when "
            "writing the output URDF (default: 1e-5)."
        ),
    )
    parser.add_argument(
        "--axis-unit-threshold",
        type=float,
        default=1e-5,
        help=(
            "Snap axis components within threshold of +/-1 to exact +/-1 when "
            "writing the output URDF (default: 1e-5)."
        ),
    )
    parser.add_argument(
        "--inertia-zero-threshold",
        type=float,
        default=1e-5,
        help=(
            "Snap inertia elements with absolute value <= threshold to 0 when "
            "writing the output URDF (default: 1e-5). By default this only "
            "applies to off-diagonal elements."
        ),
    )
    parser.add_argument(
        "--inertia-unit-threshold",
        type=float,
        default=1e-5,
        help=(
            "Snap inertia elements within threshold of +/-1 to exact +/-1 when "
            "writing the output URDF (default: 1e-5)."
        ),
    )
    parser.add_argument(
        "--origin-xyz-zero-threshold",
        type=float,
        default=1e-5,
        help=(
            "Snap origin XYZ components with absolute value <= threshold to 0 "
            "when writing the output URDF (default: 1e-5)."
        ),
    )
    parser.add_argument(
        "--angle-canonical-threshold",
        type=float,
        default=1e-5,
        help=(
            "Snap origin RPY angles near 0, +/-pi/2, and +/-pi to those exact "
            "canonical values when writing the output URDF (default: 1e-5)."
        ),
    )
    parser.add_argument(
        "--zero-small-inertia-diagonal",
        action="store_true",
        help=(
            "Also snap small diagonal inertia terms to 0. Disabled by default "
            "to avoid creating singular inertia matrices."
        ),
    )
    return parser.parse_args()


def parse_xyz(text: str | None) -> np.ndarray:
    if not text:
        return np.zeros(3, dtype=float)

    parts = text.split()
    if len(parts) != 3:
        raise ValueError(f"Expected 3 values, got {len(parts)}: {text!r}")
    return np.array([float(part) for part in parts], dtype=float)


def parse_rpy(text: str | None) -> np.ndarray:
    if not text:
        return np.zeros(3, dtype=float)
    return parse_xyz(text)


def format_scalar(value: float) -> str:
    value = 0.0 if abs(value) < EPS else float(value)
    return f"{value:.12g}"


def format_vector(values: np.ndarray) -> str:
    return " ".join(format_scalar(float(value)) for value in values)


def normalize_rotation_matrix(rotation: np.ndarray) -> np.ndarray:
    u, _, vt = np.linalg.svd(rotation)
    result = u @ vt
    if np.linalg.det(result) < 0:
        u[:, -1] *= -1.0
        result = u @ vt
    return result


def rpy_to_matrix(rpy: np.ndarray) -> np.ndarray:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    rotation = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )
    return normalize_rotation_matrix(rotation)


def matrix_to_rpy(rotation: np.ndarray) -> np.ndarray:
    rotation = normalize_rotation_matrix(rotation)

    pitch = math.asin(max(-1.0, min(1.0, -rotation[2, 0])))
    cos_pitch = math.cos(pitch)

    if abs(cos_pitch) > 1e-9:
        roll = math.atan2(rotation[2, 1], rotation[2, 2])
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = math.atan2(-rotation[1, 2], rotation[1, 1])
        yaw = 0.0

    return np.array([roll, pitch, yaw], dtype=float)


def get_origin_pose(element: ET.Element) -> tuple[np.ndarray, np.ndarray]:
    origin = element.find("origin")
    if origin is None:
        return np.zeros(3, dtype=float), np.eye(3, dtype=float)

    translation = parse_xyz(origin.get("xyz"))
    rotation = rpy_to_matrix(parse_rpy(origin.get("rpy")))
    return translation, rotation


def ensure_origin(element: ET.Element) -> ET.Element:
    origin = element.find("origin")
    if origin is None:
        origin = ET.SubElement(element, "origin")
    return origin


def wrap_to_pi(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    if abs(wrapped + math.pi) < EPS:
        return math.pi
    return wrapped


def snap_angle_to_canonical(angle: float, threshold: float) -> float:
    wrapped = wrap_to_pi(float(angle))
    canonical_values = (-math.pi, -0.5 * math.pi, 0.0, 0.5 * math.pi, math.pi)
    effective_threshold = max(threshold, 2.0 * threshold)
    for candidate in canonical_values:
        if abs(wrap_to_pi(wrapped - candidate)) <= effective_threshold:
            return candidate
    return wrapped


def snap_xyz_for_output(
    xyz: np.ndarray, config: OutputSnapConfig
) -> np.ndarray:
    effective_threshold = max(
        config.origin_xyz_zero_threshold,
        2.0 * config.origin_xyz_zero_threshold,
    )
    return np.array(
        [
            0.0 if abs(float(value)) <= effective_threshold else float(value)
            for value in xyz
        ],
        dtype=float,
    )


def snap_rpy_for_output(
    rpy: np.ndarray, config: OutputSnapConfig
) -> np.ndarray:
    return np.array(
        [
            snap_angle_to_canonical(
                float(value), config.angle_canonical_threshold
            )
            for value in rpy
        ],
        dtype=float,
    )


def set_origin_pose(
    element: ET.Element,
    translation: np.ndarray,
    rotation: np.ndarray,
    snap_config: OutputSnapConfig,
) -> None:
    origin = ensure_origin(element)
    origin.set(
        "xyz", format_vector(snap_xyz_for_output(translation, snap_config))
    )
    origin.set(
        "rpy",
        format_vector(
            snap_rpy_for_output(matrix_to_rpy(rotation), snap_config)
        ),
    )


def parse_inertia_matrix(inertia_element: ET.Element) -> np.ndarray:
    def value(name: str) -> float:
        raw = inertia_element.get(name)
        if raw is None:
            raise ValueError(f"Missing inertia attribute: {name}")
        return float(raw)

    matrix = np.array(
        [
            [value("ixx"), value("ixy"), value("ixz")],
            [value("ixy"), value("iyy"), value("iyz")],
            [value("ixz"), value("iyz"), value("izz")],
        ],
        dtype=float,
    )
    return 0.5 * (matrix + matrix.T)


def normalize_vector(vector: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if norm < EPS:
        raise ValueError("Encountered a zero-length joint axis.")
    return vector / norm


def principal_axis_sign(axis: np.ndarray) -> float:
    index = int(np.argmax(np.abs(axis)))
    component = float(axis[index])
    return 1.0 if component >= 0.0 else -1.0


def snap_scalar_to_targets(
    value: float,
    zero_threshold: float,
    unit_threshold: float,
    *,
    allow_zero: bool = True,
) -> float:
    snapped = float(value)
    if allow_zero and abs(snapped) <= zero_threshold:
        return 0.0
    if abs(snapped - 1.0) <= unit_threshold:
        return 1.0
    if abs(snapped + 1.0) <= unit_threshold:
        return -1.0
    return snapped


def snap_axis_for_output(
    axis: np.ndarray, config: OutputSnapConfig
) -> np.ndarray:
    normalized = normalize_vector(axis)
    basis_index = int(np.argmax(np.abs(normalized)))
    basis_value = float(normalized[basis_index])
    off_axis_norm = float(np.linalg.norm(np.delete(normalized, basis_index)))
    basis_projection_threshold = max(
        config.axis_unit_threshold,
        2.0 * config.axis_zero_threshold,
    )
    if (
        abs(abs(basis_value) - 1.0) <= basis_projection_threshold
        and off_axis_norm <= basis_projection_threshold
    ):
        result = np.zeros(3, dtype=float)
        result[basis_index] = 1.0 if basis_value >= 0.0 else -1.0
        return result

    snapped = np.array(
        [
            snap_scalar_to_targets(
                float(value),
                config.axis_zero_threshold,
                config.axis_unit_threshold,
                allow_zero=True,
            )
            for value in normalized
        ],
        dtype=float,
    )

    basis_index = int(np.argmax(np.abs(snapped)))
    basis_value = float(snapped[basis_index])
    off_axis = np.delete(snapped, basis_index)
    if abs(abs(basis_value) - 1.0) <= config.axis_unit_threshold and np.all(
        np.abs(off_axis) <= config.axis_zero_threshold
    ):
        result = np.zeros(3, dtype=float)
        result[basis_index] = 1.0 if basis_value >= 0.0 else -1.0
        return result

    norm = float(np.linalg.norm(snapped))
    if norm < EPS:
        return normalized
    return snapped / norm


def snap_inertia_matrix_for_output(
    matrix: np.ndarray,
    config: OutputSnapConfig,
) -> np.ndarray:
    snapped = np.array(matrix, dtype=float, copy=True)
    for row in range(3):
        for col in range(3):
            allow_zero = config.zero_small_inertia_diagonal or row != col
            snapped[row, col] = snap_scalar_to_targets(
                float(snapped[row, col]),
                config.inertia_zero_threshold,
                config.inertia_unit_threshold,
                allow_zero=allow_zero,
            )
    return 0.5 * (snapped + snapped.T)


def set_inertia_matrix(
    inertia_element: ET.Element,
    matrix: np.ndarray,
    config: OutputSnapConfig,
) -> None:
    matrix = snap_inertia_matrix_for_output(0.5 * (matrix + matrix.T), config)
    inertia_element.set("ixx", format_scalar(matrix[0, 0]))
    inertia_element.set("ixy", format_scalar(matrix[0, 1]))
    inertia_element.set("ixz", format_scalar(matrix[0, 2]))
    inertia_element.set("iyy", format_scalar(matrix[1, 1]))
    inertia_element.set("iyz", format_scalar(matrix[1, 2]))
    inertia_element.set("izz", format_scalar(matrix[2, 2]))


def collect_links(root: ET.Element) -> dict[str, ET.Element]:
    links: dict[str, ET.Element] = {}
    for link in root.findall("link"):
        name = link.get("name")
        if not name:
            raise ValueError("Found a <link> without a name.")
        if name in links:
            raise ValueError(f"Duplicate link name: {name}")
        links[name] = link
    return links


def collect_joints(root: ET.Element) -> list[JointInfo]:
    joints: list[JointInfo] = []
    for joint in root.findall("joint"):
        name = joint.get("name", "<unnamed_joint>")
        joint_type = joint.get("type", "")
        parent_element = joint.find("parent")
        child_element = joint.find("child")
        if parent_element is None or child_element is None:
            raise ValueError(f"Joint {name} is missing parent/child tags.")

        parent = parent_element.get("link")
        child = child_element.get("link")
        if not parent or not child:
            raise ValueError(
                f"Joint {name} is missing parent/child link names."
            )

        joints.append(
            JointInfo(
                element=joint,
                name=name,
                joint_type=joint_type,
                parent=parent,
                child=child,
            )
        )
    return joints


def build_children_map(
    joints: list[JointInfo],
    links: dict[str, ET.Element],
) -> dict[str, list[JointInfo]]:
    children: dict[str, list[JointInfo]] = {name: [] for name in links}
    seen_child: dict[str, str] = {}

    for joint in joints:
        if joint.parent not in links:
            raise ValueError(
                f"Joint {joint.name} references missing parent link {joint.parent}."
            )
        if joint.child not in links:
            raise ValueError(
                f"Joint {joint.name} references missing child link {joint.child}."
            )
        if joint.child in seen_child:
            previous = seen_child[joint.child]
            raise ValueError(
                f"Link {joint.child} has multiple parents: {previous}, {joint.name}"
            )
        seen_child[joint.child] = joint.name
        children[joint.parent].append(joint)

    return children


def compute_absolute_rotations(
    base_link: str,
    children_map: dict[str, list[JointInfo]],
) -> dict[str, np.ndarray]:
    absolute_rotations: dict[str, np.ndarray] = {
        base_link: np.eye(3, dtype=float)
    }
    stack = [base_link]

    while stack:
        parent = stack.pop()
        parent_rotation = absolute_rotations[parent]

        for joint in children_map.get(parent, []):
            _, joint_rotation = get_origin_pose(joint.element)
            child_rotation = normalize_rotation_matrix(
                parent_rotation @ joint_rotation
            )
            if joint.child in absolute_rotations:
                raise ValueError(f"Detected a cycle at link {joint.child}.")
            absolute_rotations[joint.child] = child_rotation
            stack.append(joint.child)

    return absolute_rotations


def flip_joint_coordinate_sign(joint_element: ET.Element) -> None:
    limit = joint_element.find("limit")
    if limit is not None:
        lower = limit.get("lower")
        upper = limit.get("upper")
        if lower is not None and upper is not None:
            lower_value = float(lower)
            upper_value = float(upper)
            limit.set("lower", format_scalar(-upper_value))
            limit.set("upper", format_scalar(-lower_value))
        else:
            if lower is not None:
                limit.set("lower", format_scalar(-float(lower)))
            if upper is not None:
                limit.set("upper", format_scalar(-float(upper)))

    safety = joint_element.find("safety_controller")
    if safety is not None:
        soft_lower = safety.get("soft_lower_limit")
        soft_upper = safety.get("soft_upper_limit")
        if soft_lower is not None and soft_upper is not None:
            soft_lower_value = float(soft_lower)
            soft_upper_value = float(soft_upper)
            safety.set("soft_lower_limit", format_scalar(-soft_upper_value))
            safety.set("soft_upper_limit", format_scalar(-soft_lower_value))
        else:
            if soft_lower is not None:
                safety.set(
                    "soft_lower_limit", format_scalar(-float(soft_lower))
                )
            if soft_upper is not None:
                safety.set(
                    "soft_upper_limit", format_scalar(-float(soft_upper))
                )

    mimic = joint_element.find("mimic")
    if mimic is not None:
        multiplier = mimic.get("multiplier")
        if multiplier is not None:
            mimic.set("multiplier", format_scalar(-float(multiplier)))
        # FIX Bug 2: 原代码对 offset 也取了负值，但 mimic 语义为
        # q_mimic = multiplier * q_source + offset，当 q_source 符号翻转时
        # 只有 multiplier 需要取反，offset 是常数偏置，保持不变。


def update_joint_frames(
    joints: list[JointInfo],
    absolute_rotations: dict[str, np.ndarray],
    prefer_positive_axis: bool,
    snap_config: OutputSnapConfig,
) -> tuple[int, int]:
    transformed = 0
    sign_flipped = 0

    for joint in joints:
        if (
            joint.parent not in absolute_rotations
            or joint.child not in absolute_rotations
        ):
            continue

        parent_abs = absolute_rotations[joint.parent]
        child_abs = absolute_rotations[joint.child]
        translation_old, rotation_old = get_origin_pose(joint.element)

        translation_new = parent_abs @ translation_old
        rotation_new = normalize_rotation_matrix(
            parent_abs @ rotation_old @ child_abs.T
        )
        set_origin_pose(
            joint.element, translation_new, rotation_new, snap_config
        )

        if joint.joint_type in AXIS_JOINT_TYPES:
            axis_element = joint.element.find("axis")
            # FIX 潜在风险: 当 <axis> 存在但缺少 xyz 属性时，原代码
            # parse_xyz(None) 返回零向量，normalize_vector 会抛出异常。
            # 此处显式 fallback 到 URDF 默认轴 "1 0 0"。
            if axis_element is not None:
                xyz_text = axis_element.get("xyz")
                axis_old = (
                    parse_xyz(xyz_text)
                    if xyz_text
                    else np.array([1.0, 0.0, 0.0], dtype=float)
                )
            else:
                axis_old = np.array([1.0, 0.0, 0.0], dtype=float)
                axis_element = ET.SubElement(joint.element, "axis")
            axis_new = normalize_vector(child_abs @ axis_old)

            if (
                prefer_positive_axis
                and joint.joint_type in SIGN_CANONICAL_JOINT_TYPES
                and principal_axis_sign(axis_new) < 0.0
            ):
                axis_new = -axis_new
                flip_joint_coordinate_sign(joint.element)
                sign_flipped += 1

            axis_element.set(
                "xyz",
                format_vector(snap_axis_for_output(axis_new, snap_config)),
            )

        transformed += 1

    return transformed, sign_flipped


def update_link_contents(
    links: dict[str, ET.Element],
    absolute_rotations: dict[str, np.ndarray],
    preserve_inertial_frame: bool,
    snap_config: OutputSnapConfig,
) -> tuple[int, int]:
    transformed_origins = 0
    transformed_inertias = 0

    for link_name, link_element in links.items():
        if link_name not in absolute_rotations:
            continue

        link_abs = absolute_rotations[link_name]

        for tag in ("visual", "collision"):
            for item in link_element.findall(tag):
                translation_old, rotation_old = get_origin_pose(item)
                translation_new = link_abs @ translation_old
                rotation_new = normalize_rotation_matrix(
                    link_abs @ rotation_old
                )
                set_origin_pose(
                    item, translation_new, rotation_new, snap_config
                )
                transformed_origins += 1

        inertial = link_element.find("inertial")
        if inertial is None:
            continue

        translation_old, rotation_old = get_origin_pose(inertial)
        translation_new = link_abs @ translation_old
        inertia_element = inertial.find("inertia")

        if preserve_inertial_frame:
            rotation_new = normalize_rotation_matrix(link_abs @ rotation_old)
            set_origin_pose(
                inertial, translation_new, rotation_new, snap_config
            )
        else:
            rotation_new = np.eye(3, dtype=float)
            set_origin_pose(
                inertial, translation_new, rotation_new, snap_config
            )
            if inertia_element is not None:
                inertia_old = parse_inertia_matrix(inertia_element)
                inertia_in_link_old = (
                    rotation_old @ inertia_old @ rotation_old.T
                )
                inertia_new = link_abs @ inertia_in_link_old @ link_abs.T
                set_inertia_matrix(inertia_element, inertia_new, snap_config)
                transformed_inertias += 1

        transformed_origins += 1

    return transformed_origins, transformed_inertias


def main() -> int:
    args = parse_args()

    if not args.input_urdf.exists():
        print(f"Input URDF not found: {args.input_urdf}")
        return 2

    snap_config = OutputSnapConfig(
        axis_zero_threshold=args.axis_zero_threshold,
        axis_unit_threshold=args.axis_unit_threshold,
        inertia_zero_threshold=args.inertia_zero_threshold,
        inertia_unit_threshold=args.inertia_unit_threshold,
        origin_xyz_zero_threshold=args.origin_xyz_zero_threshold,
        angle_canonical_threshold=args.angle_canonical_threshold,
        zero_small_inertia_diagonal=args.zero_small_inertia_diagonal,
    )

    try:
        tree = ET.parse(args.input_urdf)
        root = tree.getroot()
        links = collect_links(root)
        joints = collect_joints(root)
        if args.base_link not in links:
            raise ValueError(f"Base link not found: {args.base_link}")

        children_map = build_children_map(joints, links)
        absolute_rotations = compute_absolute_rotations(
            args.base_link, children_map
        )
        transformed_joints, sign_flipped_joints = update_joint_frames(
            joints,
            absolute_rotations,
            prefer_positive_axis=not args.keep_axis_sign,
            snap_config=snap_config,
        )
        transformed_origins, transformed_inertias = update_link_contents(
            links,
            absolute_rotations,
            args.preserve_inertial_frame,
            snap_config=snap_config,
        )
    except Exception as exc:
        print(f"Failed to transform URDF: {exc}")
        return 1

    unreachable_links = sorted(set(links) - set(absolute_rotations))
    if unreachable_links:
        print(
            "Warning: these links are unreachable from the selected base link and "
            f"were left unchanged: {', '.join(unreachable_links)}"
        )

    args.output_urdf.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ", level=0)
    tree.write(args.output_urdf, encoding="utf-8", xml_declaration=True)

    print(f"Base link: {args.base_link}")
    print(f"Input:  {args.input_urdf}")
    print(f"Output: {args.output_urdf}")
    print(f"Transformed joints: {transformed_joints}")
    print(f"Sign-flipped joints: {sign_flipped_joints}")
    print(f"Transformed origins: {transformed_origins}")
    print(f"Axis zero threshold: {args.axis_zero_threshold}")
    print(f"Axis unit threshold: {args.axis_unit_threshold}")
    print(f"Inertia zero threshold: {args.inertia_zero_threshold}")
    print(f"Inertia unit threshold: {args.inertia_unit_threshold}")
    print(f"Origin XYZ zero threshold: {args.origin_xyz_zero_threshold}")
    print(f"Angle canonical threshold: {args.angle_canonical_threshold}")
    print(
        "Zero small inertia diagonal: "
        f"{'enabled' if args.zero_small_inertia_diagonal else 'disabled'}"
    )
    if args.preserve_inertial_frame:
        print("Transformed inertias: 0 (preserved inertial frame orientations)")
    else:
        print(f"Transformed inertias: {transformed_inertias}")
    if sign_flipped_joints > 0:
        print(
            "Note: some single-DoF joints had their coordinate sign canonicalized "
            "to prefer a positive principal axis direction."
        )
    if not args.zero_small_inertia_diagonal:
        print(
            "Note: small diagonal inertia terms are preserved by default to avoid "
            "creating singular inertia matrices."
        )

    return 0


if __name__ == "__main__":
    sys.exit(main())
