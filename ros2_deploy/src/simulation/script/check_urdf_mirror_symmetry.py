#!/usr/bin/env python3
"""Check whether left/right limb link and joint origins are mirror symmetric.

The script assumes the robot's left/right symmetry plane is the XZ plane, so a
mirrored origin should satisfy:

- position: (x, y, z)_right == (x, -y, z)_left
- orientation: R_right == M @ R_left @ M, where M = diag(1, -1, 1)

It inspects paired left/right joints and selected link origins in the URDF. By default, it checks direct <origin> entries and inertial origins, and skips visual/collision origins.
"""

from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path


MIRROR_Y = (
    (1.0, 0.0, 0.0),
    (0.0, -1.0, 0.0),
    (0.0, 0.0, 1.0),
)

LEFT_MARKERS = ("left", "LEFT", "_l_", "_L_")
RIGHT_MARKERS = ("right", "RIGHT", "_r_", "_R_")
RIGHT_TO_LEFT_REPLACEMENTS = (
    ("right", "left"),
    ("RIGHT", "LEFT"),
    ("_r_", "_l_"),
    ("_R_", "_L_"),
)


@dataclass(frozen=True)
class OriginPose:
    path: str
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]


@dataclass(frozen=True)
class PairFailure:
    element_type: str
    left_name: str
    right_name: str
    path: str
    left_xyz: tuple[float, float, float]
    right_xyz: tuple[float, float, float]
    left_rpy: tuple[float, float, float]
    right_rpy: tuple[float, float, float]
    pos_diff: tuple[float, float, float]
    pos_err: float
    rot_err: float


@dataclass(frozen=True)
class MissingOrigin:
    element_type: str
    left_name: str
    right_name: str
    path: str
    missing_side: str


def parse_args() -> argparse.Namespace:
    script_dir = Path(__file__).resolve().parent
    default_urdf = (
        script_dir / "../assets/resource/robot/dex_l1/urdf/dex_l1.urdf"
    ).resolve()

    parser = argparse.ArgumentParser(
        description=(
            "Check whether left/right arm and leg link/joint origins are "
            "mirror symmetric in a URDF."
        )
    )
    parser.add_argument(
        "urdf",
        nargs="?",
        type=Path,
        default=default_urdf,
        help=f"URDF path to inspect (default: {default_urdf})",
    )
    parser.add_argument(
        "--element",
        choices=("links", "joints", "both"),
        default="both",
        help="Which URDF elements to compare (default: both).",
    )
    parser.add_argument(
        "--pos-tol",
        type=float,
        default=1e-4,
        help="Maximum allowed mirrored XYZ component error in meters (default: 1e-4).",
    )
    parser.add_argument(
        "--rot-tol",
        type=float,
        default=1e-4,
        help="Maximum allowed mirrored rotation error in radians (default: 1e-4).",
    )
    parser.add_argument(
        "--include-visual-collision",
        action="store_true",
        help="Also check visual/origin and collision/origin on links.",
    )
    parser.add_argument(
        "--show-all",
        action="store_true",
        help="Print every checked origin pair, not only failures.",
    )
    return parser.parse_args()


def parse_xyz(text: str | None) -> tuple[float, float, float]:
    if not text:
        return (0.0, 0.0, 0.0)

    parts = text.split()
    if len(parts) != 3:
        raise ValueError(f"Expected 3 values, got {len(parts)}: {text!r}")
    return (float(parts[0]), float(parts[1]), float(parts[2]))


def parse_origin(origin: ET.Element) -> OriginPose:
    return OriginPose(
        path="origin",
        xyz=parse_xyz(origin.get("xyz")),
        rpy=parse_xyz(origin.get("rpy")),
    )


def classify_side(name: str) -> tuple[str, str | None]:
    canonical = name
    side = None

    for marker in RIGHT_MARKERS:
        if marker in name:
            side = "right"
            break

    if side == "right":
        for old, new in RIGHT_TO_LEFT_REPLACEMENTS:
            canonical = canonical.replace(old, new)
        return canonical, side

    for marker in LEFT_MARKERS:
        if marker in name:
            return canonical, "left"

    return canonical, None


def extract_named_elements(root: ET.Element, tag: str) -> dict[str, ET.Element]:
    result: dict[str, ET.Element] = {}
    for element in root.findall(tag):
        name = element.get("name")
        if name:
            result[name] = element
    return result


def pair_named_elements(
    named_elements: dict[str, ET.Element],
) -> list[tuple[str, str, str, ET.Element, ET.Element]]:
    grouped: dict[str, dict[str, tuple[str, ET.Element]]] = {}

    for name, element in named_elements.items():
        canonical, side = classify_side(name)
        if side is None:
            continue
        grouped.setdefault(canonical, {})[side] = (name, element)

    pairs: list[tuple[str, str, str, ET.Element, ET.Element]] = []
    for canonical_name in sorted(grouped):
        group = grouped[canonical_name]
        if "left" not in group or "right" not in group:
            continue
        left_name, left_element = group["left"]
        right_name, right_element = group["right"]
        pairs.append(
            (canonical_name, left_name, right_name, left_element, right_element)
        )

    return pairs


def extract_origin_map(
    element: ET.Element,
    include_visual_collision: bool,
) -> dict[str, OriginPose]:
    origin_map: dict[str, OriginPose] = {}
    child_counts: dict[str, int] = defaultdict(int)

    for child in list(element):
        child_counts[child.tag] += 1
        child_index = child_counts[child.tag]

        if child.tag == "origin":
            origin_map["origin"] = parse_origin(child)
            continue

        if child.tag in {"visual", "collision"} and not include_visual_collision:
            continue

        if child.tag not in {"inertial", "visual", "collision"}:
            continue

        origin = child.find("origin")
        if origin is None:
            continue

        pose = parse_origin(origin)
        path = f"{child.tag}[{child_index}]/origin"
        origin_map[path] = OriginPose(path=path, xyz=pose.xyz, rpy=pose.rpy)

    return origin_map


def rpy_to_matrix(rpy: tuple[float, float, float]) -> tuple[tuple[float, ...], ...]:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def transpose(matrix: tuple[tuple[float, ...], ...]) -> tuple[tuple[float, ...], ...]:
    return tuple(tuple(matrix[row][col] for row in range(3)) for col in range(3))


def matmul(
    left: tuple[tuple[float, ...], ...], right: tuple[tuple[float, ...], ...]
) -> tuple[tuple[float, ...], ...]:
    return tuple(
        tuple(sum(left[row][k] * right[k][col] for k in range(3)) for col in range(3))
        for row in range(3)
    )


def mirror_rotation(
    rotation: tuple[tuple[float, ...], ...]
) -> tuple[tuple[float, ...], ...]:
    return matmul(matmul(MIRROR_Y, rotation), MIRROR_Y)


def rotation_angle(
    expected: tuple[tuple[float, ...], ...], actual: tuple[tuple[float, ...], ...]
) -> float:
    delta = matmul(transpose(expected), actual)
    trace = delta[0][0] + delta[1][1] + delta[2][2]
    cos_angle = max(-1.0, min(1.0, 0.5 * (trace - 1.0)))
    return math.acos(cos_angle)


def compare_pose(
    left_pose: OriginPose,
    right_pose: OriginPose,
) -> tuple[tuple[float, float, float], float, float]:
    pos_diff = (
        left_pose.xyz[0] - right_pose.xyz[0],
        left_pose.xyz[1] + right_pose.xyz[1],
        left_pose.xyz[2] - right_pose.xyz[2],
    )
    pos_err = max(abs(value) for value in pos_diff)

    left_rot = rpy_to_matrix(left_pose.rpy)
    right_rot = rpy_to_matrix(right_pose.rpy)
    expected_right_rot = mirror_rotation(left_rot)
    rot_err = rotation_angle(expected_right_rot, right_rot)
    return pos_diff, pos_err, rot_err


def format_triplet(values: tuple[float, float, float]) -> str:
    return "(" + ", ".join(f"{value:.12g}" for value in values) + ")"


def run_checks(
    element_type: str,
    elements: dict[str, ET.Element],
    pos_tol: float,
    rot_tol: float,
    show_all: bool,
    include_visual_collision: bool,
) -> tuple[int, int, list[PairFailure], list[MissingOrigin]]:
    checked_origin_count = 0
    passing_origin_count = 0
    failures: list[PairFailure] = []
    missing: list[MissingOrigin] = []

    for _, left_name, right_name, left_element, right_element in pair_named_elements(
        elements
    ):
        left_origins = extract_origin_map(left_element, include_visual_collision)
        right_origins = extract_origin_map(right_element, include_visual_collision)
        all_paths = sorted(set(left_origins) | set(right_origins))

        for path in all_paths:
            left_pose = left_origins.get(path)
            right_pose = right_origins.get(path)
            if left_pose is None or right_pose is None:
                missing.append(
                    MissingOrigin(
                        element_type=element_type,
                        left_name=left_name,
                        right_name=right_name,
                        path=path,
                        missing_side="left" if left_pose is None else "right",
                    )
                )
                continue

            checked_origin_count += 1
            pos_diff, pos_err, rot_err = compare_pose(left_pose, right_pose)
            passed = pos_err <= pos_tol and rot_err <= rot_tol
            if passed:
                passing_origin_count += 1
                if show_all:
                    print(
                        f"PASS {element_type:5s} {left_name} <-> {right_name} {path} "
                        f"pos_err={pos_err:.6g} rot_err={rot_err:.6g}"
                    )
                continue

            failures.append(
                PairFailure(
                    element_type=element_type,
                    left_name=left_name,
                    right_name=right_name,
                    path=path,
                    left_xyz=left_pose.xyz,
                    right_xyz=right_pose.xyz,
                    left_rpy=left_pose.rpy,
                    right_rpy=right_pose.rpy,
                    pos_diff=pos_diff,
                    pos_err=pos_err,
                    rot_err=rot_err,
                )
            )

    return checked_origin_count, passing_origin_count, failures, missing


def main() -> int:
    args = parse_args()

    root = ET.parse(args.urdf).getroot()
    link_elements = extract_named_elements(root, "link")
    joint_elements = extract_named_elements(root, "joint")

    total_checked = 0
    total_passing = 0
    total_failures: list[PairFailure] = []
    total_missing: list[MissingOrigin] = []

    requested_elements: list[tuple[str, dict[str, ET.Element]]] = []
    if args.element in ("links", "both"):
        requested_elements.append(("link", link_elements))
    if args.element in ("joints", "both"):
        requested_elements.append(("joint", joint_elements))

    for element_type, elements in requested_elements:
        checked, passing, failures, missing = run_checks(
            element_type=element_type,
            elements=elements,
            pos_tol=args.pos_tol,
            rot_tol=args.rot_tol,
            show_all=args.show_all,
            include_visual_collision=args.include_visual_collision,
        )
        total_checked += checked
        total_passing += passing
        total_failures.extend(failures)
        total_missing.extend(missing)

    print(f"URDF: {args.urdf}")
    print(f"Checked origin pairs: {total_checked}")
    print(f"Passing origin pairs: {total_passing}")
    print(f"Failed origin pairs: {len(total_failures)}")
    print(f"Missing origin pairs: {len(total_missing)}")
    print(f"Tolerances: pos={args.pos_tol} m, rot={args.rot_tol} rad")

    if total_missing:
        print("\nMissing origin entries:")
        for item in total_missing:
            print(
                f"- {item.element_type} {item.left_name} <-> {item.right_name} "
                f"{item.path}: missing on {item.missing_side}"
            )

    if total_failures:
        print("\nMirror-symmetry failures:")
        for failure in total_failures:
            print(
                f"- {failure.element_type} {failure.left_name} <-> "
                f"{failure.right_name} {failure.path}"
            )
            print(f"  left xyz:  {format_triplet(failure.left_xyz)}")
            print(f"  right xyz: {format_triplet(failure.right_xyz)}")
            print(f"  left rpy:  {format_triplet(failure.left_rpy)}")
            print(f"  right rpy: {format_triplet(failure.right_rpy)}")
            print(
                f"  mirrored xyz diff (lx-rx, ly+ry, lz-rz): "
                f"{format_triplet(failure.pos_diff)}"
            )
            print(
                f"  pos_err={failure.pos_err:.6g}, rot_err={failure.rot_err:.6g}"
            )

    if total_failures or total_missing:
        return 1

    print("\nAll checked left/right origins are mirror symmetric.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
