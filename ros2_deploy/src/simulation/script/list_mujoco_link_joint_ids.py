#!/usr/bin/env python3

from __future__ import annotations

import argparse
from pathlib import Path

import mujoco


def default_xml_path() -> Path:
    script_dir = Path(__file__).resolve().parent
    return script_dir.parent / "assets" / "resource" / "dex_l1.xml"


def load_model(xml_path: Path) -> mujoco.MjModel:
    if not xml_path.exists():
        raise FileNotFoundError(f"MuJoCo XML not found: {xml_path}")
    return mujoco.MjModel.from_xml_path(str(xml_path))


def print_body_ids(model: mujoco.MjModel) -> None:
    print("Link names and IDs:")
    for body_id in range(model.nbody):
        body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
        print(f"{body_id}\t{body_name or '<unnamed>'}")


def print_joint_ids(model: mujoco.MjModel) -> None:
    print("\nJoint names and IDs:")
    for joint_id in range(model.njnt):
        joint_name = mujoco.mj_id2name(
            model, mujoco.mjtObj.mjOBJ_JOINT, joint_id
        )
        print(f"{joint_id}\t{joint_name or '<unnamed>'}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Load a MuJoCo XML and print link(body) and joint names with IDs."
    )
    parser.add_argument(
        "--xml",
        type=Path,
        default=default_xml_path(),
        help="Path to the MuJoCo XML file. Defaults to src/simulation/assets/resource/dex_l1.xml",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    xml_path = args.xml.resolve()
    model = load_model(xml_path)

    print(f"Loaded MuJoCo model from: {xml_path}")
    print_body_ids(model)
    print_joint_ids(model)


if __name__ == "__main__":
    main()
