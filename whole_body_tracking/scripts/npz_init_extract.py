"""Extract init_joint_pos dict from an NPZ motion file's first frame.

Usage:
  python scripts/npz_init_extract.py --npz assets/motions/fight_lm_pm01.npz
  python scripts/npz_init_extract.py --npz assets/motions/dance_pm01.npz --indent 4

The output is a Python dict literal ready to paste into pm01.py.
"""

import argparse
import numpy as np


PM01_JOINT_NAMES = (
    "J00_HIP_PITCH_L",    "J01_HIP_ROLL_L",    "J02_HIP_YAW_L",
    "J03_KNEE_PITCH_L",   "J04_ANKLE_PITCH_L", "J05_ANKLE_ROLL_L",
    "J06_HIP_PITCH_R",    "J07_HIP_ROLL_R",    "J08_HIP_YAW_R",
    "J09_KNEE_PITCH_R",   "J10_ANKLE_PITCH_R", "J11_ANKLE_ROLL_R",
    "J12_WAIST_YAW",
    "J13_SHOULDER_PITCH_L", "J14_SHOULDER_ROLL_L", "J15_SHOULDER_YAW_L",
    "J16_ELBOW_PITCH_L",    "J17_ELBOW_YAW_L",
    "J18_SHOULDER_PITCH_R", "J19_SHOULDER_ROLL_R", "J20_SHOULDER_YAW_R",
    "J21_ELBOW_PITCH_R",    "J22_ELBOW_YAW_R",
    "J23_HEAD_YAW",
)


def extract_init(npx_path: str, indent: int = 2) -> str:
    data = np.load(npx_path)
    jp0 = data["joint_pos"][0]
    pad = " " * indent
    lines = []
    for i, name in enumerate(PM01_JOINT_NAMES):
        lines.append(f'{pad}"{name}": {jp0[i]:.6f},')
    return "{\n" + "\n".join(lines) + "\n}"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Extract init_joint_pos from NPZ first frame.")
    parser.add_argument("--npz", type=str, required=True, help="Path to NPZ file.")
    parser.add_argument("--indent", type=int, default=4, help="Indentation spaces (default: 4).")
    args = parser.parse_args()
    print(extract_init(args.npz, args.indent))
