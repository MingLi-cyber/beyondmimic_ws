"""Clamp PM01 CSV joint values to robot limits before generating NPZ.

CSV format: root_pos(3), root_rot(4=xyzw), dof_pos(24 in PM01_JOINT_NAMES order)
Joint limits from GMR/assets/engineai_pm01/xml/serial_links.xml.

Usage:
  python scripts/clamp_csv.py --input_file path/to/motion.csv --output_file path/to/clamped.csv
  python scripts/clamp_csv.py --input_file path/to/motion.csv  # overwrites input
"""

import argparse
import numpy as np

PM01_JOINT_LIMITS = [
    (-3.141, 2.443),     # J00_HIP_PITCH_L
    (-0.436, 2.094),     # J01_HIP_ROLL_L
    (-1.57, 4.014),      # J02_HIP_YAW_L
    (-0.3491, 2.3911),   # J03_KNEE_PITCH_L
    (-0.6807, 0.7243),   # J04_ANKLE_PITCH_L
    (-0.2618, 0.2618),   # J05_ANKLE_ROLL_L
    (-3.141, 2.443),     # J06_HIP_PITCH_R
    (-2.094, 0.436),     # J07_HIP_ROLL_R
    (-4.014, 1.57),      # J08_HIP_YAW_R
    (-0.3491, 2.3911),   # J09_KNEE_PITCH_R
    (-0.6807, 0.7243),   # J10_ANKLE_PITCH_R
    (-0.2618, 0.2618),   # J11_ANKLE_ROLL_R
    (-4.014, 1.57),      # J12_WAIST_YAW
    (-2.9671, 2.7925),   # J13_SHOULDER_PITCH_L
    (-0.6108, 2.3562),   # J14_SHOULDER_ROLL_L
    (-2.618, 2.618),     # J15_SHOULDER_YAW_L
    (-2.1948, 0.7374),   # J16_ELBOW_PITCH_L
    (-2.618, 2.618),     # J17_ELBOW_YAW_L
    (-2.9671, 2.7925),   # J18_SHOULDER_PITCH_R
    (-2.3562, 0.6108),   # J19_SHOULDER_ROLL_R
    (-2.618, 2.618),     # J20_SHOULDER_YAW_R
    (-2.1948, 0.7374),   # J21_ELBOW_PITCH_R
    (-2.618, 2.618),     # J22_ELBOW_YAW_R
    (-0.6109, 0.6109),   # J23_HEAD_YAW
]

JOINT_NAMES = [
    "J00_HIP_PITCH_L", "J01_HIP_ROLL_L", "J02_HIP_YAW_L", "J03_KNEE_PITCH_L",
    "J04_ANKLE_PITCH_L", "J05_ANKLE_ROLL_L", "J06_HIP_PITCH_R", "J07_HIP_ROLL_R",
    "J08_HIP_YAW_R", "J09_KNEE_PITCH_R", "J10_ANKLE_PITCH_R", "J11_ANKLE_ROLL_R",
    "J12_WAIST_YAW", "J13_SHOULDER_PITCH_L", "J14_SHOULDER_ROLL_L", "J15_SHOULDER_YAW_L",
    "J16_ELBOW_PITCH_L", "J17_ELBOW_YAW_L", "J18_SHOULDER_PITCH_R", "J19_SHOULDER_ROLL_R",
    "J20_SHOULDER_YAW_R", "J21_ELBOW_PITCH_R", "J22_ELBOW_YAW_R", "J23_HEAD_YAW",
]


def clamp_csv(input_file: str, output_file: str | None = None):
    if output_file is None:
        output_file = input_file

    motion = np.loadtxt(input_file, delimiter=",")
    if motion.ndim == 1:
        motion = motion.reshape(1, -1)

    dof_start = 7  # root_pos(3) + root_rot(4)
    dof_pos = motion[:, dof_start:]
    if dof_pos.shape[1] != 24:
        raise ValueError(
            f"Expected 24 DOF columns after root pose, got {dof_pos.shape[1]}. "
            "Is this a PM01 CSV?"
        )

    n_violations = 0
    n_total = dof_pos.shape[0] * dof_pos.shape[1]
    for j in range(24):
        lo, hi = PM01_JOINT_LIMITS[j]
        below = dof_pos[:, j] < lo
        above = dof_pos[:, j] > hi
        if below.any() or above.any():
            n = below.sum() + above.sum()
            n_violations += n
            print(f"{JOINT_NAMES[j]}: [{lo:.4f}, {hi:.4f}]  "
                  f"{n} violations (below={below.sum()}, above={above.sum()})")
            dof_pos[:, j] = np.clip(dof_pos[:, j], lo, hi)

    motion[:, dof_start:] = dof_pos
    np.savetxt(output_file, motion, delimiter=",")
    pct = n_violations / n_total * 100
    print(f"\nTotal: {n_violations}/{n_total} values clamped ({pct:.2f}%)")
    print(f"Saved to {output_file}")
    print("\nNext: re-run csv_to_npz.py with the clamped CSV.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Clamp PM01 CSV joint values to robot joint limits."
    )
    parser.add_argument("--input_file", type=str, required=True, help="Path to input CSV")
    parser.add_argument("--output_file", type=str, default=None, help="Path to output CSV (default: overwrite)")
    args = parser.parse_args()
    clamp_csv(args.input_file, args.output_file)
