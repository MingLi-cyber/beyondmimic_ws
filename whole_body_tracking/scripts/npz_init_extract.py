"""Extract init_joint_pos dict from an NPZ motion file's first frame.

Values are clamped to PM01 joint limits (from MuJoCo XML).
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

# Joint limits from GMR/assets/engineai_pm01/xml/serial_links.xml.
PM01_JOINT_LIMITS = {
    "J00": (-3.141, 2.443),    "J01": (-0.436, 2.094),    "J02": (-1.57, 4.014),
    "J03": (-0.3491, 2.3911),  "J04": (-0.6807, 0.7243),  "J05": (-0.2618, 0.2618),
    "J06": (-3.141, 2.443),    "J07": (-2.094, 0.436),    "J08": (-4.014, 1.57),
    "J09": (-0.3491, 2.3911),  "J10": (-0.6807, 0.7243),  "J11": (-0.2618, 0.2618),
    "J12": (-4.014, 1.57),     "J13": (-2.9671, 2.7925),  "J14": (-0.6108, 2.3562),
    "J15": (-2.618, 2.618),    "J16": (-2.1948, 0.7374),  "J17": (-2.618, 2.618),
    "J18": (-2.9671, 2.7925),  "J19": (-2.3562, 0.6108),  "J20": (-2.618, 2.618),
    "J21": (-2.1948, 0.7374),  "J22": (-2.618, 2.618),    "J23": (-0.6109, 0.6109),
}


def extract_init(npx_path: str, indent: int = 2, clamp: bool = True) -> str:
    data = np.load(npx_path)
    jp0 = data["joint_pos"][0]
    pad = " " * indent
    lines = []
    for i, name in enumerate(PM01_JOINT_NAMES):
        v = float(jp0[i])
        if clamp:
            lo, hi = PM01_JOINT_LIMITS[name[:3]]
            if v < lo or v > hi:
                print(f"[clamp] {name}: {v:.6f} -> {np.clip(v, lo, hi):.6f} (limit [{lo}, {hi}])")
            v = float(np.clip(v, lo, hi))
        lines.append(f'{pad}"{name}": {v:.6f},')
    return "{\n" + "\n".join(lines) + "\n}"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Extract init_joint_pos from NPZ first frame.")
    parser.add_argument("--npz", type=str, required=True, help="Path to NPZ file.")
    parser.add_argument("--indent", type=int, default=4, help="Indentation spaces (default: 4).")
    parser.add_argument("--no-clamp", action="store_true", help="Skip clamping to joint limits.")
    args = parser.parse_args()
    print(extract_init(args.npz, args.indent, clamp=not args.no_clamp))
