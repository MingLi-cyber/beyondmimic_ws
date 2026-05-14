"""Post-process a GMR CSV to remove root Z drift via median filter.

Slow depth drift from monocular GVHMR is removed while preserving fast motions
like jumps. The median filter window (default 3s) extracts the low-frequency
drift component; only that component is subtracted from root Z.

Usage:
  python scripts/ground_csv.py --input_file motions/engineai_pm01/csv/fight_lm.csv
  python scripts/ground_csv.py --input_file motions/engineai_pm01/csv/fight_lm.csv --window 5.0 --clearance 0.02
"""

import argparse
import pathlib
import sys

import mujoco as mj
import numpy as np
from scipy.ndimage import median_filter


def _to_wxyz(quat_xyzw):
    """CSV xyzw -> MuJoCo wxyz."""
    return np.array([quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]])


def load_robot_model():
    xml_path = pathlib.Path(__file__).resolve().parent.parent / "assets" / "engineai_pm01" / "pm_v2.xml"
    return mj.MjModel.from_xml_path(str(xml_path))


def get_ankle_body_ids(model, ankle_names=("LINK_ANKLE_ROLL_L", "LINK_ANKLE_ROLL_R")):
    ids = []
    for name in ankle_names:
        try:
            ids.append(mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, name))
        except Exception:
            print(f"[WARN] Body '{name}' not found in model, skipping")
    return ids


def ground_csv(input_file, output_file=None, ankle_body_names=None, window_sec=3.0, clearance=0.0):
    if output_file is None:
        output_file = input_file

    model = load_robot_model()
    data = mj.MjData(model)

    if ankle_body_names is None:
        ankle_body_names = ("LINK_ANKLE_ROLL_L", "LINK_ANKLE_ROLL_R")

    ankle_ids = get_ankle_body_ids(model, ankle_body_names)
    if not ankle_ids:
        print("[ERROR] No ankle bodies found in model")
        sys.exit(1)

    motion = np.loadtxt(input_file, delimiter=",")
    if motion.ndim == 1:
        motion = motion.reshape(1, -1)

    n_frames = motion.shape[0]

    # Compute per-frame minimum ankle Z via forward kinematics.
    min_ankle_z = np.full(n_frames, np.inf)
    for i in range(n_frames):
        data.qpos[0] = motion[i, 0]
        data.qpos[1] = motion[i, 1]
        data.qpos[2] = motion[i, 2]
        root_quat_wxyz = _to_wxyz(motion[i, 3:7])
        data.qpos[3] = root_quat_wxyz[0]
        data.qpos[4] = root_quat_wxyz[1]
        data.qpos[5] = root_quat_wxyz[2]
        data.qpos[6] = root_quat_wxyz[3]
        data.qpos[7 : 7 + len(motion[i, 7:])] = motion[i, 7:]
        mj.mj_forward(model, data)
        min_ankle_z[i] = min(data.xpos[ankle_id][2] for ankle_id in ankle_ids)

    # Median filter to extract low-frequency drift, preserving jumps.
    fps = 30  # CSV is always 30fps after batch_gmr_pkl_to_csv
    window = max(3, int(window_sec * fps) // 2 * 2 + 1)
    filtered = median_filter(min_ankle_z, size=int(window), mode="nearest")

    # Subtract only the drift component.
    correction = filtered - clearance
    motion[:, 2] -= correction

    print(f"Frames: {n_frames}  window: {window}frames ({window_sec}s)")
    print(f"Ankle Z range: [{min_ankle_z.min():.4f}, {min_ankle_z.max():.4f}]")
    print(f"Filtered drift range: [{filtered.min():.4f}, {filtered.max():.4f}]")
    print(f"Correction applied: mean={correction.mean():.4f}m  max={correction.max():.4f}m")
    print(f"Root Z after: [{motion[:, 2].min():.4f}, {motion[:, 2].max():.4f}]")

    np.savetxt(output_file, motion, delimiter=",")
    print(f"Saved to {output_file}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Ground a GMR CSV by removing slow root Z drift (median filter)."
    )
    parser.add_argument("--input_file", type=str, required=True, help="Path to input CSV")
    parser.add_argument("--output_file", type=str, default=None, help="Path to output CSV (default: overwrite input)")
    parser.add_argument("--window", type=float, default=3.0, help="Median filter window in seconds (default: 3.0)")
    parser.add_argument("--clearance", type=float, default=0.0, help="Extra ground clearance in meters (default: 0.0)")
    args = parser.parse_args()

    ground_csv(args.input_file, args.output_file, window_sec=args.window, clearance=args.clearance)
