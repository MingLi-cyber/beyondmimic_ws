import argparse
import pickle
import os

import numpy as np

from general_motion_retargeting.params import ROBOT_CANONICAL_JOINTS_DICT

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Convert GMR pickle files to CSV (for beyondmimic)")
    parser.add_argument(
        "--folder", type=str, help="Path to the folder containing pickle files from GMR",
    )
    args = parser.parse_args()

    out_folder = os.path.join(args.folder, "csv")
    os.makedirs(out_folder, exist_ok=True)

    for i, file in enumerate(os.listdir(args.folder)):
        if file.endswith(".pkl"):
            with open(os.path.join(args.folder, file), "rb") as f:
                motion_data = pickle.load(f)
        else:
            continue

        dof_pos = motion_data["dof_pos"]
        robot = motion_data.get("robot")
        joint_names = motion_data.get("joint_names")
        canonical_joint_names = ROBOT_CANONICAL_JOINTS_DICT.get(robot)
        if canonical_joint_names:
            if joint_names and len(joint_names) == dof_pos.shape[1]:
                name_to_index = {name: idx for idx, name in enumerate(joint_names)}
                missing_names = [name for name in canonical_joint_names if name not in name_to_index]
                if missing_names:
                    raise KeyError(f"Missing joint names for {robot} in {file}: {missing_names}")
                dof_pos = dof_pos[:, [name_to_index[name] for name in canonical_joint_names]]
            elif dof_pos.shape[1] == len(canonical_joint_names):
                print(
                    f"[WARN] {file}: invalid/missing joint_names metadata; "
                    "assuming dof_pos is already in canonical order."
                )
            else:
                joint_name_count = len(joint_names) if joint_names else 0
                raise ValueError(
                    f"Joint metadata mismatch for {file}: "
                    f"{joint_name_count} names, {dof_pos.shape[1]} DoFs, "
                    f"{len(canonical_joint_names)} canonical joints."
                )
        frame_rate = motion_data["fps"]            
        motion = np.zeros((dof_pos.shape[0], dof_pos.shape[1] + 7), dtype=np.float32)
        motion[:, :3] = motion_data["root_pos"]
        motion[:, 3:7] = motion_data["root_rot"]
        motion[:, 7:] = dof_pos
        
        if frame_rate > 30:
            # downsample to 30 fps
            downsample_factor = frame_rate / 30.0
            indices = np.arange(0, motion.shape[0], downsample_factor).astype(int)
            old_length = motion.shape[0]
            motion = motion[indices]
            print(f"Downsampled from {old_length} to {motion.shape[0]} frames")
        

        np.savetxt(
            os.path.join(args.folder, "csv", file.replace(".pkl", ".csv")),
            motion,
            delimiter=",",
        )
        print(f"({i}/{len(os.listdir(args.folder))}) Saved to {os.path.join(args.folder, 'csv', file.replace('.pkl', '.csv'))}")
