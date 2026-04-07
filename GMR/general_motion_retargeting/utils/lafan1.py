import numpy as np
from scipy.spatial.transform import Rotation as R

import general_motion_retargeting.utils.lafan_vendor.utils as utils
from general_motion_retargeting.utils.lafan_vendor.extract import read_bvh


def _require_bones(result, required_bones, format_name, bvh_file):
    missing = [bone for bone in required_bones if bone not in result]
    if missing:
        raise ValueError(
            f"BVH bone names do not match '{format_name}'. Missing bones: {missing}. "
            f"If this is an Xsens BVH (e.g. LeftHip/LeftKnee/LeftAnkle), "
            f"use scripts/xsens_bvh_to_robot.py instead of bvh_to_robot.py. "
            f"File: {bvh_file}"
        )


def load_bvh_file(bvh_file, format="lafan1"):
    """
    Must return a dictionary with the following structure:
    {
        "Hips": (position, orientation),
        "Spine": (position, orientation),
        ...
    }
    """
    data = read_bvh(bvh_file)
    global_data = utils.quat_fk(data.quats, data.pos, data.parents)

    rotation_matrix = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    rotation_quat = R.from_matrix(rotation_matrix).as_quat(scalar_first=True)

    frames = []
    for frame in range(data.pos.shape[0]):
        result = {}
        for i, bone in enumerate(data.bones):
            orientation = utils.quat_mul(rotation_quat, global_data[0][frame, i])
            position = global_data[1][frame, i] @ rotation_matrix.T / 100  # cm to m
            result[bone] = [position, orientation]
            
        if format == "lafan1":
            _require_bones(
                result,
                required_bones=("LeftFoot", "LeftToe", "RightFoot", "RightToe"),
                format_name="lafan1",
                bvh_file=bvh_file,
            )
            # Add modified foot pose
            result["LeftFootMod"] = [result["LeftFoot"][0], result["LeftToe"][1]]
            result["RightFootMod"] = [result["RightFoot"][0], result["RightToe"][1]]
        elif format == "nokov":
            _require_bones(
                result,
                required_bones=("LeftFoot", "LeftToeBase", "RightFoot", "RightToeBase"),
                format_name="nokov",
                bvh_file=bvh_file,
            )
            result["LeftFootMod"] = [result["LeftFoot"][0], result["LeftToeBase"][1]]
            result["RightFootMod"] = [result["RightFoot"][0], result["RightToeBase"][1]]
        else:
            raise ValueError(f"Invalid format: {format}")
            
        frames.append(result)
    
    # human_height = result["Head"][0][2] - min(result["LeftFootMod"][0][2], result["RightFootMod"][0][2])
    # human_height = human_height + 0.2  # cm to m
    human_height = 1.75  # cm to m

    return frames, human_height

