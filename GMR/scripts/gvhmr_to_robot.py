import argparse
import pathlib
import os
import time
import pickle

import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as R
from scipy.ndimage import median_filter
from smplx.joint_names import JOINT_NAMES

from general_motion_retargeting import GeneralMotionRetargeting as GMR
from general_motion_retargeting import RobotMotionViewer
from general_motion_retargeting.utils.smpl import load_gvhmr_pred_file, get_gvhmr_data_offline_fast

from rich import print


def _parse_frame_compare_pairs(raw_pairs):
    pairs = []
    if not raw_pairs:
        return pairs
    for item in raw_pairs.split(","):
        item = item.strip()
        if not item:
            continue
        if ":" not in item:
            raise ValueError(
                f"Invalid --frame_compare_pairs item '{item}'. Expected human_body:robot_body."
            )
        human_body, robot_body = [part.strip() for part in item.split(":", 1)]
        if not human_body or not robot_body:
            raise ValueError(
                f"Invalid --frame_compare_pairs item '{item}'. Expected human_body:robot_body."
            )
        pairs.append((human_body, robot_body))
    return pairs


def _axis_angle_deg(vec_a, vec_b):
    a = np.asarray(vec_a, dtype=float)
    b = np.asarray(vec_b, dtype=float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    dot = np.clip(np.dot(a, b), -1.0, 1.0)
    return float(np.degrees(np.arccos(dot)))


def _print_frame_comparison(human_motion_data, robot_model, robot_data, compare_pairs):
    print("\n[Frame Compare] First-frame target vs robot reference")
    for human_body, robot_body in compare_pairs:
        if human_body not in human_motion_data:
            print(f"- skip {human_body}:{robot_body} (human target not found)")
            continue
        try:
            body_id = mj.mj_name2id(robot_model, mj.mjtObj.mjOBJ_BODY, robot_body)
        except Exception:
            body_id = -1
        if body_id < 0:
            print(f"- skip {human_body}:{robot_body} (robot body not found)")
            continue

        target_pos, target_quat = human_motion_data[human_body]
        target_rot = R.from_quat(target_quat, scalar_first=True)
        target_mat = target_rot.as_matrix()
        robot_mat = robot_data.xmat[body_id].reshape(3, 3).copy()
        robot_rot = R.from_matrix(robot_mat)

        delta_rot = robot_rot * target_rot.inv()
        delta_euler_deg = delta_rot.as_euler("xyz", degrees=True)
        dx, dy, dz, dw = delta_rot.as_quat()
        delta_quat_wxyz = [float(dw), float(dx), float(dy), float(dz)]

        x_err = _axis_angle_deg(target_mat[:, 0], robot_mat[:, 0])
        y_err = _axis_angle_deg(target_mat[:, 1], robot_mat[:, 1])
        z_err = _axis_angle_deg(target_mat[:, 2], robot_mat[:, 2])

        print(f"- {human_body} -> {robot_body}")
        print(f"  target axes world xyz: x={np.round(target_mat[:, 0], 4)} y={np.round(target_mat[:, 1], 4)} z={np.round(target_mat[:, 2], 4)}")
        print(f"  robot  axes world xyz: x={np.round(robot_mat[:, 0], 4)} y={np.round(robot_mat[:, 1], 4)} z={np.round(robot_mat[:, 2], 4)}")
        print(f"  per-axis angle error deg: x={x_err:.2f} y={y_err:.2f} z={z_err:.2f}")
        print(f"  target_to_robot delta euler xyz deg: {np.round(delta_euler_deg, 2)}")
        print(f"  target_to_robot delta quat wxyz: {np.round(delta_quat_wxyz, 6)}")

if __name__ == "__main__":
    
    HERE = pathlib.Path(__file__).parent

    parser = argparse.ArgumentParser(
        description="Retarget GVHMR monocular-video predictions (hmr4d_results.pt) to a robot."
    )
    parser.add_argument(
        "--gvhmr_pred_file",
        help="Path to GVHMR output file, typically outputs/demo/<video>/hmr4d_results.pt.",
        type=str,
        required=True,
    )
    
    parser.add_argument(
        "--robot",
        choices=["unitree_g1", "unitree_g1_with_hands", "unitree_h1", "unitree_h1_2",
                 "booster_t1", "booster_t1_29dof","stanford_toddy", "fourier_n1", 
                "engineai_pm01", "kuavo_s45", "hightorque_hi", "galaxea_r1pro", "berkeley_humanoid_lite", "booster_k1",
                "l1", "pnd_adam_lite", "openloong", "tienkung"],
        default="unitree_g1",
    )
    
    parser.add_argument(
        "--save_path",
        default=None,
        help="Path to save the robot motion.",
    )
    
    parser.add_argument(
        "--loop",
        default=False,
        action="store_true",
        help="Loop the motion.",
    )

    parser.add_argument(
        "--record_video",
        default=False,
        action="store_true",
        help="Record the video.",
    )

    parser.add_argument(
        "--rate_limit",
        default=False,
        action="store_true",
        help="Limit the rate of the retargeted robot motion to keep the same as the human motion.",
    )

    parser.add_argument(
        "--motion_fps",
        type=int,
        default=30,
        help="Target playback/retarget FPS after resampling GVHMR output. Use 1 for near frame-by-frame tuning.",
    )

    parser.add_argument(
        "--show_robot_frames",
        default=False,
        action="store_true",
        help="Show MuJoCo body frames for the robot.",
    )

    parser.add_argument(
        "--robot_frame_scale",
        type=float,
        default=1.0,
        help="Scale factor for robot body-frame rendering size.",
    )

    parser.add_argument(
        "--camera_view",
        choices=["default", "front", "back", "left", "right"],
        default="default",
        help="Fixed camera view for visualization and recording. Use 'front' for robot front view.",
    )

    parser.add_argument(
        "--freeze_first_frame",
        default=False,
        action="store_true",
        help="Render the first retargeted frame and keep the viewer on that pose for IK tuning.",
    )

    parser.add_argument(
        "--no_viewer",
        default=False,
        action="store_true",
        help="Run retargeting and print outputs without opening the MuJoCo viewer.",
    )

    parser.add_argument(
        "--motion_frame_scale",
        type=float,
        default=0.1,
        help="Display size of the retargeted human/action target frames.",
    )

    parser.add_argument(
        "--show_target_names",
        default=False,
        action="store_true",
        help="Show target/body names for the displayed action frames.",
    )

    parser.add_argument(
        "--show_reference_skeleton",
        default=False,
        action="store_true",
        help="Draw lines between the displayed target frames to show the reference skeleton.",
    )

    parser.add_argument(
        "--target_names",
        type=str,
        default="",
        help="Comma-separated target names to display, e.g. pelvis,left_foot,right_foot. Empty means show all.",
    )

    parser.add_argument(
        "--motion_z_offset",
        type=float,
        default=0.0,
        help="Visualization-only z offset added to the displayed action target frames.",
    )

    parser.add_argument(
        "--robot_reference_names",
        type=str,
        default="",
        help="Comma-separated robot body names to draw as labeled reference frames, e.g. torso_base_link,ankle_roll_r_j6_link.",
    )

    parser.add_argument(
        "--robot_reference_frame_scale",
        type=float,
        default=0.12,
        help="Display size of labeled robot reference frames.",
    )

    parser.add_argument(
        "--robot_reference_z_offset",
        type=float,
        default=0.0,
        help="Visualization-only z offset added to labeled robot reference frames.",
    )

    parser.add_argument(
        "--frame_compare_pairs",
        type=str,
        default="",
        help="Comma-separated human_body:robot_body pairs to print numerically on the first frame, e.g. pelvis:torso_base_link,right_foot:ankle_roll_r_j6_link.",
    )

    parser.add_argument(
        "--ground",
        default=False,
        action="store_true",
        help="Remove slow root Z drift via median filter while preserving jumps. Fixes monocular GVHMR depth ambiguity.",
    )
    parser.add_argument(
        "--ground_window",
        type=float,
        default=3.0,
        help="Median filter window in seconds for drift extraction (default: 3.0).",
    )
    parser.add_argument(
        "--ground_clearance",
        type=float,
        default=0.0,
        help="Extra ground clearance in meters added after grounding (default: 0.0).",
    )

    args = parser.parse_args()
    gvhmr_pred_file = pathlib.Path(args.gvhmr_pred_file).expanduser().resolve()
    if not gvhmr_pred_file.exists():
        raise FileNotFoundError(f"GVHMR prediction file not found: {gvhmr_pred_file}")
    if args.motion_fps <= 0:
        raise ValueError(f"--motion_fps must be positive, got {args.motion_fps}")
    if args.motion_frame_scale <= 0:
        raise ValueError(f"--motion_frame_scale must be positive, got {args.motion_frame_scale}")
    if args.robot_reference_frame_scale <= 0:
        raise ValueError(f"--robot_reference_frame_scale must be positive, got {args.robot_reference_frame_scale}")
    if args.no_viewer and args.freeze_first_frame:
        raise ValueError("--no_viewer and --freeze_first_frame cannot be used together.")
    target_name_filter = [name.strip() for name in args.target_names.split(",") if name.strip()] or None
    robot_reference_names = [name.strip() for name in args.robot_reference_names.split(",") if name.strip()] or None
    frame_compare_pairs = _parse_frame_compare_pairs(args.frame_compare_pairs)


    SMPLX_FOLDER = HERE / ".." / "assets" / "body_models"
    video_path = pathlib.Path("videos") / f"{args.robot}_{gvhmr_pred_file.stem}.mp4"
    if args.record_video:
        video_path.parent.mkdir(parents=True, exist_ok=True)
    
    
    # Load SMPLX trajectory
    smplx_data, body_model, smplx_output, actual_human_height = load_gvhmr_pred_file(
        str(gvhmr_pred_file), SMPLX_FOLDER
    )
    
    # align fps
    tgt_fps = args.motion_fps
    smplx_data_frames, aligned_fps = get_gvhmr_data_offline_fast(smplx_data, body_model, smplx_output, tgt_fps=tgt_fps)
    joint_names = JOINT_NAMES[: len(body_model.parents)]
    reference_skeleton_edges = [
        (joint_names[parent], joint_names[i])
        for i, parent in enumerate(body_model.parents)
        if parent >= 0
    ]
    
    
   
    # Initialize the retargeting system
    retarget = GMR(
        actual_human_height=actual_human_height,
        src_human="smplx",
        tgt_robot=args.robot,
    )
    
    # Pre-compute filtered ground offsets (median filter on per-frame min foot Z).
    _ground_offsets = None
    if args.ground:
        n_frames = len(smplx_data_frames)
        min_foot_z = np.full(n_frames, np.inf)
        foot_names = ["left_foot", "right_foot"]
        for i, frame in enumerate(smplx_data_frames):
            for name in foot_names:
                if name in frame:
                    min_foot_z[i] = min(min_foot_z[i], frame[name][0][2])
        # Scale to match what GMR does internally (scale_human_data).
        foot_scale = retarget.human_scale_table.get("left_foot", 0.85)
        min_foot_z *= foot_scale
        # Median filter to extract low-frequency drift.
        window = max(3, int(args.ground_window * aligned_fps) // 2 * 2 + 1)
        filtered = median_filter(min_foot_z, size=int(window), mode="nearest")
        _ground_offsets = filtered - args.ground_clearance
        print(f"[Ground] window={window}frames({args.ground_window}s) "
              f"drift_range=[{filtered.min():.3f}, {filtered.max():.3f}] "
              f"correction_range=[{_ground_offsets.min():.3f}, {_ground_offsets.max():.3f}]")

    robot_motion_viewer = None
    if not args.no_viewer:
        robot_motion_viewer = RobotMotionViewer(robot_type=args.robot,
                                                camera_view=args.camera_view,
                                                motion_fps=aligned_fps,
                                                transparent_robot=0,
                                                show_robot_frames=args.show_robot_frames,
                                                robot_frame_scale=args.robot_frame_scale,
                                                record_video=args.record_video,
                                                video_path=str(video_path),)


    # FPS measurement variables
    fps_counter = 0
    fps_start_time = time.time()
    fps_display_interval = 2.0  # Display FPS every 2 seconds

    if args.save_path is not None:
        save_dir = os.path.dirname(args.save_path)
        if save_dir:  # Only create directory if it's not empty
            os.makedirs(save_dir, exist_ok=True)
        qpos_list = []

    # Start the viewer from the first frame.
    i = -1

    while True:
        if args.loop:
            i = (i + 1) % len(smplx_data_frames)
        else:
            i += 1
            if i >= len(smplx_data_frames):
                break

        # FPS measurement
        fps_counter += 1
        current_time = time.time()
        if current_time - fps_start_time >= fps_display_interval:
            actual_fps = fps_counter / (current_time - fps_start_time)
            print(f"Actual rendering FPS: {actual_fps:.2f}")
            fps_counter = 0
            fps_start_time = current_time

        # Update task targets.
        smplx_data = smplx_data_frames[i]

        if _ground_offsets is not None:
            retarget.set_ground_offset(_ground_offsets[i])

        # retarget
        qpos = retarget.retarget(smplx_data)

        # visualize
        if robot_motion_viewer is not None:
            robot_motion_viewer.step(
                root_pos=qpos[:3],
                root_rot=qpos[3:7],
                dof_pos=qpos[7:],
                human_motion_data=retarget.scaled_human_data,
                # human_motion_data=smplx_data,
                human_point_scale=args.motion_frame_scale,
                human_pos_offset=np.array([0.0, 0.0, args.motion_z_offset]),
                show_human_body_name=args.show_target_names,
                target_name_filter=target_name_filter,
                show_human_skeleton=args.show_reference_skeleton,
                human_skeleton_edges=reference_skeleton_edges,
                robot_reference_frame_names=robot_reference_names,
                robot_reference_frame_scale=args.robot_reference_frame_scale,
                robot_reference_pos_offset=np.array([0.0, 0.0, args.robot_reference_z_offset]),
                rate_limit=args.rate_limit,
            )
        if i == 0 and frame_compare_pairs:
            _print_frame_comparison(
                retarget.scaled_human_data,
                retarget.model,
                retarget.configuration.data,
                frame_compare_pairs,
            )
        if args.no_viewer and i == 0 and frame_compare_pairs and args.save_path is None and not args.loop:
            break
        if args.freeze_first_frame and i == 0:
            print("Freeze on first frame enabled. Close the MuJoCo viewer when you finish inspecting this pose.")
            robot_motion_viewer.wait_until_closed(sync_fps=30)
            break
        if args.save_path is not None:
            qpos_list.append(qpos)
            
    if args.save_path is not None:
        root_pos = np.array([qpos[:3] for qpos in qpos_list])
        # save from wxyz to xyzw
        root_rot = np.array([qpos[3:7][[1,2,3,0]] for qpos in qpos_list])
        dof_pos = np.array([qpos[7:] for qpos in qpos_list])
        joint_names = retarget.get_actuated_dof_names()
        if len(joint_names) != dof_pos.shape[1]:
            raise ValueError(
                f"joint_names length mismatch: {len(joint_names)} vs dof_pos dim {dof_pos.shape[1]}"
            )
        local_body_pos = None
        body_names = None
        
        motion_data = {
            "robot": args.robot,
            "joint_names": joint_names,
            "fps": aligned_fps,
            "root_pos": root_pos,
            "root_rot": root_rot,
            "dof_pos": dof_pos,
            "local_body_pos": local_body_pos,
            "link_body_list": body_names,
        }
        with open(args.save_path, "wb") as f:
            pickle.dump(motion_data, f)
        print(f"Saved to {args.save_path}")
            
      
    
    if robot_motion_viewer is not None:
        robot_motion_viewer.close()
