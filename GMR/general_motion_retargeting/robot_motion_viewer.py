import os
import time
import mujoco as mj
import mujoco.viewer as mjv
import imageio
from scipy.spatial.transform import Rotation as R
from general_motion_retargeting import ROBOT_XML_DICT, ROBOT_BASE_DICT, VIEWER_CAM_DISTANCE_DICT
from loop_rate_limiters import RateLimiter
import numpy as np
from rich import print


def draw_frame(
    pos,
    mat,
    v,
    size,
    joint_name=None,
    orientation_correction=R.from_euler("xyz", [0, 0, 0]),
    pos_offset=np.array([0, 0, 0]),
):
    rgba_list = [[1, 0, 0, 1], [0, 1, 0, 1], [0, 0, 1, 1]]
    for i in range(3):
        geom = v.user_scn.geoms[v.user_scn.ngeom]
        mj.mjv_initGeom(
            geom,
            type=mj.mjtGeom.mjGEOM_ARROW,
            size=[0.01, 0.01, 0.01],
            pos=pos + pos_offset,
            mat=mat.flatten(),
            rgba=rgba_list[i],
        )
        if joint_name is not None and i == 0:
            geom.label = joint_name  # 这里赋名字
        fix = orientation_correction.as_matrix()
        mj.mjv_connector(
            v.user_scn.geoms[v.user_scn.ngeom],
            type=mj.mjtGeom.mjGEOM_ARROW,
            width=0.005,
            from_=pos + pos_offset,
            to=pos + pos_offset + size * (mat @ fix)[:, i],
        )
        v.user_scn.ngeom += 1


def draw_segment(
    from_pos,
    to_pos,
    v,
    width=0.004,
    rgba=np.array([0.95, 0.85, 0.25, 1.0]),
):
    geom = v.user_scn.geoms[v.user_scn.ngeom]
    mj.mjv_initGeom(
        geom,
        type=mj.mjtGeom.mjGEOM_LINE,
        size=np.array([0.0, 0.0, 0.0]),
        pos=np.asarray(from_pos, dtype=np.float64),
        mat=np.eye(3).flatten(),
        rgba=np.asarray(rgba, dtype=np.float32),
    )
    mj.mjv_connector(
        geom,
        type=mj.mjtGeom.mjGEOM_LINE,
        width=width,
        from_=np.asarray(from_pos, dtype=np.float64),
        to=np.asarray(to_pos, dtype=np.float64),
    )
    v.user_scn.ngeom += 1

class RobotMotionViewer:
    CAMERA_AZIMUTH = {
        "default": None,
        "front": 180,
        "back": 0,
        "left": 90,
        "right": -90,
    }

    def __init__(self,
                robot_type,
                camera_follow=True,
                camera_view="default",
                motion_fps=30,
                transparent_robot=0,
                show_robot_frames=False,
                robot_frame_scale=1.0,
                # video recording
                record_video=False,
                video_path=None,
                video_width=640,
                video_height=480,
                keyboard_callback=None,
                ):
        
        self.robot_type = robot_type
        self.xml_path = ROBOT_XML_DICT[robot_type]
        self.model = mj.MjModel.from_xml_path(str(self.xml_path))
        self.data = mj.MjData(self.model)
        self.robot_base = ROBOT_BASE_DICT[robot_type]
        self.viewer_cam_distance = VIEWER_CAM_DISTANCE_DICT[robot_type]
        mj.mj_step(self.model, self.data)
        
        self.motion_fps = motion_fps
        self.rate_limiter = RateLimiter(frequency=self.motion_fps, warn=False)
        self.camera_follow = camera_follow
        if camera_view not in self.CAMERA_AZIMUTH:
            raise ValueError(
                f"Unsupported camera_view '{camera_view}'. "
                f"Expected one of {sorted(self.CAMERA_AZIMUTH)}."
            )
        self.camera_view = camera_view
        self.record_video = record_video
        self.show_robot_frames = show_robot_frames

        if robot_frame_scale <= 0:
            raise ValueError(f"robot_frame_scale must be positive, got {robot_frame_scale}")
        if self.show_robot_frames:
            self.model.vis.scale.framewidth *= robot_frame_scale
            self.model.vis.scale.framelength *= robot_frame_scale


        self.viewer = mjv.launch_passive(
            model=self.model,
            data=self.data,
            show_left_ui=False,
            show_right_ui=False, 
            key_callback=keyboard_callback
            )      

        self.viewer.opt.flags[mj.mjtVisFlag.mjVIS_TRANSPARENT] = transparent_robot
        if self.show_robot_frames:
            self.viewer.opt.frame = mj.mjtFrame.mjFRAME_BODY
        
        if self.record_video:
            assert video_path is not None, "Please provide video path for recording"
            self.video_path = video_path
            video_dir = os.path.dirname(self.video_path)
            
            if not os.path.exists(video_dir):
                os.makedirs(video_dir)
            self.mp4_writer = imageio.get_writer(self.video_path, fps=self.motion_fps)
            print(f"Recording video to {self.video_path}")
            
            # Initialize renderer for video recording
            self.renderer = mj.Renderer(self.model, height=video_height, width=video_width)
        
    def step(self, 
            # robot data
            root_pos, root_rot, dof_pos, 
            # human data
            human_motion_data=None, 
            show_human_body_name=False,
            target_name_filter=None,
            show_human_skeleton=False,
            human_skeleton_edges=None,
            robot_reference_frame_names=None,
            robot_reference_frame_scale=0.1,
            robot_reference_pos_offset=np.array([0.0, 0.0, 0.0]),
            # scale for human point visualization
            human_point_scale=0.1,
            # human pos offset add for visualization    
            human_pos_offset=np.array([0.0, 0.0, 0]),
            # rate limit
            rate_limit=True, 
            follow_camera=True,
            ):
        """
        by default visualize robot motion.
        also support visualize human motion by providing human_motion_data, to compare with robot motion.
        
        human_motion_data is a dict of {"human body name": (3d global translation, 3d global rotation)}.

        if rate_limit is True, the motion will be visualized at the same rate as the motion data.
        else, the motion will be visualized as fast as possible.
        """
        
        self.data.qpos[:3] = root_pos
        self.data.qpos[3:7] = root_rot # quat need to be scalar first! for mujoco
        self.data.qpos[7:] = dof_pos
        
        mj.mj_forward(self.model, self.data)
        
        if follow_camera:
            self.viewer.cam.lookat = self.data.xpos[self.model.body(self.robot_base).id]
            self.viewer.cam.distance = self.viewer_cam_distance
            self.viewer.cam.elevation = -10  # 正面视角，轻微向下看
            camera_azimuth = self.CAMERA_AZIMUTH[self.camera_view]
            if camera_azimuth is not None:
                self.viewer.cam.azimuth = camera_azimuth
        
        if human_motion_data is not None:
            # Clean custom geometry
            self.viewer.user_scn.ngeom = 0
            if target_name_filter is not None:
                target_name_filter = set(target_name_filter)
            # Draw the task targets for reference
            for human_body_name, (pos, rot) in human_motion_data.items():
                if target_name_filter is not None and human_body_name not in target_name_filter:
                    continue
                draw_frame(
                    pos,
                    R.from_quat(rot, scalar_first=True).as_matrix(),
                    self.viewer,
                    human_point_scale,
                    pos_offset=human_pos_offset,
                    joint_name=human_body_name if show_human_body_name else None
                    )
            if show_human_skeleton and human_skeleton_edges is not None:
                for parent_name, child_name in human_skeleton_edges:
                    if parent_name not in human_motion_data or child_name not in human_motion_data:
                        continue
                    if target_name_filter is not None and (
                        parent_name not in target_name_filter or child_name not in target_name_filter
                    ):
                        continue
                    parent_pos = np.asarray(human_motion_data[parent_name][0], dtype=np.float64)
                    child_pos = np.asarray(human_motion_data[child_name][0], dtype=np.float64)
                    draw_segment(
                        parent_pos,
                        child_pos,
                        self.viewer,
                    )
        else:
            self.viewer.user_scn.ngeom = 0

        if robot_reference_frame_names is not None:
            for body_name in robot_reference_frame_names:
                try:
                    body_id = self.model.body(body_name).id
                except KeyError:
                    continue
                draw_frame(
                    self.data.xpos[body_id].copy(),
                    self.data.xmat[body_id].reshape(3, 3).copy(),
                    self.viewer,
                    robot_reference_frame_scale,
                    joint_name=f"robot:{body_name}",
                    pos_offset=robot_reference_pos_offset,
                )

        self.viewer.sync()
        if rate_limit is True:
            self.rate_limiter.sleep()

        if self.record_video:
            # Use renderer for proper offscreen rendering
            self.renderer.update_scene(self.data, camera=self.viewer.cam)
            img = self.renderer.render()
            self.mp4_writer.append_data(img)

    def wait_until_closed(self, sync_fps=30):
        wait_limiter = RateLimiter(frequency=sync_fps, warn=False)
        while self.viewer.is_running():
            self.viewer.sync()
            wait_limiter.sleep()
    
    def close(self):
        self.viewer.close()
        time.sleep(0.5)
        if self.record_video:
            self.mp4_writer.close()
            print(f"Video saved to {self.video_path}")
