import os
import sys
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def _default_policy_python():
    candidates = []
    conda_prefix = os.environ.get("CONDA_PREFIX", "")
    if conda_prefix and "/envs/" in conda_prefix:
        candidates.append(os.path.join(conda_prefix, "bin", "python"))
    home = os.path.expanduser("~")
    candidates.extend(
        [
            os.path.join(home, "miniconda3", "envs", "mujocoros", "bin", "python"),
            os.path.join(home, "miniconda3", "envs", "ros2", "bin", "python"),
            os.path.join(conda_prefix, "bin", "python") if conda_prefix else "",
            sys.executable,
        ]
    )
    for candidate in candidates:
        if candidate and os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            return candidate
    return sys.executable


def _policy_runtime_env(default_policy_python: str):
    env = dict(os.environ)
    env["MKL_THREADING_LAYER"] = "GNU"
    env["MKL_SERVICE_FORCE_INTEL"] = "1"
    env["OMP_NUM_THREADS"] = "1"
    env["KMP_DUPLICATE_LIB_OK"] = "TRUE"

    ld_candidates = []
    python_prefix = os.path.dirname(os.path.dirname(default_policy_python))
    python_lib = os.path.join(python_prefix, "lib")
    if os.path.isdir(python_lib):
        ld_candidates.append(python_lib)

    conda_prefix = env.get("CONDA_PREFIX", "")
    if conda_prefix:
        conda_lib = os.path.join(conda_prefix, "lib")
        if os.path.isdir(conda_lib):
            ld_candidates.append(conda_lib)

    home = os.path.expanduser("~")
    mujocoros_lib = os.path.join(home, "miniconda3", "envs", "mujocoros", "lib")
    if os.path.isdir(mujocoros_lib):
        ld_candidates.append(mujocoros_lib)

    existing_ld = env.get("LD_LIBRARY_PATH", "")
    if existing_ld:
        ld_candidates.append(existing_ld)
    if ld_candidates:
        # Preserve order while deduplicating.
        dedup = []
        seen = set()
        for item in ld_candidates:
            if item not in seen:
                seen.add(item)
                dedup.append(item)
        env["LD_LIBRARY_PATH"] = ":".join(dedup)
    return env


def generate_launch_description():
    start_paused_arg = DeclareLaunchArgument(
        "start_paused",
        default_value="false",
        description="Whether MuJoCo starts in a paused state.",
    )
    record_bag_arg = DeclareLaunchArgument(
        "record_bag",
        default_value="false",
        description="Record all ROS topics while running the simulation deploy stack.",
    )
    motion_arg = DeclareLaunchArgument(
        "motion",
        default_value="wander",
        description="Mimic motion name: fight | wander.",
    )
    policy_path_arg = DeclareLaunchArgument(
        "policy_path",
        default_value="",
        description="Optional policy path for mimic_policy backend.",
    )
    trajectory_path_arg = DeclareLaunchArgument(
        "trajectory_path",
        default_value="",
        description="Optional trajectory .npz path for 129-dim tracking policy.",
    )
    config_path_arg = DeclareLaunchArgument(
        "config_path",
        default_value="",
        description="Optional mimic policy YAML config path.",
    )
    default_policy_python = _default_policy_python()
    policy_process_env = _policy_runtime_env(default_policy_python)
    policy_python_arg = DeclareLaunchArgument(
        "policy_python",
        default_value=default_policy_python,
        description="Python executable used by mimic_policy backend.",
    )

    package_dir = get_package_share_directory("robo_deploy")
    workspace_root = os.path.abspath(
        os.path.join(package_dir, "..", "..", "..", "..")
    )
    bag_root_dir = os.path.join(workspace_root, "data", "sim")
    os.makedirs(bag_root_dir, exist_ok=True)
    bag_output_dir = os.path.join(
        bag_root_dir, datetime.now().strftime("%Y%m%d_%H%M%S")
    )

    mujoco_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("mujoco_simulator"),
                "launch",
                "mujoco_simulator.launch.py",
            )
        ),
        launch_arguments={
            "product": "pm01",
            "start_paused": LaunchConfiguration("start_paused"),
            "start_joy": "true",
        }.items(),
    )

    set_project_root = SetEnvironmentVariable("PROJECT_ROOT_DIR", workspace_root)
    set_sim_enable = SetEnvironmentVariable("SIM_ENABLE", "true")
    set_physics_enable = SetEnvironmentVariable("PHYSICS_ENABLE", "false")

    policy_script = os.path.join(
        workspace_root, "src", "deploy", "script", "ros2_deploy.py"
    )
    mimic_policy_node = ExecuteProcess(
        cmd=[
            LaunchConfiguration("policy_python"),
            policy_script,
            "--motion",
            LaunchConfiguration("motion"),
            "--policy-path",
            LaunchConfiguration("policy_path"),
            "--trajectory-path",
            LaunchConfiguration("trajectory_path"),
            "--config-path",
            LaunchConfiguration("config_path"),
        ],
        output="screen",
        emulate_tty=True,
        env=policy_process_env,
    )

    rosbag_record = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-a", "-o", bag_output_dir],
        output="screen",
        condition=IfCondition(LaunchConfiguration("record_bag")),
    )

    return LaunchDescription(
        [
            set_project_root,
            set_sim_enable,
            set_physics_enable,
            start_paused_arg,
            record_bag_arg,
            motion_arg,
            policy_path_arg,
            trajectory_path_arg,
            config_path_arg,
            policy_python_arg,
            mujoco_launch,
            mimic_policy_node,
            rosbag_record,
        ]
    )
