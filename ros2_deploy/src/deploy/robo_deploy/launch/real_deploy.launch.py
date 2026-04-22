import os
import sys
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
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


def generate_launch_description():
    record_bag_arg = DeclareLaunchArgument(
        "record_bag",
        default_value="false",
        description="Record all ROS topics while running the real robot deploy stack.",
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
    policy_python_arg = DeclareLaunchArgument(
        "policy_python",
        default_value=default_policy_python,
        description="Python executable used by mimic_policy backend.",
    )

    package_dir = get_package_share_directory("robo_deploy")
    workspace_root = os.path.abspath(
        os.path.join(package_dir, "..", "..", "..", "..")
    )
    bag_root_dir = os.path.join(workspace_root, "data", "real")
    os.makedirs(bag_root_dir, exist_ok=True)
    bag_output_dir = os.path.join(
        bag_root_dir, datetime.now().strftime("%Y%m%d_%H%M%S")
    )

    set_project_root = SetEnvironmentVariable("PROJECT_ROOT_DIR", workspace_root)
    set_sim_enable = SetEnvironmentVariable("SIM_ENABLE", "false")
    set_physics_enable = SetEnvironmentVariable("PHYSICS_ENABLE", "true")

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
            "--disable-joy-fsm",
            "--auto-start-policy",
            "--auto-return-pd-stand",
        ],
        output="screen",
        emulate_tty=True,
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
            record_bag_arg,
            motion_arg,
            policy_path_arg,
            trajectory_path_arg,
            config_path_arg,
            policy_python_arg,
            mimic_policy_node,
            rosbag_record,
        ]
    )
