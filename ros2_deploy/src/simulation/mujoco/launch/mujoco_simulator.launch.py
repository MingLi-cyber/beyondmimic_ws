from launch import LaunchDescription
from launch.actions import (
    SetEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    PathJoinSubstitution,
    EnvironmentVariable,
    LaunchConfiguration,
)
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
import platform


def _detect_third_party_arch_dir():
    machine = platform.machine().lower()
    if machine.startswith("arm") or machine.startswith("aarch64"):
        return "arm64"
    return "x86"


def generate_launch_description():
    # Declare launch arguments
    product_arg = DeclareLaunchArgument(
        "product",
        default_value="pm01",
        description="Name of the product/robot to simulate (matches config file name)",
    )
    start_paused_arg = DeclareLaunchArgument(
        "start_paused",
        default_value="true",
        description="Whether MuJoCo starts in paused state",
    )
    start_joy_arg = DeclareLaunchArgument(
        "start_joy",
        default_value="true",
        description="Whether to start the joystick input launch alongside MuJoCo.",
    )

    # Get package directory
    package_dir = get_package_share_directory("mujoco_simulator")

    # Prefer third_party from current workspace when launching from colcon install layout.
    # install/mujoco_simulator/share/mujoco_simulator -> install/.. -> workspace root
    workspace_root = os.path.abspath(
        os.path.join(package_dir, "..", "..", "..", "..")
    )
    third_party_dir = os.path.join(
        workspace_root, "third_party", _detect_third_party_arch_dir()
    )

    mujoco_prefix = os.getenv(
        "DEXFORCE_ROBOTICS_THIRD_PARTY", os.path.join(third_party_dir, "mujoco")
    )
    yamlcpp_prefix = os.path.join(third_party_dir, "yaml-cpp")

    # Collect library paths for dependencies
    ld_lib_candidates = [
        os.path.join(mujoco_prefix, "lib"),
        os.path.join(yamlcpp_prefix, "lib"),
        "/opt/ros/humble/lib",
    ]
    ld_lib_paths = [p for p in ld_lib_candidates if os.path.isdir(p)]
    ld_library_path_prefix = ":".join(ld_lib_paths) + ":"

    # Create environment variables
    env_vars = [
        SetEnvironmentVariable("PRODUCT", LaunchConfiguration("product")),
        SetEnvironmentVariable(
            "MUJOCO_ASSETS_PATH", PathJoinSubstitution([package_dir, "assets"])
        ),
        SetEnvironmentVariable("DEXFORCE_ROBOTICS_THIRD_PARTY", mujoco_prefix),
        SetEnvironmentVariable(
            "LD_LIBRARY_PATH",
            [
                ld_library_path_prefix,
                EnvironmentVariable(name="LD_LIBRARY_PATH", default_value=""),
            ],
        ),
    ]

    joy_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_dir, "launch", "joy_input.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("start_joy")),
    )

    # Define MuJoCo simulator node
    mujoco_node = Node(
        package="mujoco_simulator",
        executable="mujoco_simulator",
        name="mujoco_simulator",
        output="screen",
        emulate_tty=True,
        parameters=[
            {"use_sim_time": True},
            {"start_paused": LaunchConfiguration("start_paused")},
        ],
    )

    # Return launch description
    return LaunchDescription(
        [
            product_arg,
            start_paused_arg,
            start_joy_arg,
            *env_vars,
            joy_launch,
            mujoco_node,
        ]
    )
