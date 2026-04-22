from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import (
    get_package_share_directory,
    PackageNotFoundError,
)


def _default_joy_backend():
    try:
        get_package_share_directory("joy")
        return "joy", "joy_node"
    except PackageNotFoundError:
        return "joy_linux", "joy_linux_node"


def generate_launch_description():
    default_pkg, default_exe = _default_joy_backend()

    use_game_controller_arg = DeclareLaunchArgument(
        "use_game_controller",
        default_value="false",
        description="Use game_controller_node when the controller supports SDL mapping.",
    )
    joy_package_arg = DeclareLaunchArgument(
        "joy_package",
        default_value=default_pkg,
        description="Joystick ROS package: joy | joy_linux (auto-detected by default).",
    )
    joy_executable_arg = DeclareLaunchArgument(
        "joy_executable",
        default_value=default_exe,
        description="Joystick executable: joy_node | joy_linux_node (auto-detected by default).",
    )
    device_name_arg = DeclareLaunchArgument(
        "device_name",
        default_value="", # Xbox Series X Controller
        description="Exact joystick device name. Empty means rely on device_id.",
    )
    device_id_arg = DeclareLaunchArgument(
        "device_id",
        default_value="0",
        description="Joystick device index used when device_name is empty.",
    )
    deadzone_arg = DeclareLaunchArgument(
        "deadzone",
        default_value="0.05",
        description="Joystick deadzone.",
    )
    autorepeat_rate_arg = DeclareLaunchArgument(
        "autorepeat_rate",
        default_value="20.0",
        description="Joystick autorepeat rate.",
    )

    common_parameters = [
        {
            "device_name": LaunchConfiguration("device_name"),
            "device_id": LaunchConfiguration("device_id"),
            "deadzone": LaunchConfiguration("deadzone"),
            "autorepeat_rate": LaunchConfiguration("autorepeat_rate"),
            "sticky_buttons": False,
            "coalesce_interval_ms": 1,
        }
    ]

    game_controller_node = Node(
        package="joy",
        executable="game_controller_node",
        name="joy_input",
        output="screen",
        emulate_tty=True,
        parameters=common_parameters,
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration("use_game_controller"),
                    "' == 'true' and '",
                    LaunchConfiguration("joy_package"),
                    "' == 'joy'",
                ]
            )
        ),
    )

    joy_node = Node(
        package=LaunchConfiguration("joy_package"),
        executable=LaunchConfiguration("joy_executable"),
        name="joy_input",
        output="screen",
        emulate_tty=True,
        parameters=common_parameters,
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration("use_game_controller"),
                    "' != 'true' or '",
                    LaunchConfiguration("joy_package"),
                    "' != 'joy'",
                ]
            )
        ),
    )

    return LaunchDescription(
        [
            use_game_controller_arg,
            joy_package_arg,
            joy_executable_arg,
            device_name_arg,
            device_id_arg,
            deadzone_arg,
            autorepeat_rate_arg,
            game_controller_node,
            joy_node,
        ]
    )
