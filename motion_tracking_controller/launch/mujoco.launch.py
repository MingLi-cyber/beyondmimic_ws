import os
import tempfile
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetLaunchConfiguration,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

WORKSPACE_ROOT = Path("/home/dex/beyondmimic_ws")
PM01_URDF_CANDIDATES = (
    WORKSPACE_ROOT / "pm01_native_sdk" / "assets" / "resource" / "robot" / "pm01_edu" / "urdf" / "serial_pm01_edu.urdf",
    WORKSPACE_ROOT / "GMR" / "assets" / "engineai_pm01" / "urdf" / "serial_pm_v2.urdf",
)
PM01_MJCF_CANDIDATES = (
    WORKSPACE_ROOT / "GMR" / "assets" / "engineai_pm01" / "pm_v2.xml",
    Path("/home/dex/engineai_ros2_workspace-community/src/simulation/mujoco/assets/resource/pm_v2.xml"),
)
CONFIG_ROOT = WORKSPACE_ROOT / "motion_tracking_controller" / "config"


def parse_float_list(raw_value: str) -> list[float]:
    raw_value = raw_value.strip()
    if raw_value.startswith("[") and raw_value.endswith("]"):
        raw_value = raw_value[1:-1]
    if not raw_value:
        return []
    return [float(value.strip()) for value in raw_value.split(",") if value.strip()]


def resolve_pm01_description_path(raw_path: str) -> Path:
    if raw_path:
        candidate = Path(os.path.abspath(os.path.expanduser(os.path.expandvars(raw_path))))
        if not candidate.is_file():
            raise FileNotFoundError(f"PM01 description not found: {candidate}")
        return candidate

    for candidate in PM01_URDF_CANDIDATES:
        if candidate.is_file():
            return candidate

    candidates = "\n".join(str(path) for path in PM01_URDF_CANDIDATES)
    raise FileNotFoundError(
        "No default PM01 description file was found. Checked:\n"
        f"{candidates}\n"
        "Pass pm01_description_path:=/abs/path/to/pm01_robot.urdf if your PM01 description lives elsewhere."
    )


def resolve_pm01_mjcf_path() -> Path:
    for candidate in PM01_MJCF_CANDIDATES:
        if candidate.is_file():
            return candidate
    candidates = "\n".join(str(path) for path in PM01_MJCF_CANDIDATES)
    raise FileNotFoundError(
        "No default PM01 MJCF file was found. Checked:\n"
        f"{candidates}\n"
        "Update PM01_MJCF_CANDIDATES in mujoco.launch.py or place PM01 MJCF in one of these locations."
    )


def get_controller_config_path(robot_type: str) -> Path:
    config_path = CONFIG_ROOT / robot_type / "controllers.yaml"
    if not config_path.is_file():
        raise FileNotFoundError(f"Controller config not found: {config_path}")
    return config_path


def set_nested_value(data: dict, dotted_key: str, value) -> None:
    node = data
    parts = dotted_key.split(".")
    for key in parts[:-1]:
        node = node.setdefault(key, {})
    node[parts[-1]] = value


def generate_temp_config(config_path: Path, kv_pairs: list[tuple[str, object]]) -> Path:
    with config_path.open("r", encoding="utf-8") as f:
        config = yaml.safe_load(f)
    for dotted_key, value in kv_pairs:
        set_nested_value(config, dotted_key, value)
    fd, temp_path = tempfile.mkstemp(prefix=f"{config_path.stem}_", suffix=".yaml")
    os.close(fd)
    with open(temp_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(config, f, sort_keys=False)
    return Path(temp_path)


def get_controller_names(config_path: Path) -> list[str]:
    with config_path.open("r", encoding="utf-8") as f:
        config = yaml.safe_load(f)
    params = config["controller_manager"]["ros__parameters"]
    return [name for name, value in params.items() if isinstance(value, dict) and "type" in value]


def control_spawner(controller_names: list[str], param_file, inactive: bool = False) -> list[Node]:
    actions = []
    for name in controller_names:
        args = [name, "--controller-manager", "/controller_manager", "--param-file", param_file]
        if inactive:
            args.append("--inactive")
        actions.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=args,
                output="screen",
            )
        )
    return actions


def setup_controllers(context):
    robot_type_value = LaunchConfiguration("robot_type").perform(context)
    policy_path_value = LaunchConfiguration("policy_path").perform(context)
    wandb_path_value = LaunchConfiguration("wandb_path").perform(context)
    start_step_value = LaunchConfiguration("start_step").perform(context)
    ext_pos_corr = LaunchConfiguration("ext_pos_corr").perform(context)
    standby_target_value = LaunchConfiguration("standby_target").perform(context)

    if not policy_path_value and wandb_path_value:
        raise RuntimeError(
            "wandb_path is not supported in the standalone MuJoCo launch path. Pass a local policy_path instead."
        )

    kv_pairs: list[tuple[str, object]] = []
    if policy_path_value:
        abs_path = os.path.abspath(os.path.expanduser(os.path.expandvars(policy_path_value)))
        kv_pairs.append(("walking_controller.policy.path", abs_path))
    if start_step_value:
        kv_pairs.append(("walking_controller.motion.start_step", start_step_value))
    if standby_target_value:
        standby_target = parse_float_list(standby_target_value)
        if robot_type_value == "pm01" and len(standby_target) != 24:
            raise ValueError(f"PM01 standby_target must contain 24 joint values, got {len(standby_target)}")
        kv_pairs.append(("standby_controller.default_position", standby_target))
    if ext_pos_corr.lower() in ["true", "1", "yes"]:
        kv_pairs.append(("state_estimator.estimation.contact.height_sensor_noise", 1e10))
        kv_pairs.append(("state_estimator.estimation.position.topic", "/mid360"))

    controllers_config_path = get_controller_config_path(robot_type_value)
    temp_controllers_config_path = generate_temp_config(controllers_config_path, kv_pairs)

    set_controllers_yaml = SetLaunchConfiguration(
        name="controllers_yaml",
        value=temp_controllers_config_path,
    )

    all_controllers = get_controller_names(controllers_config_path)
    if robot_type_value == "pm01":
        active_list = ["state_estimator", "standby_controller"]
    else:
        active_list = ["state_estimator", "walking_controller"]
    inactive_list = [c for c in all_controllers if c not in active_list]

    param_file = LaunchConfiguration("controllers_yaml")
    active_spawner = control_spawner(active_list, param_file=param_file)
    inactive_spawner = control_spawner(inactive_list, inactive=True, param_file=param_file)

    return [set_controllers_yaml, *active_spawner, *inactive_spawner]


def setup_simulator(context):
    robot_type_value = LaunchConfiguration("robot_type").perform(context)
    robot_type = LaunchConfiguration("robot_type")
    network_interface = LaunchConfiguration("network_interface")
    pm01_description_path = LaunchConfiguration("pm01_description_path")

    if robot_type_value == "pm01":
        description_path = resolve_pm01_description_path(pm01_description_path.perform(context))
        mjcf_path = resolve_pm01_mjcf_path()
        robot_description = {"robot_description": description_path.read_text()}
        simulator_parameters = [
            {
                "model_path": mjcf_path.as_posix(),
                "model_file": mjcf_path.as_posix(),
                "physics_plugins": ["mujoco_ros2_control::MujocoRos2ControlPlugin"],
                "use_sim_time": True,
            },
            robot_description,
            LaunchConfiguration("controllers_yaml"),
        ]
        teleop_action = None
    else:
        urdf_name = PythonExpression(["'g1' if '", robot_type, "' == 'g1' else 'sdk1'"])
        robot_description_command = Command(
            [
                PathJoinSubstitution([FindExecutable(name="xacro")]),
                " ",
                PathJoinSubstitution([FindPackageShare("unitree_description"), "urdf", urdf_name, "robot.xacro"]),
                " ",
                "robot_type:=",
                robot_type,
                " ",
                "simulation:=",
                "mujoco",
                " ",
                "network_interface:=",
                network_interface,
            ]
        )
        robot_description = {"robot_description": robot_description_command}
        simulator_parameters = [
            {
                "model_package": "unitree_description",
                "model_file": PythonExpression(["'/mjcf/", robot_type, ".xml'"]),
                "physics_plugins": ["mujoco_ros2_control::MujocoRos2ControlPlugin"],
                "use_sim_time": True,
            },
            robot_description,
            LaunchConfiguration("controllers_yaml"),
        ]
        teleop = PathJoinSubstitution([FindPackageShare("unitree_bringup"), "launch", "teleop.launch.py"])
        teleop_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(teleop),
            launch_arguments={"robot_type": robot_type}.items(),
        )

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"publish_frequency": 500.0, "use_sim_time": True}],
    )

    mujoco_simulator = Node(
        package="mujoco_sim_ros2",
        executable="mujoco_sim",
        parameters=simulator_parameters,
        output="screen",
    )

    actions = [mujoco_simulator, node_robot_state_publisher]
    if teleop_action is not None:
        actions.append(teleop_action)
    return actions


def generate_launch_description():
    controllers_opaque_func = OpaqueFunction(function=setup_controllers)
    simulator_opaque_func = OpaqueFunction(function=setup_simulator)

    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_type", default_value="g1"),
            DeclareLaunchArgument("network_interface", default_value=""),
            DeclareLaunchArgument(
                "pm01_description_path",
                default_value="",
                description="Optional absolute path to a PM01 URDF/xacro-compatible robot_description source.",
            ),
            DeclareLaunchArgument(
                "policy_path",
                default_value="",
                description="Absolute or ~-expanded path for walking_controller.policy.path",
            ),
            DeclareLaunchArgument(
                "start_step",
                default_value="0",
                description="Integer start step for walking_controller.motion.start_step",
            ),
            DeclareLaunchArgument(
                "ext_pos_corr",
                default_value="false",
                description="Enable external position correction",
            ),
            DeclareLaunchArgument(
                "wandb_path",
                default_value="",
                description="W&B run path to download ONNX from (used when policy_path is empty)",
            ),
            DeclareLaunchArgument(
                "standby_target",
                default_value="",
                description="Comma-separated 24-dim PM01 joint target used to override standby_controller.default_position.",
            ),
            controllers_opaque_func,
            simulator_opaque_func,
        ]
    )
