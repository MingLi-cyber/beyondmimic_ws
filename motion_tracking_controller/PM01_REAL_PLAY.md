# PM01 真机部署与运行说明（`pm01_real_play.py`）

本文档对应当前主路径：

- 真机入口脚本：[pm01_real_play.py](/home/dex/beyondmimic_ws/motion_tracking_controller/scripts/pm01_real_play.py)
- Warmup 节点：[pm01_real_warmup.py](/home/dex/beyondmimic_ws/motion_tracking_controller/scripts/pm01_real_warmup.py)
- Launch 文件：[real.launch.py](/home/dex/beyondmimic_ws/motion_tracking_controller/launch/real.launch.py)
- MuJoCo Launch 文件：[mujoco.launch.py](/home/dex/beyondmimic_ws/motion_tracking_controller/launch/mujoco.launch.py)
- 默认配置：[walk_wse.yaml](/home/dex/beyondmimic_ws/motion_tracking_controller/config/pm01/real_play/walk_wse.yaml)
- MuJoCo 等价验证配置：[walk_wse_mujoco.yaml](/home/dex/beyondmimic_ws/motion_tracking_controller/config/pm01/real_play/walk_wse_mujoco.yaml)

`pm01_native_sdk` 已外置到同级工程：

- `/home/dex/beyondmimic_ws/pm01_native_sdk`

## 1. 依赖与前提

1. 已安装 ROS2 Humble，并能使用 `ros2` 命令。
2. 已有 `motion_tracking_controller` 工作区并可 `source install/setup.bash`。
3. Python 依赖可用：
   - `numpy`
   - `pyyaml`
   - `rclpy`
   - `controller_manager_msgs`
   - `sensor_msgs`
   - `trajectory_msgs`
   - `std_msgs`
4. 你需要一份 PM01 可用的 `robot_description`（包含 `ros2_control`）。  
   当前脚本会优先尝试：
   - `/home/dex/beyondmimic_ws/pm01_native_sdk/assets/resource/robot/pm01_edu/urdf/serial_pm01_edu.urdf`
   - `/home/dex/beyondmimic_ws/GMR/assets/engineai_pm01/urdf/serial_pm_v2.urdf`

## 2. 配置文件说明

常用配置文件：

- 真机：[walk_wse.yaml](/home/dex/beyondmimic_ws/motion_tracking_controller/config/pm01/real_play/walk_wse.yaml)
- MuJoCo 等价验证：[walk_wse_mujoco.yaml](/home/dex/beyondmimic_ws/motion_tracking_controller/config/pm01/real_play/walk_wse_mujoco.yaml)

关键字段：

- `policy_path`：ONNX 策略路径。
- `motion_file`：参考轨迹 `.npz`，用于读取首帧关节目标。
- `launch_file`：可以是 `motion_tracking_controller/launch/real.launch.py`（真机）或 `motion_tracking_controller/launch/mujoco.launch.py`（仿真）。
- `start_step`：注入到 `walking_controller.motion.start_step`。
- `warmup_duration`：插值时长。
- `warmup_hold_duration`：插值结束保持时长。
- `warmup_bias_threshold`：`|q_init - q_goal|` 超阈值仅告警，不阻止执行。
- `warmup_command_topic`：Warmup 发布话题。为空时只监控，不发布命令。
- `warmup_command_type`：`joint_state` / `float64_multi_array` / `joint_trajectory`。

## 3. 运行命令

先进入工作区并加载环境：

```bash
cd /home/dex/beyondmimic_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

先在 MuJoCo 跑控制栈等价验证：

```bash
python motion_tracking_controller/scripts/pm01_real_play.py \
  --config motion_tracking_controller/config/pm01/real_play/walk_wse_mujoco.yaml
```

MuJoCo 阶段建议通过门槛：

1. 能收到完整 24 关节 `/joint_states`。
2. `pm01_real_warmup.py` 正常退出（退出码 0）。
3. `switch_controller` 成功切换到 `walking_controller`。
4. 切换后稳定运行 30 秒以上无异常退出。

然后再切回真机配置：

```bash
python motion_tracking_controller/scripts/pm01_real_play.py \
  --config motion_tracking_controller/config/pm01/real_play/walk_wse.yaml
```

常用覆盖参数：

```bash
python motion_tracking_controller/scripts/pm01_real_play.py \
  --config motion_tracking_controller/config/pm01/real_play/walk_wse.yaml \
  --policy-path /abs/path/to/policy.onnx \
  --motion-file /abs/path/to/motion.npz \
  --start-step 0 \
  --warmup-duration 2.0
```

## 4. 代码执行流程

`pm01_real_play.py` 的流程是：

1. 读取 YAML，校验 `policy_path`、`motion_file`、`launch_file`。
2. 从 `motion.npz` 读取首帧 `joint_pos`，映射到 PM01 MuJoCo 顺序，得到 `q_goal`。
3. 启动 `launch_file`，显式传入：
   - `robot_type:=pm01`
   - `policy_path:=...`
   - `start_step:=...`
   - `standby_target:=...`
4. 订阅 `/joint_states`，等待完整 24 关节状态。
5. 对 `|q_init-q_goal|` 做阈值检查，仅告警。
6. 启动 `pm01_real_warmup.py`：
   - 若配置了 `warmup_command_topic`，按 `50Hz` 发布 quintic 插值目标；
   - 若未配置，则仅监控 warmup 时间窗和收敛误差。
7. warmup 结束后，调用 `controller_manager/switch_controller`：
   - 激活 `walking_controller`
   - 关闭 `standby_controller`
8. 进入 walking_controller 运行阶段，直到你停止进程或 launch 退出。

## 5. Warmup 节点单独测试

先看帮助：

```bash
python motion_tracking_controller/scripts/pm01_real_warmup.py --help
```

示例（发布 `JointState` 目标）：

```bash
python motion_tracking_controller/scripts/pm01_real_warmup.py \
  --joint-state-topic /joint_states \
  --command-topic /pm01/warmup_target \
  --command-type joint_state \
  --joint-names J00_HIP_PITCH_L,J01_HIP_ROLL_L,J02_HIP_YAW_L,J03_KNEE_PITCH_L,J04_ANKLE_PITCH_L,J05_ANKLE_ROLL_L,J06_HIP_PITCH_R,J07_HIP_ROLL_R,J08_HIP_YAW_R,J09_KNEE_PITCH_R,J10_ANKLE_PITCH_R,J11_ANKLE_ROLL_R,J12_WAIST_YAW,J13_SHOULDER_PITCH_L,J14_SHOULDER_ROLL_L,J15_SHOULDER_YAW_L,J16_ELBOW_PITCH_L,J17_ELBOW_YAW_L,J18_SHOULDER_PITCH_R,J19_SHOULDER_ROLL_R,J20_SHOULDER_YAW_R,J21_ELBOW_PITCH_R,J22_ELBOW_YAW_R,J23_HEAD_YAW \
  --target 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0 \
  --control-hz 50 \
  --duration 2.0 \
  --hold-duration 0.2
```

## 6. Launch 参数契约

`pm01_real_play.py` 依赖 launch 文件支持这几个参数（`real.launch.py` / `mujoco.launch.py`）：

- `robot_type`（必须是 `pm01`）
- `policy_path`
- `start_step`
- `standby_target`
- `pm01_description_path`（可选，建议显式给绝对路径）
- `network_interface`（可选；MuJoCo 路径下会被忽略）

快速检查 launch 参数：

```bash
ros2 launch /home/dex/beyondmimic_ws/motion_tracking_controller/launch/real.launch.py --show-args
```

```bash
ros2 launch /home/dex/beyondmimic_ws/motion_tracking_controller/launch/mujoco.launch.py --show-args
```

## 7. 常见问题

1. 报 `robot_description` 或 `ros2_control` 相关提示/错误。  
   处理：MuJoCo 等价验证阶段，如果只是 `pm01_real_play.py` 的 `<ros2_control>` 文本告警可先继续；真机阶段必须给 `pm01_description_path` 指定一份包含 `ros2_control` 的 PM01 URDF/xacro。

2. 等不到 `/joint_states`。  
   处理：确认硬件链路和 `controller_manager` 已正常启动；检查 `joint_state_topic` 是否匹配。

3. warmup 没有真正驱动关节。  
   处理：当前默认 `warmup_command_topic` 为空，属于监控模式；要真实发布目标，请在 YAML 配置 `warmup_command_topic` 和 `warmup_command_type`，并确保控制链路订阅该话题。

4. 切换控制器失败。  
   处理：确认 `controller_manager_name` 正确，且 `standby_controller`、`walking_controller` 在同一个 controller_manager 下注册。

## 8. 环境补齐与一键验收

如果你在 MuJoCo 等价验证阶段遇到 `controller_manager` / `controller_manager_msgs` 缺失，先安装：

```bash
sudo apt update
sudo apt install -y \
  ros-humble-controller-manager \
  ros-humble-controller-manager-msgs \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers
```

建议在 `mujocoros` 环境运行验收脚本：

```bash
cd /home/dex/beyondmimic_ws
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate mujocoros

motion_tracking_controller/scripts/pm01_sim2real_gate.sh \
  motion_tracking_controller/config/pm01/real_play/walk_wse_mujoco.yaml \
  45
```

脚本会自动检查：

1. Python 依赖（`rclpy/controller_manager_msgs/sensor_msgs/...`）。
2. ROS 包存在（`controller_manager`、`controller_manager_msgs`）。
3. `mujoco.launch.py` 参数契约包含 `standby_target`。
4. `pm01_real_play.py` 日志是否包含：
   - 对齐 joint state 的日志；
   - warmup 未报子进程失败；
   - `switch_controller` 成功切换；
   - 运行达到 `timeout`（默认 45s）作为稳定性门槛。
