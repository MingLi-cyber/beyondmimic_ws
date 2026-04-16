# PM01 MuJoCo 运行说明

这份文档只覆盖当前仓库里基于 [pm01_mujoco_play.py](/home/dex/beyondmimic_ws/motion_tracking_controller/scripts/pm01_mujoco_play.py) 的 PM01 MuJoCo 播放流程，不依赖 `legged_control2` 控制器栈。

适用范围：

- `PM01`
- 本地 `policy.onnx`
- 本地 `motion.npz`
- MuJoCo 可视化或 headless 回放

不覆盖：

- `real.launch.py`
- `motion_tracking_controller` 的 ROS 控制器链
- WandB 下载和部署

## 1. 依赖环境

当前推荐环境：

```bash
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate mujocoros
```

这个环境里需要至少有：

- `mujoco`
- `onnxruntime`
- `numpy`
- `pyyaml`

## 2. 入口脚本

当前 MuJoCo 播放入口是：

- [pm01_mujoco_play.py](/home/dex/beyondmimic_ws/motion_tracking_controller/scripts/pm01_mujoco_play.py)

这个脚本负责：

- 读取 YAML 配置
- 加载 PM01 MuJoCo XML
- 加载 `policy.onnx`
- 加载 `motion_file` 的首帧作为初始参考
- 在 MuJoCo 中显示真实机器人和参考 ghost 机器人
- 用 50Hz 控制频率驱动策略

## 3. 配置文件

当前配置目录：

- [fight.yaml](/home/dex/beyondmimic_ws/motion_tracking_controller/config/pm01/mujoco_play/fight.yaml)
- [walk.yaml](/home/dex/beyondmimic_ws/motion_tracking_controller/config/pm01/mujoco_play/walk.yaml)

### 3.1 `fight.yaml`

用于搏击动作回放，典型命令：

```bash
cd /home/dex/beyondmimic_ws
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate mujocoros

python motion_tracking_controller/scripts/pm01_mujoco_play.py \
  --config motion_tracking_controller/config/pm01/mujoco_play/fight.yaml
```

### 3.2 `walk.yaml`

用于 walking 动作回放，典型命令：

```bash
cd /home/dex/beyondmimic_ws
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate mujocoros

python motion_tracking_controller/scripts/pm01_mujoco_play.py \
  --config motion_tracking_controller/config/pm01/mujoco_play/walk.yaml
```

### 3.3 Headless 模式

不打开 MuJoCo 窗口：

```bash
python motion_tracking_controller/scripts/pm01_mujoco_play.py \
  --config motion_tracking_controller/config/pm01/mujoco_play/fight.yaml \
  --headless
```

### 3.4 覆盖单个参数

例如只改仿真时长：

```bash
python motion_tracking_controller/scripts/pm01_mujoco_play.py \
  --config motion_tracking_controller/config/pm01/mujoco_play/walk.yaml \
  --sim-duration 10
```

可覆盖参数有：

- `--sim-duration`
- `--warmup-duration`
- `--control-hz`
- `--warmup-bias-threshold`
- `--reference-yaw-offset-deg`
- `--headless`

## 4. YAML 参数说明

### 4.1 路径参数

- `xml_path`
  - MuJoCo 机器人 XML
  - 当前默认指向 PM01 的 `pm_v2.xml`

- `policy_path`
  - 导出的 ONNX 策略路径
  - 例如 `motion_tracking_controller/policy/pm01/fight/policy.onnx`

- `motion_file`
  - 用于初始参考对齐的 `npz`
  - 例如 `whole_body_tracking/motions/fight_ready_pm01.npz`

### 4.2 时序参数

- `control_hz`
  - 控制频率
  - 当前应与训练端对齐为 `50Hz`
  - MuJoCo `dt=0.002` 时，对应 `decimation=10`

- `sim_duration`
  - 总播放时长，单位秒

- `warmup_duration`
  - 初始 PD 插值时长，单位秒

- `startup_reference_hold_duration`
  - warmup 结束后，继续保持参考首帧的时长，单位秒
  - 作用是避免一切换到 policy 就出现明显跳变

### 4.3 初始姿态和参考对齐

- `warmup_target`
  - 当前支持：
    - `reference_first_frame`
    - `default_joint_pos`
  - 推荐使用 `reference_first_frame`

- `reference_yaw_offset_deg`
  - 对参考轨迹整体施加固定 yaw 修正
  - 用来消除 MuJoCo 朝向和 IsaacLab 参考坐标系之间的固定偏差

- `reference_z_offset`
  - 对参考轨迹整体施加高度修正
  - 主要用于处理脚轻微陷地的问题
  - 当前 `walk.yaml` 里已经给了一个小的正偏置

### 4.4 控制参数

- `default_joint_pos`
  - MuJoCo 侧的默认关节姿态
  - 用于 action 解码基准和 warmup 目标的一部分

- `kp`
  - 各关节位置刚度

- `kd`
  - 各关节阻尼

- `action_scale`
  - ONNX `action` 到目标关节角的缩放系数

### 4.5 平滑参数

- `target_lowpass_alpha`
  - 对 policy 解码后的 `target_pos` 做一阶低通滤波
  - 范围：
    - `1.0` 表示不过滤
    - 越小越平滑，但响应越慢

经验上：

- `fight` 建议先用 `0.1 ~ 0.2`
- `walk` 建议先用 `0.2 ~ 0.3`

## 5. 当前脚本的功能

当前 [pm01_mujoco_play.py](/home/dex/beyondmimic_ws/motion_tracking_controller/scripts/pm01_mujoco_play.py) 已经实现：

- 真实机器人 + 参考 ghost 同时显示
- 初始 root pose 对齐到 `motion_file` 首帧
- 初始关节姿态对齐到 `motion_file` 首帧
- warmup 后保持首帧一小段时间
- policy 目标低通滤波
- 启动相机自动对准机器人
- `reset` 后相机重新对准

## 6. 典型命令

### 6.1 Fight 可视化

```bash
cd /home/dex/beyondmimic_ws
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate mujocoros

python motion_tracking_controller/scripts/pm01_mujoco_play.py \
  --config motion_tracking_controller/config/pm01/mujoco_play/fight.yaml
```

### 6.2 Walk 可视化

```bash
cd /home/dex/beyondmimic_ws
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate mujocoros

python motion_tracking_controller/scripts/pm01_mujoco_play.py \
  --config motion_tracking_controller/config/pm01/mujoco_play/walk.yaml
```

### 6.3 Fight 无窗口短测

```bash
python motion_tracking_controller/scripts/pm01_mujoco_play.py \
  --config motion_tracking_controller/config/pm01/mujoco_play/fight.yaml \
  --headless \
  --sim-duration 0.1
```

## 7. 运行流程

当前 MuJoCo 播放的实际流程如下：

1. 激活 `mujocoros` 环境。
2. 执行 `pm01_mujoco_play.py`，并传入对应的 YAML 配置。
3. 脚本读取：
   - `xml_path`
   - `policy_path`
   - `motion_file`
   - `kp/kd/action_scale`
   - `control_hz`
   - `reference_yaw_offset_deg`
   - `reference_z_offset`
4. 加载 MuJoCo 模型，并动态追加一个 ghost 参考机器人。
5. 加载 `motion_file` 的第 0 帧：
   - root pose
   - joint pose
6. 对参考首帧做 yaw 和 z 修正。
7. 把真实机器人 base 对齐到参考首帧 root。
8. 用 warmup 把真实机器人关节插值到参考首帧姿态。
9. warmup 结束后，再保持参考首帧一小段时间。
10. 进入 policy 阶段：
    - 以 `50Hz` 更新 policy
    - 用 `action_scale` 解码目标关节角
    - 对目标做低通滤波
    - 用 PD 在 MuJoCo 中驱动真实机器人
11. 同时 ghost 机器人持续显示参考轨迹。
12. 如果按 `r` 重置，会重新执行一次同样的流程。

## 8. 当前建议

- `fight` 先用 `fight.yaml`
- `walk` 先用 `walk.yaml`
- 如果动作切换太跳，优先调：
  - `target_lowpass_alpha`
  - `startup_reference_hold_duration`
- 如果参考轨迹穿地，优先调：
  - `reference_z_offset`
- 如果参考和机器人朝向固定偏 90 度，优先调：
  - `reference_yaw_offset_deg`
