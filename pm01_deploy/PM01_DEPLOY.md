# PM01 Fight 策略仿真与部署

对照 `motion_tracking_controller/scripts/pm01_mujoco_play.py` 的推理逻辑，适配 fight 策略的 MuJoCo 仿真与 ROS2 真机部署。

## 工程结构

```
beyondmimic_ws/
├── assets/
│   ├── robots/pm01/              ← PM01 机器人模型 (pm_v2.xml, URDF, meshes)
│   ├── environments/             ← 场景 ground/chari
│   ├── motions/fight_pm01.npz    ← 参考轨迹
│   └── policies/fight/
│       ├── policy.pt             ← PyTorch 策略 (仿真)
│       └── policy.onnx           ← ONNX 策略 (真机)
├── pm01_deploy/                  ← 部署包
│   ├── script/deploy_mujoco_fight.py   ← MuJoCo 仿真脚本
│   ├── src/pm01_fight_deploy.cpp/hpp   ← C++ 真机推理节点
│   ├── config/fight_mujoco.yaml        ← 仿真配置
│   └── config/fight_real.yaml          ← 真机配置
├── interface_protocol/           ← ROS2 消息定义
└── motion_tracking_controller/   ← 参考：控制器 + fight.yaml
```

## 关节顺序

MuJoCo XML 使用关节名称顺序（`PM01_JOINT_NAMES`），策略/NPZ 使用 IsaacLab articulation order（`PM01_POLICY_JOINT_NAMES`）：

```
XML (MuJoCo):                               Policy (NPZ/ONNX):
 0  J00_HIP_PITCH_L                         0  J00_HIP_PITCH_L
 1  J01_HIP_ROLL_L                          1  J06_HIP_PITCH_R
 2  J02_HIP_YAW_L                           2  J12_WAIST_YAW
 3  J03_KNEE_PITCH_L                        3  J01_HIP_ROLL_L
 4  J04_ANKLE_PITCH_L                       4  J07_HIP_ROLL_R
 5  J05_ANKLE_ROLL_L                        5  J13_SHOULDER_PITCH_L
 6  J06_HIP_PITCH_R                         6  J18_SHOULDER_PITCH_R
 7  J07_HIP_ROLL_R                          7  J23_HEAD_YAW
 8  J08_HIP_YAW_R                           8  J02_HIP_YAW_L
 9  J09_KNEE_PITCH_R                        9  J08_HIP_YAW_R
10  J10_ANKLE_PITCH_R                      10  J14_SHOULDER_ROLL_L
11  J11_ANKLE_ROLL_R                       11  J19_SHOULDER_ROLL_R
12  J12_WAIST_YAW                          12  J03_KNEE_PITCH_L
13  J13_SHOULDER_PITCH_L                   13  J09_KNEE_PITCH_R
14  J14_SHOULDER_ROLL_L                    14  J15_SHOULDER_YAW_L
15  J15_SHOULDER_YAW_L                     15  J20_SHOULDER_YAW_R
16  J16_ELBOW_PITCH_L                      16  J04_ANKLE_PITCH_L
17  J17_ELBOW_YAW_L                        17  J10_ANKLE_PITCH_R
18  J18_SHOULDER_PITCH_R                   18  J16_ELBOW_PITCH_L
19  J19_SHOULDER_ROLL_R                    19  J21_ELBOW_PITCH_R
20  J20_SHOULDER_YAW_R                     20  J05_ANKLE_ROLL_L
21  J21_ELBOW_PITCH_R                      21  J11_ANKLE_ROLL_R
22  J22_ELBOW_YAW_R                        22  J17_ELBOW_YAW_L
23  J23_HEAD_YAW                           23  J22_ELBOW_YAW_R
```

```python
POLICY_TO_XML = [0, 6, 12, 1, 7, 13, 18, 23, 2, 8, 14, 19, 3, 9, 15, 20, 4, 10, 16, 21, 5, 11, 17, 22]
XML_TO_POLICY = [0, 3, 8, 12, 16, 20, 1, 4, 9, 13, 17, 21, 2, 5, 10, 14, 18, 22, 6, 11, 15, 19, 23, 7]
```

- NPZ `joint_pos`/`joint_vel` → 策略顺序
- YAML `default_joint_pos`/`action_scale`/`kp`/`kd` → XML 顺序
- 推理时：XML 顺序数据用 `POLICY_TO_XML` 重排为策略顺序输入观测；策略输出用 `POLICY_TO_XML` 写回 XML 顺序的目标关节角

## 观测空间（129 维，无 state estimation）

与 `pm01_mujoco_play.py` 的 `build_observation()` 一致，去掉了 `motion_anchor_pos_b` (3) 和 `base_lin_vel` (3)：

| 索引 | 名称 | 维度 | 来源 | 顺序 |
|------|------|------|------|------|
| 0:24 | ref_joint_pos | 24 | npz | policy |
| 24:48 | ref_joint_vel | 24 | npz | policy |
| 48:54 | motion_anchor_ori_b | 6 | robot_rot.T @ ref_rot, 取前两列 | — |
| 54:57 | base_ang_vel | 3 | qvel[3:6] (world-frame) | — |
| 57:81 | joint_pos_rel | 24 | qpos[7:31][POLICY_TO_XML] − default_joint_pos_policy | policy |
| 81:105 | joint_vel | 24 | qvel[6:30][POLICY_TO_XML] | policy |
| 105:129 | last_action | 24 | 上一帧策略输出 | policy |

## 动作解码

```
target_policy = default_joint_pos_policy + action_scale_policy × action
target_xml[POLICY_TO_XML] = target_policy
```

其中 `default_joint_pos_policy = default_joint_pos[POLICY_TO_XML]`，`action_scale_policy = action_scale[POLICY_TO_XML]`。

## 仿真

### 环境

```bash
conda create -n pm01_sim python=3.11 -y
conda activate pm01_sim
conda install -y -c conda-forge mujoco numpy pyyaml
pip install torch --index-url https://download.pytorch.org/whl/cpu
# macOS 上确保 conda env python 在 PATH 最前面:
export PATH="$(conda info --base)/envs/pm01_sim/bin:$PATH"
```

### 运行

```bash
cd beyondmimic_ws
mjpython pm01_deploy/script/deploy_mujoco_fight.py \
  --config_file pm01_deploy/config/fight_mujoco.yaml
```

> macOS 必须用 `mjpython`；Linux 用 `python3` 即可。

脚本行为：
1. 加载 MuJoCo 模型 + PyTorch 策略 + NPZ 参考轨迹
2. 首帧将机器人 root pose 和关节对齐到参考首帧
3. 每 50Hz 组装 129 维观测 → 策略推理 → 解码动作 → PD 控制
4. 按 `r` 重置

## 真机部署

### 导出 ONNX

```python
import torch

full = torch.jit.load("assets/policies/fight/policy.pt")
actor = full.actor
actor.eval()

torch.onnx.export(
    actor, torch.randn(1, 129),
    "assets/policies/fight/policy.onnx",
    input_names=["obs"], output_names=["action"],
    dynamic_axes={"obs": {0: "batch"}, "action": {0: "batch"}},
    opset_version=11, dynamo=False,
)
```

### 编译

```bash
cd beyondmimic_ws
colcon build --packages-select interface_protocol pm01_deploy \
  --base-paths pm01_deploy interface_protocol
source install/setup.sh
```

### 运行

```bash
ros2 run pm01_deploy pm01_fight_deploy pm01_deploy/config/fight_real.yaml
```

节点订阅 `/hardware/imu_info` 和 `/hardware/joint_state`，以 50Hz 推理并发布 `/hardware/joint_command`。动作播放完毕自动退出。

### 安全提示

动作播放完毕后节点退出，若末帧使机器人失稳可能摔倒。测试时需有人值守，建议先在仿真中验证。

## 配置参数

`fight_mujoco.yaml` 和 `fight_real.yaml` 中的 `default_joint_pos`、`action_scale`、`kp`、`kd` 均直接取自 `motion_tracking_controller/config/pm01/mujoco_play/fight.yaml`，排列为 XML 顺序。

## 文件对照

| 文件 | 角色 |
|------|------|
| `pm01_deploy/script/deploy_mujoco_fight.py` | 仿真入口，逻辑对齐 `pm01_mujoco_play.py` |
| `pm01_deploy/src/pm01_fight_deploy.cpp` | 真机推理节点，ONNX Runtime |
| `pm01_deploy/config/fight_mujoco.yaml` | 仿真配置，参数来自 `motion_tracking_controller/fight.yaml` |
| `pm01_deploy/config/fight_real.yaml` | 真机配置 |
| `assets/robots/pm01/` | 机器人模型 (XML+URDF+STL) |
| `assets/motions/fight_pm01.npz` | 参考轨迹 |
| `assets/policies/fight/policy.pt` | 训练导出策略 (PyTorch) |
| `assets/policies/fight/policy.onnx` | ONNX 策略 (由 .pt 导出) |
| `interface_protocol/` | ROS2 消息包 (ImuInfo, JointState, JointCommand) |
