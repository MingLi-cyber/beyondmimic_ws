# CLAUDE.md

This file provides guidance to Claude Code when working with code in this repository.

## Project Overview

PM01 BeyondMimic Tracking — 从视频到真机部署的完整人形机器人动作模仿 (motion imitation) 训练链路。

Pipeline: `GVHMR → GMR → CSV → NPZ → Train → Play → Deploy`

## Directory Structure

```
beyondmimic_ws/
├── GVHMR/                    # 视频→人体运动恢复
├── GMR/                      # 人体运动→机器人运动重定向 (IK)
├── whole_body_tracking/      # Isaac Lab RL 训练环境
├── deploy/                   # ROS2 真机/仿真部署脚本
├── engineai_ros2_workspace/  # PM01 ROS2 接口 (协议/仿真器/示例)
├── assets/
│   ├── motions/              # 训练用 NPZ 参考动作
│   ├── policies/fight/       # 搏击策略 (policy.pt / policy.onnx)
│   ├── policies/fight_lm/    # Fight_LM 策略
│   ├── robots/pm01/          # PM01 MuJoCo 模型
│   └── environments/         # 仿真场景
└── docs/                     # 问题记录与参考文档
```

## Conda Environments

| 环境 | 用途 |
|------|------|
| `gvhmr` | GVHMR demo 推理 |
| `gmr` | GMR 运动重定向 |
| `env_isaaclab` | whole_body_tracking 训练/回放 |

## Key Paths

- GVHMR: `/home/dex/beyondmimic_ws/GVHMR`
- GMR: `/home/dex/beyondmimic_ws/GMR`
- whole_body_tracking: `/home/dex/beyondmimic_ws/whole_body_tracking`
- deploy: `/home/dex/beyondmimic_ws/deploy`
- ROS2 workspace: `/home/dex/beyondmimic_ws/engineai_ros2_workspace`
- Training assets: `/home/dex/beyondmimic_ws/assets/motions/`
- Policy output: `/home/dex/beyondmimic_ws/assets/policies/fight/` (fight_lm: `assets/policies/fight_lm/`)

## Common Workflows

### 完整训练链路

```bash
# 1. GVHMR: 视频 → hmr4d_results.pt
cd GVHMR && conda activate gvhmr
python tools/demo/demo.py --video <video.mp4> -s

# 2. GMR: pt → pkl
cd GMR && conda activate gmr
python scripts/gvhmr_to_robot.py --gvhmr_pred_file <path.pt> --robot engineai_pm01 --motion_fps 30 --save_path <output.pkl>

# 3. GMR: pkl → csv
python scripts/batch_gmr_pkl_to_csv.py --folder <pkl_dir>

# 4. whole_body_tracking: csv → npz (输出到 assets/motions/)
cd ../whole_body_tracking && conda activate env_isaaclab
python scripts/csv_to_npz.py --robot pm01 --input_file <csv> --input_fps 30 --output_name <name> --headless

# 5. Smoke test
timeout 180s python scripts/rsl_rl/train.py --task Tracking-Flat-PM01-Fight-v0 --motion_file ../assets/motions/<name>.npz --num_envs 1 --max_iterations 5 --headless

# 6. 正式训练
python scripts/rsl_rl/train.py --task Tracking-Flat-PM01-Fight-v0 --motion_file ../assets/motions/<name>.npz --headless --num_envs 4096 --max_iterations 80000

# 7. 回放 (自动导出 policy.pt 到 assets/policies/)
python scripts/rsl_rl/play.py --task Tracking-Flat-PM01-Fight-v0 --num_envs 1 --motion_file ../assets/motions/<name>.npz

# 8. 部署 (仿真或真机)
source /opt/ros/humble/setup.bash   # 必须先 source 系统 ROS2 (提供 rclpy), 再 source workspace
source ../engineai_ros2_workspace/install/setup.bash
cd ../deploy && python3 ros2_deploy_fight_mimic.py
```

### MuJoCo 仿真

```bash
cd engineai_ros2_workspace
./scripts/build_nodes.sh sim
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mujoco_simulator mujoco_simulator.launch.py
```

### LAFAN1 BVH → PM01 (跳过 GVHMR)

```bash
cd GMR && conda activate gmr
python scripts/bvh_to_robot.py --bvh_file assets/lafan1/<file>.bvh --format lafan1 --robot engineai_pm01 --save_path motions/engineai_pm01/<name>.pkl
```

## Available PM01 Tasks

- `Tracking-Flat-PM01-v0` — Wander 标准版本
- `Tracking-Flat-PM01-Wander-Push-Robust-v0` — Wander 推挤鲁棒
- `Tracking-Flat-PM01-Fight-v0` — 搏击推挤鲁棒（主要训练任务）
- `Tracking-Flat-PM01-Dance-v0` — Dance 推挤鲁棒
- `Tracking-Flat-PM01-Fight_LM-v0` — Fight_LM 推挤鲁棒
- `Tracking-Flat-PM01-Low-Freq-v0` — 低控制频率
- `Tracking-Flat-PM01-Wo-State-Estimation-v0` — 弱观测

## Key Design Decisions

### 参考轨迹嵌入 policy.pt

部署时参考轨迹不从 NPZ 读取，而是通过 `policy.forward(zero_obs, time_step)` 从 policy.pt 内部获取。导出时 (exporter.py) 将完整参考轨迹以 tensor buffer 嵌入模型，一个 policy.pt = 网络权重 + 参考轨迹，消除版本错配风险。NPZ 仅用于获取总帧数。

### Yaw 对齐

部署脚本首次对齐时记录参考和真机的初始 yaw，后续每帧将两者各自的初始 yaw 扣除后计算本体坐标系下的相对朝向，使策略不依赖绝对世界朝向。

### 动作解码

训练时关节顺序 (policy 顺序) ≠ ROS 消息顺序。部署脚本通过 `POLICY_TO_ROS` / `ROS_TO_POLICY` 索引映射做双向转换：
`target_ros = (default_joint_pos + action_scale × action)[ROS_TO_POLICY]`

### Fight_LM 弱参考跟踪策略

当参考动作 (pkl) 质量不佳时，强行跟踪每个关节位置会导致不稳定姿态。Fight_LM 改为"锚点跟随 + 四肢自主"策略：

- **奖励层面**: body 跟踪权重减半 (1.5→0.5)，anchor 权重提升 (0.7→1.0)，body 奖励的 Gaussian std 翻倍增大容忍度
- **观测层面**: command (目标关节位置/速度) 加 ±0.02rad 均匀噪声，策略看到的是轻微模糊化的参考目标，降低对精确关节角度的依赖
- **正则化**: action_rate_l2 惩罚加大 (-0.03→-0.08)，鼓励平滑自主运动
- **终止**: anchor_pos 阈值放宽 (0.15→0.20)，给策略更多探索空间

核心思想：参考轨迹提供"往哪走"的意图 (anchor)，但"怎么走" (关节协调) 由策略通过 stability 反馈自己学。

## CSV → NPZ 修正参数

`csv_to_npz.py` 支持高度和旋转修正：
- `--z_offset` : 高度修正 (m)，正值降低机器人
- `--roll_offset` : Roll 修正 (deg)
- `--pitch_offset` : Pitch 修正 (deg)

动作与地面高度差较大时优先用 `--z_offset` 回调。

## Git Workflow

- Remote: `bm` → `git@192.168.3.16:liming/beyondmimic_ws.git`
- 本机改代码 → `git push bm main`，仿真机 `git pull bm main`
- 不进入仓库: `*.pt/pth/pkl/onnx`, GVHMR checkpoints, wandb/outputs
- 当前 tag: `pm01-fight-deploy-v1.0`
