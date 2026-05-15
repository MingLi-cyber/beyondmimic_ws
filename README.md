# PM01 BeyondMimic Tracking 训练与部署手册

## 1. 文档用途

这份文档只面向 PM01 的 BeyondMimic tracking 训练链路，覆盖两种常见起点：

- 从单目视频开始：GVHMR -> GMR -> CSV -> NPZ -> train -> play -> deploy
- 从已有 PM01 CSV 开始：CSV -> NPZ -> train -> play -> deploy

默认工作区路径如下：

- GVHMR：`/home/dex/beyondmimic_ws/GVHMR`
- GMR：`/home/dex/beyondmimic_ws/GMR`
- whole_body_tracking：`/home/dex/beyondmimic_ws/whole_body_tracking`
- deploy：`/home/dex/beyondmimic_ws/deploy`

当前已经可用的 PM01 任务名有：

- `Tracking-Flat-PM01-v0`（标准版本，推荐第一版基线）
- `Tracking-Flat-PM01-Wo-State-Estimation-v0`（弱观测版本）
- `Tracking-Flat-PM01-Low-Freq-v0`（低控制频率版本）
- `Tracking-Flat-PM01-Fight-v0`（搏击版本）
- `Tracking-Flat-PM01-Dance-v0`（舞蹈版本）
- `Tracking-Flat-PM01-Fight2-v0`（Fight2 版本）

## 2. 环境前提

建议把三段流程放在三个 conda 环境里：

- `gvhmr`：运行 GVHMR
- `gmr`：运行 GMR
- `env_isaaclab`：运行 whole_body_tracking

默认假设：

- GVHMR 已能正常输出 `hmr4d_results.pt`
- GMR 已能正常加载 `engineai_pm01`
- whole_body_tracking 已正确安装并能启动 Isaac Lab / Isaac Sim

## 3. 路线选择

如果你已经有 PM01 对应的 CSV，可以直接跳到第 6 节。
如果你只有原始视频，按下面完整链路执行：

1. GMR 把 `hmr4d_results.pt` 重定向为 PM01 pkl
2. GMR 把 pkl 转成 BeyondMimic 使用的 csv
3. whole_body_tracking 把 csv 转成训练和回放使用的 npz
4. 先做一次带 timeout 的 smoke test
5. 再跑正式训练和回放验证
6. 部署策略到真机或仿真

## 4. 第一步：GVHMR 从视频生成人体动作

先进入 GVHMR 并激活环境：

```bash
cd /home/dex/beyondmimic_ws/GVHMR
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate gvhmr
```

示例命令：

```bash
python /home/dex/beyondmimic_ws/GVHMR/tools/demo/demo.py \
  --video /home/dex/beyondmimic_ws/GVHMR/docs/example_video/fight.mp4 \
  -s
```

运行成功后，典型输出文件位于：

- `/home/dex/beyondmimic_ws/GVHMR/outputs/demo/fight/hmr4d_results.pt`

如果你用的是自己的视频，`outputs/demo/<视频名>/hmr4d_results.pt` 里的 `<视频名>` 会随输入视频名变化。

## 5. 第二步：GMR 把 GVHMR 输出重定向到 PM01

进入 GMR 并激活环境：

```bash
cd /home/dex/beyondmimic_ws/GMR
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate gmr
```

### 5.1 使用 LAFAN1 的 BVH 重定向到 PM01

如果你已经准备好了原始 LAFAN1 的 bvh 文件，也可以直接从 LAFAN1 -> PM01 开始，不经过 GVHMR。

当前本地 LAFAN1 数据目录约定为：

- `/home/dex/beyondmimic_ws/GMR/assets/lafan1`

例如其中一个动作文件可以是：

- `/home/dex/beyondmimic_ws/GMR/assets/lafan1/walk1_subject1.bvh`

对应的 PM01 IK 配置文件是：

- `/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/ik_configs/bvh_lafan1_to_pm01.json`

单个 bvh 重定向到 PM01 的命令：

```bash
cd /home/dex/beyondmimic_ws/GMR
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate gmr

python /home/dex/beyondmimic_ws/GMR/scripts/bvh_to_robot.py \
  --bvh_file /home/dex/beyondmimic_ws/GMR/assets/lafan1/fight1_subject2.bvh \
  --format lafan1 \
  --robot engineai_pm01 \
  --save_path /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/fight1_subject2.pkl
```

### 5.2 使用 GVHMR 重定向到 PM01

把 GVHMR 的输出转成 PM01 pkl：

```bash
python /home/dex/beyondmimic_ws/GMR/scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file /home/dex/beyondmimic_ws/GVHMR/outputs/demo/fight/hmr4d_results.pt \
  --robot engineai_pm01 \
  --motion_fps 30 \
  --ground \
  --save_path /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/fight_pm01.pkl
```

如果你希望同时录制 MuJoCo 预览视频，可以加 `--record_video`。

**重要**: 建议始终加 `--ground`，它用中值滤波提取盆骨 Z 的缓慢漂移并移除，同时保留快速的跳跃等动态。

如果已有 CSV 需要修正，无需重跑 GMR：
```bash
cd /home/dex/beyondmimic_ws/GMR && conda run -n gmr python scripts/ground_csv.py \
  --input_file motions/engineai_pm01/csv/fight2.csv
```

这一步的核心产物通常是：

- `/home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/fight_pm01.pkl`

### 5.3 批量把 GMR 的 pkl 转成 CSV

BeyondMimic 训练前还需要 csv。执行：

```bash
python /home/dex/beyondmimic_ws/GMR/scripts/batch_gmr_pkl_to_csv.py \
  --folder /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01
```

执行后会在同目录下生成：

- `/home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/csv/fight_pm01.csv`

如果该目录下有多个 `.pkl`，脚本会批量导出到同一个 `csv/` 子目录。

## 6. 第三步：把 PM01 CSV 转成训练用 NPZ

这一步开始进入 whole_body_tracking：

```bash
cd /home/dex/beyondmimic_ws/whole_body_tracking
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate env_isaaclab
```

利用 Motion Editor https://k-h-huang.github.io/Motion_Editor/ 编辑动作，生成 CSV 后转换 NPZ。标准命令：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/csv_to_npz.py \
  --robot pm01 \
  --input_file /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/csv/fight_pm01.csv \
  --input_fps 30 \
  --output_fps 30 \
  --output_name fight_pm01 \
  --headless
```

当前脚本的输出文件会保存到：

- `/home/dex/beyondmimic_ws/assets/motions/fight_pm01.npz`

注意：有些时候生成的动作与地面会有高度差，会导致训练失败，需要回调：

```bash
python scripts/csv_to_npz.py \
  --robot pm01 \
  --input_file /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/csv/wander_pm01.csv \
  --input_fps 30 \
  --output_name wander_pm01 \
  --z_offset 4.5 \
  --headless
```

已知 `z_offset` 参考值（Isaac Sim 中观察调优）：

| motion | z_offset | 说明 |
|--------|----------|------|
| wander_pm01 | 4.5 | |
| dance_refined_pm01 | -4.12 | dance 姿态接近直立，需大幅上抬机器人 |

### 6.1 `--input_fps` 与动作速度

CSV 文件只存帧数据，不带时间戳。`csv_to_npz.py` 的 `MotionLoader` 通过 `input_fps` 反推每帧的时间点，再做插值均匀采样到 `output_fps`：

```
duration     = (帧数 - 1) / input_fps        ← "这个动作持续了多久"
times        = arange(0, duration, 1/output_fps)  ← 在时间轴上均匀布点
output_frames = len(times)                       ← 每个点从 CSV 中插值取一帧
```

关键在这里：CSV 里有多少帧数据是固定的，但 **时长** 由 `input_fps` 决定。`input_fps` 报得越高，脚本算出的 `duration` 越短，同样的帧数据被压缩到更短时间里，采样点数变少，动作就加速了——本质是缩放时间轴，不动数据。

**`input_fps` 报高 → 时长算短 → 动作加速。报低 → 时长算长 → 动作减速。**
`output_fps` 只控制插值平滑度，不影响速度。

以 dance_pm01.csv（30 FPS, 1078 帧）为例：

| 倍速 | `--input_fps` | 时长 | 命名 |
|------|---------------|------|------|
| 0.5× | 15 | 71.8s | `dance_pm01_x0.5` |
| 0.75× | 22.5 | 47.9s | `dance_pm01_x0.75` |
| **1×** | **30** | **35.9s** | `dance_pm01` |
| 1.5× | 45 | 23.9s | `dance_pm01_x1.5` |
| 2× | 60 | 18.0s | `dance_pm01_x2` |

命令示例（1.5× 加速）：
```bash
python scripts/csv_to_npz.py \
  --robot pm01 \
  --input_file .../csv/dance_pm01.csv \
  --input_fps 45 \
  --output_fps 50 \
  --output_name dance_pm01_x1.5 \
  --headless
```

### 6.2 当前脚本行为说明

`csv_to_npz.py` 当前会在成功保存 npz 后继续保持 Isaac Sim 运行，不会自动退出。

如果你只是想做一次性转换，有两种方式：

1. 看到终端出现 `Local file saved to: ...` 后，手动 Ctrl+C
2. 直接用 timeout 包一层：

```bash
timeout 120s python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/csv_to_npz.py \
  --robot pm01 \
  --input_file /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/csv/fight_ready.csv \
  --input_fps 30 \
  --output_name fight_ready_pm01 \
  --headless
```

## 7. 第四步：确认产物

确认动作文件已经生成：

```bash
ls -lh /home/dex/beyondmimic_ws/assets/motions/fight_pm01.npz
```

如果这一步文件不存在，后面的训练会直接报 `Motion file not found`。

## 8. 第五步：先做一次 smoke test

正式训练前，建议先跑一个短时间、低环境数、小迭代数的启动检查。

推荐命令：

Fight：
```bash
timeout 180s python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Fight-v0 \
  --motion_file /home/dex/beyondmimic_ws/assets/motions/fight_pm01.npz \
  --num_envs 1 \
  --max_iterations 5 \
  --headless
```

Fight2：
```bash
timeout 180s python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Fight2-v0 \
  --motion_file /home/dex/beyondmimic_ws/assets/motions/fight2_pm01.npz \
  --num_envs 1 \
  --max_iterations 5 \
  --headless
```

说明：

- 这里的 timeout 只用于确认训练链路能否正常启动
- `--num_envs 1` 是为了降低显存和启动成本
- `--max_iterations 5` 不是有效训练，只是 smoke test
- 如果进程被 timeout 终止，不代表失败，只要中间没有核心报错即可

## 9. 第六步：正式训练

确认 smoke test 没问题后，再启动正式训练。

带日志记录：

### Fight 训练

```bash
./start_isaac.sh lm_ws 6779
cd workspace
conda activate isaaclab-300b
cd beyondmimic_ws/whole_body_tracking

python scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Fight-v0 \
  --motion_file assets/motions/fight_pm01.npz \
  --headless \
  --logger wandb \
  --log_project_name pm01_fighting \
  --run_name fight_pm01 \
  --device cuda:1 \
  --num_envs 4096 \
  --max_iterations 80000
```

### Fight2 训练

```bash
python scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Fight2-v0 \
  --motion_file assets/motions/fight2_pm01.npz \
  --headless \
  --logger wandb \
  --log_project_name pm01_mimic \
  --run_name fight2_pm01 \
  --device cuda:1 \
  --num_envs 8192 \
  --max_iterations 80000
```

参数说明：

- `--task Tracking-Flat-PM01-Fight-v0`：PM01 搏击专用平地配置
- `--motion_file assets/motions/fight_pm01.npz`：本地参考动作文件，不会去 WandB 拉动作
- `--headless`：无窗口运行 Isaac Sim
- `--logger wandb`：训练日志写到 Weights & Biases
- `--log_project_name pm01_fighting`：W&B 项目名
- `--run_name fight_pm01`：这次 run 的名字
- `--device cuda:1`：使用第 2 块 GPU
- `--num_envs 4096`：并行仿真环境数量
- `--max_iterations 80000`：最大训练迭代数

### 9.0 参数配置

以当前 `PM01FightEnvCfg` 为准，配置里实际分三块。

#### 观测

policy 观测（继承自 TrackingEnvCfg）：

| 观测项 | 描述 | 噪声 |
|---|---|---|
| command | 当前参考动作指令 | — |
| motion_anchor_pos_b | anchor body 相对本体坐标系的位置 | U[-0.25, 0.25] |
| motion_anchor_ori_b | anchor body 相对本体坐标系的朝向 | U[-0.05, 0.05] |
| base_lin_vel | 基座线速度 | U[-0.5, 0.5] |
| base_ang_vel | 基座角速度 | U[-0.2, 0.2] |
| joint_pos | 关节位置 | U[-0.01, 0.01] |
| joint_vel | 关节速度 | U[-0.5, 0.5] |
| actions | 上一步 policy 动作 | — |

critic 观测（privileged）：包含以上所有项，外加 `body_pos`、`body_ori`。

设置理由：policy 保留参考动作和本体状态是标准 tracking 训练方式；加噪让策略对真机估计误差更鲁棒；critic 用 privileged observation 提升训练稳定性。

#### 奖励

TrackingEnvCfg 基础奖励权重：

| 奖励项 | 权重 |
|---|---|
| motion_global_anchor_pos | 0.5 |
| motion_global_anchor_ori | 0.5 |
| motion_body_pos | 1.0 |
| motion_body_ori | 1.0 |
| motion_body_lin_vel | 1.0 |
| motion_body_ang_vel | 1.0 |
| action_rate_l2 | -1e-1 |
| joint_limit | -10.0 |
| undesired_contacts | -0.1 |

PM01FightEnvCfg 额外改动：

| 修改项 | 新值 | 理由 |
|---|---|---|
| action_rate_l2 | -5e-2 | 搏击动作更快更猛，避免压平上肢快速摆动 |
| undesired_contacts | -5e-2 | 减轻近身动作、上肢碰撞的惩罚 |

PM01FightLMEnvCfg 额外改动（弱参考跟踪策略）：

当参考动作 (pkl) 质量不佳时，强行跟踪每个关节位置会导致不稳定姿态。Fight2 改为"锚点跟随 + 四肢自主"：

| 修改项 | 新值 | 理由 |
|---|---|---|
| motion_global_anchor_pos | 0.7→1.0 | 加重根节点位置跟踪 |
| motion_global_anchor_ori | 0.7→1.0 | 加重根节点朝向跟踪 |
| motion_body_pos | 1.5→0.5 | body 位置权重减半，四肢不硬追 |
| motion_body_ori | 1.5→0.5 | body 朝向权重减半 |
| motion_body_lin_vel | 1.0→0.5 | 身体线速度不硬追 |
| motion_body_ang_vel | 1.0→0.5 | 身体角速度不硬追 |
| motion_body_pos.std | 0.3→0.6 | 位置误差容忍度翻倍 |
| motion_body_ori.std | 0.4→0.8 | 朝向误差容忍度翻倍 |
| action_rate_l2 | -0.03→-0.08 | 鼓励平滑自主运动 |
| anchor_pos threshold | 0.15→0.20 | 终止放宽，更多探索空间 |

核心思想：参考轨迹提供"往哪走"的意图 (anchor)，但"怎么走" (关节协调) 由策略通过 stability 反馈自己学。

#### 域随机化

继承自 TrackingEnvCfg，PM01FightEnvCfg 未修改：

- `physics_material`：static_friction (0.3, 1.6), dynamic_friction (0.3, 1.2), restitution (0.0, 0.5)
- `add_joint_default_pos`：(-0.01, 0.01)
- `base_com`：COM 扰动 x(-0.025, 0.025), y(-0.05, 0.05), z(-0.05, 0.05)
- `push_robot`：interval (1.0s, 3.0s)，覆盖 x/y/z 平移和 roll/pitch/yaw

#### 终止条件

| 条件 | 阈值 |
|---|---|
| anchor_pos | 0.35 |
| anchor_ori | 1.0 |
| ee_body_pos | 0.4 |

搏击动作里上肢、肘部、躯干变化更大，太严格会过早终止。允许接触的 body：`LINK_ANKLE_ROLL_L`、`LINK_ANKLE_ROLL_R`、`LINK_ELBOW_YAW_L`、`LINK_ELBOW_YAW_R`。

### 9.1 训练变体

低频版本：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Low-Freq-v0 \
  --motion_file /home/dex/beyondmimic_ws/assets/motions/fight_pm01.npz \
  --headless
```

无状态估计版本：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Wo-State-Estimation-v0 \
  --motion_file /home/dex/beyondmimic_ws/assets/motions/fight_pm01.npz \
  --headless
```

### 9.2 各版本区别

- `Tracking-Flat-PM01-v0`：标准版本，policy 观测最完整，最适合作为 PM01 的第一版训练基线
- `Tracking-Flat-PM01-Fight-v0`：搏击版本，高强度推挤 + 动作跟踪，终止阈值更宽松
- `Tracking-Flat-PM01-Fight2-v0`：弱参考跟踪版本，降低 body 跟踪权重 + 观测加噪 + 加大平滑惩罚。适用于参考动作质量不佳的场景，策略自主维持姿态而非死追参考关节
- `Tracking-Flat-PM01-Dance-v0`：舞蹈版本，self-collision 开启 + 密集推挤，长时间 (36s)
- `Tracking-Flat-PM01-Wo-State-Estimation-v0`：弱观测版本，去掉了 policy 中的 `motion_anchor_pos_b` 和 `base_lin_vel`，训练更难更慢
- `Tracking-Flat-PM01-Low-Freq-v0`：低控制频率版本，对 `action_rate_l2`、gamma、lam、num_steps_per_env 做了配套调整

推荐顺序：先训 v0 → 训稳后试 Fight → 参考动作差用 Fight2 → 最后试 Low-Freq / Wo-State-Estimation。

### 9.3 训练时优先调哪些参数

不建议一开始同时改很多项。更稳的顺序是：

**第一层：训练规模**（`--num_envs`、`--max_iterations`）
- 决定显存占用和样本吞吐
- smoke test 用 64，正式训练优先尝试 256 或 512

**第二层：PPO 超参**（`learning_rate`、`entropy_coef`、`num_learning_epochs`、`num_mini_batches`）
- reward 很难涨、动作发僵：先略增 `entropy_coef`
- value loss 抖得厉害：先降 `learning_rate`

**第三层：环境难度和终止条件**（`anchor_pos`、`anchor_ori`、`ee_body_pos` 阈值等）
- 机器人经常几步内结束：检查终止阈值是否太严格
- 总是被扰动打断：先减弱 `push_robot`

**第四层：奖励权重**
- 跟踪误差大但不抖：加强位置或姿态相关奖励
- 动作抖、出力乱：加重 `action_rate_l2`

**第五层：机器人控制参数**（`PM01_ACTION_SCALE`、默认关节姿态、关节 PD 参数）
- 影响面最大，最后再动

### 9.4 训练时最值得盯的指标

- `Train/mean_reward`
- `Episode_Termination/ee_body_pos`
- `Metrics/motion/error_body_pos`
- `Metrics/motion/error_body_rot`
- `Metrics/motion/error_joint_pos`
- Mean action std

判断顺序：如果 termination 很高，先调环境难度或动作尺度；如果误差很大但 termination 不高，先调 PPO 和奖励；如果误差在下降但动作很抖，先调 `action_rate_l2` 或 `learning_rate`。

## 10. 第七步：回放验证

正式训练产生 checkpoint 后，用本地 checkpoint 做回放：

Fight：
```bash
cd /home/dex/beyondmimic_ws/whole_body_tracking
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate env_isaaclab

python scripts/rsl_rl/play.py \
  --task Tracking-Flat-PM01-Fight-v0 \
  --num_envs 1 \
  --motion_file /home/dex/beyondmimic_ws/assets/motions/fight_pm01.npz
```

Fight2：
```bash
python scripts/rsl_rl/play.py \
  --task Tracking-Flat-PM01-Fight2-Play-v0 \
  --num_envs 1 \
  --motion_file /home/dex/beyondmimic_ws/assets/motions/fight2_pm01.npz
```

Play 任务会自动从 NPZ 计算回放时长（`帧数 × step_dt`），关闭所有随机化，从第一帧顺序播放动作序列直到结束。`--motion_file` 可省略，默认匹配 task 对应的 motion。

如果你要录视频，可以额外加 `--video --video_length 300`。

## 11. WandB 可选流程

这部分不是主流程，建议先把本地 `--motion_file` 跑通。

### 11.1 首次配置 WandB

1. 打开浏览器访问 WandB 并注册/登录
2. 查看 API key（右上角头像 -> 菜单查看）
3. 点击左侧 Registry -> Create registry -> 创建名为 `Motions` 的 registry

注意：`Motions` 按当前约定使用首字母大写。

### 11.2 训练时记录到 WandB

```bash
./start_isaac.sh lm_ws 6779
cd workspace
conda activate isaaclab-300b
cd beyondmimic_ws/whole_body_tracking

python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Fight-v0 \
  --motion_file /home/dex/beyondmimic_ws/assets/motions/fight_pm01.npz \
  --logger wandb \
  --log_project_name pm01_mimic \
  --run_name pm01_mimic_fight \
  --device cuda:0 \
  --num_envs 8192 \
  --max_iterations 20000
```

### 11.3 用 registry 替代本地 motion_file

如果你已经把动作文件上传到了 WandB registry：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-v0 \
  --registry_name your-org/wandb-registry-motions/fight_pm01 \
  --headless \
  --logger wandb \
  --log_project_name pm01_tracking \
  --run_name fight_pm01_v1
```

关键约束：registry 对应 artifact 内部必须包含一个文件名为 `motion.npz` 的文件。

### 11.4 用 WandB run 做回放

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/play.py \
  --task Tracking-Flat-PM01-v0 \
  --num_envs 2 \
  --wandb_path your-org/pm01_tracking/abcd1234
```

如果该 run 关联了动作 artifact，`play.py` 会自动尝试复用对应的 `motion.npz`。

## 12. 第八步：部署

训练完成后，`play.py` 回放时会自动导出 `policy.pt` 到 `assets/policies/<category>/` 目录。

### 12.1 部署文件位置

部署脚本位于：

- `/home/dex/beyondmimic_ws/deploy/mimic_deploy.py`（通过 `--mimic dance|fight|fight2` 选择动作配置）

所需文件由 `deploy/config/<name>.yaml` 指定，默认路径：

| mimic | policy.pt | motion npz |
|-------|-----------|------------|
| fight | `assets/policies/fight/policy.pt` | `assets/motions/fight_pm01.npz` |
| fight2 | `assets/policies/fight2/policy.pt` | `assets/motions/fight2_pm01.npz` |
| dance | `assets/policies/dance/policy.pt` | `assets/motions/dance_refined_pm01.npz` |

### 12.2 EngineAI ROS2 工作空间

`engineai_ros2_workspace/` 是 PM01 机器人的 ROS2 接口仓库，包含通信协议、仿真器和示例代码，是部署的基础依赖。

```
engineai_ros2_workspace/
├── src/
│   ├── interface_protocol/   # ROS2 通信协议定义（msg/srv）
│   ├── interface_example/    # 接口示例（关节控制、RL 部署等）
│   ├── simulation/mujoco/    # MuJoCo 仿真器
│   └── third_party/          # 第三方依赖库
├── scripts/
│   ├── build_nodes.sh        # 一键构建脚本
│   ├── sync_src.sh           # 同步源码到机器人板载计算机
│   └── install.sh            # 安装脚本
└── docs/
```

环境要求：Ubuntu 22.04 + ROS2 Humble，GCC >= 11, CMake >= 3.22, Python >= 3.10。

环境变量（写入 `~/.bashrc`）：

```bash
export ROS_DOMAIN_ID=69
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

构建：

```bash
cd /home/dex/beyondmimic_ws/engineai_ros2_workspace
./src/third_party/install.sh          # 首次安装第三方依赖
./scripts/build_nodes.sh sim          # 构建仿真器 + 示例
source install/setup.bash
```

详细说明见 [engineai_ros2_workspace/README.md](engineai_ros2_workspace/README.md)。

### 12.3 MuJoCo 仿真

在本地启动 PM01 MuJoCo 仿真环境：

```bash
source /opt/ros/humble/setup.bash
source /home/dex/beyondmimic_ws/engineai_ros2_workspace/install/setup.bash
conda activate ros2
ros2 launch mujoco_simulator mujoco_simulator.launch.py
```

仿真启动后，再在另一个终端运行部署脚本，策略会通过 ROS2 topic 与 MuJoCo 仿真中的 PM01 交互。

> 运行仿真时不要连接真实机器人，或在环境变量中设置 `ROS_LOCALHOST_ONLY=1`。

### 12.4 真机部署

通过机器人背部 Ethernet 接口连接（内网 192.168.0.0/24）。不要使用 USB 网卡。

部署步骤：

> **注意**：进入 PD 模式之前必须将机器人摆正（站立姿态，关节大致对齐默认位置），否则无法进入 PD-stand 模式。
![alt text](init_front.jpg)
![alt text](init_side.jpg)
![alt text](init_back.jpg)

1. 开机时，红灯闪烁，长按急停，进入idle模式
2. 遥控器LB+RB，进入passive模式。
3. 遥控器LB+A，进入 pd-stand 模式，确认机器人站稳
4. 遥控器LB+⬅️，进入关节桥接模式（joint bridge），绿灯常亮
5. 确认运动状态：
   ```bash
   ros2 topic echo /motion/motion_state
   ```
   确认输出为 `joint_bridge` 后继续
6. 运行部署脚本：
   ```bash
   source /home/dex/beyondmimic_ws/engineai_ros2_workspace/install/setup.bash
   conda activate ros2
   cd /home/dex/beyondmimic_ws/deploy
   python3 mimic_deploy.py --mimic fight
   ```

部署脚本会：

1. 加载 TorchScript policy (`policy.pt`)
2. 从参考轨迹 NPZ 读取帧数
3. 订阅 `/hardware/imu_info` 和 `/hardware/joint_state`
4. 经过 ready 插值阶段后进入 policy 推理模式
5. 发布 `JointCommand` 到 `/hardware/joint_command`

### 12.5 关键参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `--mimic` | `dance` | 动作配置名，加载 `deploy/config/<name>.yaml`（可选 dance/fight/fight2） |
| `--policy-path` | 由 config 决定 | 策略文件路径，可覆盖 YAML 默认值 |
| `--trajectory-path` | 由 config 决定 | 参考轨迹 NPZ，可覆盖 YAML 默认值 |
| `--simulation-dt` | 0.001 | 仿真/硬件步长 (s) |
| `--control-decimation` | 20 | 控制降采样 (控制周期 = dt × decimation = 0.02s = 50Hz) |
| `--ready-duration` | 3.0 | 准备阶段插值时长 (s) |
| `--start-step` | 0 | 起始运动帧索引 |
| `--auto-stop` | False | 轨迹播放完自动停止 |
| `--base-ang-vel-scale` | 1.0 | 基座角速度缩放 |
| `--joint-vel-scale` | 1.0 | 关节速度缩放 |

### 12.6 部署参数对齐

部署脚本中的 `DEFAULT_JOINT_POS_POLICY`、`ACTION_SCALE_POLICY`、`JOINT_STIFFNESS_POLICY`、`JOINT_DAMPING_POLICY` 已与训练端 `pm01.py` 对齐。训练时若修改了默认关节姿态或 action scale，需要同步更新部署脚本。

## 13. 代码同步

推荐协作方式：

- 本机负责修改代码、配置和文档
- 代码通过 `git push bm main` 同步
- 仿真机通过 `git pull bm main` 拉取更新
- 权重、数据集、`pkl/pt/npz`、训练输出只保留在本地磁盘，不进入 Git 仓库

仓库当前已经忽略以下大文件和目录：

- `*.pt`、`*.pth`、`*.pkl`、`*.npz`、`*.onnx`
- `GVHMR/inputs/checkpoints/`
- `GVHMR/train_test_dataset/`
- `outputs/`、`videos/`、`wandb/`

常用流程：

```bash
# 本机开发前检查
git status --short

# 本机提交代码和文档
git add README.md docs .gitignore
git commit -m "Update docs or code"
git push bm main

# 仿真机同步代码
cd /home/dex/beyondmimic_ws
git pull bm main
```
