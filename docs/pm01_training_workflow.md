# PM01 训练流程独立说明

## 1. 文档用途

这份文档只面向 `PM01` 的 BeyondMimic tracking 训练链路，覆盖两种常见起点：

- 从单目视频开始：`GVHMR -> GMR -> CSV -> NPZ -> train -> play`
- 从已有 `PM01 CSV` 开始：`CSV -> NPZ -> train -> play`

默认工作区路径如下：

- `GVHMR`：`/home/dex/beyondmimic_ws/GVHMR`
- `GMR`：`/home/dex/beyondmimic_ws/GMR`
- `whole_body_tracking`：`/home/dex/beyondmimic_ws/whole_body_tracking`

当前已经可用的 `PM01` 任务名有：

- `Tracking-Flat-PM01-v0`
- `Tracking-Flat-PM01-Wo-State-Estimation-v0`
- `Tracking-Flat-PM01-Low-Freq-v0`

## 2. 环境前提

建议把三段流程放在三个 conda 环境里：

- `gvhmr`：运行 `GVHMR`
- `gmr`：运行 `GMR`
- `env_isaaclab`：运行 `whole_body_tracking`

默认假设：

- `GVHMR` 已能正常输出 `hmr4d_results.pt`
- `GMR` 已能正常加载 `engineai_pm01`
- `whole_body_tracking` 已正确安装并能启动 `Isaac Lab / Isaac Sim`

## 3. 路线选择

如果你已经有 `PM01` 对应的 CSV，可以直接跳到第 6 节。  
如果你只有原始视频，按下面完整链路执行：

1. `GVHMR` 从视频恢复人体运动，生成 `hmr4d_results.pt`
2. `GMR` 把 `hmr4d_results.pt` 重定向为 `PM01 pkl`
3. `GMR` 把 `pkl` 转成 BeyondMimic 使用的 `csv`
4. `whole_body_tracking` 把 `csv` 转成训练和回放使用的 `npz`
5. 先做一次带 `timeout` 的 smoke test
6. 再跑正式训练和回放验证

## 4. 第一步：GVHMR 从视频生成人体动作

先进入 `GVHMR` 并激活环境：

```bash
cd /home/dex/beyondmimic_ws/GVHMR
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate gvhmr
```

示例命令：

```bash
python /home/dex/beyondmimic_ws/GVHMR/tools/demo/demo.py \
  --video /home/dex/beyondmimic_ws/GVHMR/docs/example_video/tennis.mp4 \
  -s
```

运行成功后，典型输出文件位于：

- `/home/dex/beyondmimic_ws/GVHMR/outputs/demo/tennis/hmr4d_results.pt`

如果你用的是自己的视频，`outputs/demo/<视频名>/hmr4d_results.pt` 里的 `<视频名>` 会随输入视频名变化。

## 5. 第二步：GMR 把 GVHMR 输出重定向到 PM01

进入 `GMR` 并激活环境：

```bash
cd /home/dex/beyondmimic_ws/GMR
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate gmr
```

把 `GVHMR` 的输出转成 `PM01 pkl`：

```bash
python /home/dex/beyondmimic_ws/GMR/scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file /home/dex/beyondmimic_ws/GVHMR/outputs/demo/tennis/hmr4d_results.pt \
  --robot engineai_pm01 \
  --motion_fps 30 \
  --save_path /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/walk_pm01.pkl
```

如果你希望同时录制 MuJoCo 预览视频，可以加：

```bash
--record_video
```

这一步的核心产物通常是：

- `/home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/walk_pm01.pkl`

### 5.1 批量把 GMR 的 pkl 转成 CSV

`BeyondMimic` 训练前还需要 `csv`。执行：

```bash
python /home/dex/beyondmimic_ws/GMR/scripts/batch_gmr_pkl_to_csv.py \
  --folder /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01
```

执行后会在同目录下生成：

- `/home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/csv/walk_pm01.csv`

如果该目录下有多个 `.pkl`，脚本会批量导出到同一个 `csv/` 子目录。

### 5.2 使用 LAFAN1 的 BVH 重定向到 PM01

如果你已经准备好了原始 `LAFAN1` 的 `bvh` 文件，也可以直接从 `LAFAN1 -> PM01` 开始，不经过 `GVHMR`。

当前本地 `LAFAN1` 数据目录约定为：

- `/home/dex/beyondmimic_ws/GMR/assets/lafan1`

例如其中一个动作文件可以是：

- `/home/dex/beyondmimic_ws/GMR/assets/lafan1/walk1_subject1.bvh`

对应的 `PM01` IK 配置文件是：

- `/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/ik_configs/bvh_lafan1_to_pm01.json`

单个 `bvh` 重定向到 `PM01` 的命令可写成：

```bash
cd /home/dex/beyondmimic_ws/GMR
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate gmr

python /home/dex/beyondmimic_ws/GMR/scripts/bvh_to_robot.py \
  --bvh_file /home/dex/beyondmimic_ws/GMR/assets/lafan1/walk1_subject1.bvh \
  --format lafan1 \
  --robot engineai_pm01 \
  --save_path /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/walk1_subject1.pkl
```

转换完成后，再继续执行：

```bash
python /home/dex/beyondmimic_ws/GMR/scripts/batch_gmr_pkl_to_csv.py \
  --folder /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01
```

随后得到的 `csv` 会位于：

- `/home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/csv/walk1_subject1.csv`

再进入第 6 节，继续执行 `csv -> npz -> train -> play` 即可。

## 6. 第三步：把 PM01 CSV 转成训练用 NPZ

这一步开始进入 `whole_body_tracking`：

```bash
cd /home/dex/beyondmimic_ws/whole_body_tracking
source /home/dex/miniconda3/etc/profile.d/conda.sh
conda activate env_isaaclab
```

如果你已经有现成的 `PM01 CSV`，也可以从这一步直接开始。

标准命令：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/csv_to_npz.py \
  --robot pm01 \
  --input_file /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/csv/walk_pm01.csv \
  --input_fps 30 \
  --output_name walk_pm01 \
  --headless
```

当前脚本的输出文件会保存到：

- `/home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz`

### 6.1 当前脚本行为说明

`csv_to_npz.py` 当前会在成功保存 `npz` 后继续保持 `Isaac Sim` 运行，不会自动退出。

如果你只是想做一次性转换，有两种方式：

1. 看到终端出现 `Local file saved to: ...` 后，手动 `Ctrl+C`
2. 直接用 `timeout` 包一层

例如：

```bash
timeout 120s python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/csv_to_npz.py \
  --robot pm01 \
  --input_file /home/dex/beyondmimic_ws/GMR/motions/engineai_pm01/csv/walk_pm01.csv \
  --input_fps 30 \
  --output_name walk_pm01 \
  --headless
```

## 7. 第四步：确认产物

确认动作文件已经生成：

```bash
ls -lh /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz
```

如果这一步文件不存在，后面的训练会直接报：

```text
Motion file not found
```

## 8. 第五步：先做一次 smoke test

正式训练前，建议先跑一个短时间、低环境数、小迭代数的启动检查。

推荐命令：

```bash
timeout 180s python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-v0 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz \
  --num_envs 64 \
  --max_iterations 5 \
  --headless
```

说明：

- 这里的 `timeout` 只用于确认训练链路能否正常启动
- `--num_envs 64` 是为了降低显存和启动成本
- `--max_iterations 5` 不是有效训练，只是 smoke test
- 如果进程被 `timeout` 终止，不代表失败，只要中间没有核心报错即可

## 9. 第六步：正式训练

确认 smoke test 没问题后，再启动正式训练。

最小命令：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-v0 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz \
  --headless
```

如果要带日志记录，推荐：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-v0 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz \
  --headless \
  --logger wandb \
  --log_project_name pm01_tracking \
  --run_name walk_pm01_v1
```

### 9.1 训练变体

低频版本：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Low-Freq-v0 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz \
  --headless
```

无状态估计版本：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Wo-State-Estimation-v0 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz \
  --headless
```

### 9.2 三个版本有什么区别

`Tracking-Flat-PM01-v0`

- 标准版本
- policy 观测最完整
- 既看参考动作，也看机器人自身状态
- 最适合作为 `PM01` 的第一版训练基线

`Tracking-Flat-PM01-Wo-State-Estimation-v0`

- 弱观测版本
- 去掉了 policy 中的 `motion_anchor_pos_b` 和 `base_lin_vel`
- 更接近部分状态估计缺失的部署场景
- 训练通常更难、更慢，不建议作为第一版入口

`Tracking-Flat-PM01-Low-Freq-v0`

- 低控制频率版本
- 动作更新更慢
- 同时对 `action_rate_l2`、`gamma`、`lam`、`num_steps_per_env` 做了配套调整
- 更适合模拟后续部署频率受限的情况，但 tracking 精度通常比标准版更难做好

推荐顺序：

1. 先训 `Tracking-Flat-PM01-v0`
2. 训稳后再试 `Tracking-Flat-PM01-Low-Freq-v0`
3. 最后再试 `Tracking-Flat-PM01-Wo-State-Estimation-v0`

### 9.3 训练时优先调哪些参数

不建议一开始同时改很多项。更稳的顺序是：先调训练规模，再调 PPO，再调环境难度，最后才动机器人控制参数。

第一层：训练规模

- `--num_envs`
- `--max_iterations`

为什么先调：

- `--num_envs` 决定显存占用和样本吞吐
- `--max_iterations` 决定你是在做 smoke test 还是正式训练
- 对 tracking 任务来说，环境数太小通常会让训练收敛慢、波动大

建议：

- smoke test 用 `64`
- 正式训练优先尝试 `256` 或 `512`
- 以“不爆显存且启动稳定”为准

第二层：PPO 超参

- `learning_rate`
- `entropy_coef`
- `num_learning_epochs`
- `num_mini_batches`

为什么先看这几个：

- `learning_rate` 直接影响训练是否稳定
- `entropy_coef` 直接影响探索强弱
- 其余两个决定每轮更新强度

经验判断：

- reward 很难涨、动作发僵：先略增 `entropy_coef`
- value loss 或 surrogate loss 抖得很厉害：先降 `learning_rate`
- 训练稳定但进展太慢：再考虑增加 `num_learning_epochs`

第三层：环境难度和终止条件

- `anchor_pos` threshold
- `anchor_ori` threshold
- `ee_body_pos` threshold
- `push_robot` 扰动范围
- startup randomization 幅度

为什么这层很重要：

- 很多“训不起来”并不是 PPO 不行，而是环境太难或太早终止
- 如果机器人经常在几步内结束，策略几乎学不到稳定行为

经验判断：

- `Episode_Termination/ee_body_pos` 很高：先检查动作尺度、终止阈值是否太严格
- 总是被扰动打断：先减弱 `push_robot`
- 一开始就很难站稳：先减小 randomization

第四层：奖励权重

- `motion_body_pos`
- `motion_body_ori`
- `motion_body_lin_vel`
- `motion_body_ang_vel`
- `action_rate_l2`
- `joint_limit`
- `undesired_contacts`

为什么放在后面：

- 奖励决定“想学成什么样”
- 但如果前面训练规模、PPO、终止条件都没稳住，直接改奖励往往很难判断效果

经验判断：

- 跟踪误差大但不怎么抖：先加强位置或姿态相关奖励
- 动作抖、出力乱：先加重 `action_rate_l2`
- 总是碰撞或姿态奇怪：再提高 `undesired_contacts` 或 `joint_limit`

第五层：机器人控制参数

- `PM01_ACTION_SCALE`
- 默认关节姿态
- 关节 PD 参数

为什么最后再动：

- 这类参数一改，等于整个控制系统都在变
- 影响面比 PPO 或奖励更大
- `action scale` 太大容易直接把训练打爆，太小又会跟不上动作

### 9.4 训练时最值得盯的指标

建议优先观察：

- `Train/mean_reward`
- `Episode_Termination/ee_body_pos`
- `Metrics/motion/error_body_pos`
- `Metrics/motion/error_body_rot`
- `Metrics/motion/error_joint_pos`
- `Mean action std`

一个实用判断顺序：

- 如果 termination 很高，先调环境难度或动作尺度
- 如果 termination 不高但误差一直很大，先调 PPO 和奖励
- 如果误差在下降但动作很抖，先调 `action_rate_l2` 或 `learning_rate`

### 9.5 PM01FightFlatEnvCfg 的观测、奖励、随机化与终止含义

以当前 `PM01FightFlatEnvCfg` 为准，配置里实际分四块：

1. 观测

这部分没有在 `PM01FightFlatEnvCfg` 里改，直接继承自 `TrackingEnvCfg`。

`policy` 观测：
- `command`：当前要跟踪的参考动作指令，通常包含目标动作在当前时刻的高层信息。
- `motion_anchor_pos_b`：参考动作里 anchor body 的位置，表示参考姿态下身体主锚点相对于机器人本体坐标系的位置，噪声 `U[-0.25, 0.25]`。
- `motion_anchor_ori_b`：参考动作里 anchor body 的朝向，表示参考姿态下身体主锚点相对于本体坐标系的旋转，噪声 `U[-0.05, 0.05]`。
- `base_lin_vel`：机器人基座的线速度，描述当前平移运动速度，噪声 `U[-0.5, 0.5]`。
- `base_ang_vel`：机器人基座的角速度，描述当前旋转速度，噪声 `U[-0.2, 0.2]`。
- `joint_pos`：关节位置，也就是各个关节当前角度或位姿，噪声 `U[-0.01, 0.01]`。
- `joint_vel`：关节速度，也就是各个关节当前转动快慢，噪声 `U[-0.5, 0.5]`。
- `actions`：上一步 policy 输出的动作，用来让策略感知自己的控制历史。

`critic` 观测：
- `command`：当前要跟踪的参考动作指令。
- `motion_anchor_pos_b`：参考动作里 anchor body 的位置。
- `motion_anchor_ori_b`：参考动作里 anchor body 的朝向。
- `body_pos`：各个 tracked body 在本体坐标系下的位置，通常给 critic 用，属于更完整的状态。
- `body_ori`：各个 tracked body 在本体坐标系下的朝向，通常也给 critic 用。
- `base_lin_vel`：机器人基座的线速度。
- `base_ang_vel`：机器人基座的角速度。
- `joint_pos`：关节位置。
- `joint_vel`：关节速度。
- `actions`：上一步 policy 输出的动作。

设置理由：
- `policy` 里保留参考动作和本体状态，是标准 tracking 训练方式。
- 加噪是为了让策略对真机估计误差更鲁棒。
- `critic` 用 privileged observation，提升训练稳定性。

2. 奖励

`TrackingEnvCfg` 里的基础奖励权重是：

- `motion_global_anchor_pos: 0.5`
- `motion_global_anchor_ori: 0.5`
- `motion_body_pos: 1.0`
- `motion_body_ori: 1.0`
- `motion_body_lin_vel: 1.0`
- `motion_body_ang_vel: 1.0`
- `action_rate_l2: -1e-1`
- `joint_limit: -10.0`
- `undesired_contacts: -0.1`

`PM01FightFlatEnvCfg` 额外改了两项：

- `action_rate_l2: -5e-2`
- `undesired_contacts: -5e-2`

设置理由：
- 搏击动作比 walking 更快、更猛，动作变化更大。
- `action_rate_l2` 太强会把上肢快速摆动压平，所以减弱。
- `undesired_contacts` 太强会把近身动作、上肢碰撞、短时接触惩罚得过重，所以减弱。
- `joint_limit` 保持 `-10.0`，因为关节越界仍然是硬约束，不建议放松。
- 位置、姿态、速度类 tracking 奖励不改，先保证“仍然是在跟踪参考动作”。

3. 域随机化

这部分也继承自 `TrackingEnvCfg`，`PM01FightFlatEnvCfg` 没改。

启动随机化：
- `physics_material`
  - `static_friction_range=(0.3, 1.6)`
  - `dynamic_friction_range=(0.3, 1.2)`
  - `restitution_range=(0.0, 0.5)`
  - `num_buckets=64`
- `add_joint_default_pos`
  - `pos_distribution_params=(-0.01, 0.01)`
- `base_com`
  - `torso_link` 的 COM 扰动
  - `x=(-0.025, 0.025)`
  - `y=(-0.05, 0.05)`
  - `z=(-0.05, 0.05)`

间歇随机化：
- `push_robot`
  - `interval_range_s=(1.0, 3.0)`
  - `velocity_range` 覆盖 `x/y/z` 平移和 `roll/pitch/yaw`

设置理由：
- `physics_material`：让策略适应不同摩擦和碰撞恢复。
- `add_joint_default_pos`：避免过拟合到某个完全固定初始姿态。
- `base_com`：补偿模型误差和装配误差。
- `push_robot`：训练抗扰动恢复能力，这对搏击动作有用，但不要轻易加大，搏击本身已经更难。

4. 这个 fight 配置里额外的终止条件

虽然这里没单独改任务逻辑，但它和奖励一起决定训练稳定性：

- `anchor_pos`: 阈值 `0.35`
- `anchor_ori`: 阈值 `1.0`
- `ee_body_pos`: 阈值 `0.4`

设置理由：
- 搏击动作里上肢、肘部、躯干变化更大。
- 太严格会过早终止，policy 还没学到动作就被打断。
- 这个配置保留了允许接触的 body：
  - `LINK_ANKLE_ROLL_L`
  - `LINK_ANKLE_ROLL_R`
  - `LINK_ELBOW_YAW_L`
  - `LINK_ELBOW_YAW_R`

## 10. 第七步：回放验证

正式训练产生 checkpoint 后，可以先用本地 checkpoint 做回放。

示例：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/play.py \
  --task Tracking-Flat-PM01-v0 \
  --num_envs 2 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz \
  --load_run 2026-04-09_14-00-00_walk_pm01_v1 \
  --checkpoint model_500.pt
```

说明：

- `--load_run` 填训练输出目录名
- `--checkpoint` 填具体模型文件名
- 默认会从 `logs/rsl_rl/pm01_flat/` 下解析对应 checkpoint

如果你要录视频，可以额外加：

```bash
--video --video_length 300
```

## 11. 日志和模型位置

PM01 默认实验目录是：

- `/home/dex/beyondmimic_ws/whole_body_tracking/logs/rsl_rl/pm01_flat/`

每次训练会生成类似目录：

- `YYYY-MM-DD_HH-MM-SS_<run_name>`

典型内容包括：

- `model_*.pt`
- `params/env.yaml`
- `params/agent.yaml`
- `videos/train/`
- `exported/policy.onnx`

如果你找不到日志目录，先检查两件事：

1. 你是不是在 `/home/dex/beyondmimic_ws/whole_body_tracking` 下启动训练
2. 你的任务是不是 `Tracking-Flat-PM01-v0`，对应实验名默认是 `pm01_flat`

## 12. WandB 可选流程

这部分不是主流程，建议先把本地 `--motion_file` 跑通。

### 12.1 首次配置 WandB

如果你第一次使用 `WandB`，先完成一次基础配置：

1. 打开浏览器访问 `WandB`
2. 根据页面提示注册或登录
3. 登录成功后查看自己的 `API key`
4. 如果首页没有直接显示，可以点击右上角头像，在菜单中查看 `API key`
5. 在左侧列表点击 `Registry`
6. 点击右上角 `Create registry`
7. 新建一个名为 `Motions` 的 registry

注意：

- `Motions` 这里按当前约定使用首字母大写
- `API key` 后面在命令行里登录 `wandb` 时会用到

### 12.2 训练时记录到 WandB

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-v0 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz \
  --headless \
  --logger wandb \
  --log_project_name pm01_tracking \
  --run_name walk_pm01_v1
```

### 12.3 用 registry 替代本地 motion_file

如果你已经把动作文件上传到了 WandB registry，可以改用：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-v0 \
  --registry_name your-org/wandb-registry-motions/walk_pm01 \
  --headless \
  --logger wandb \
  --log_project_name pm01_tracking \
  --run_name walk_pm01_v1
```

这里有一个关键约束：

- registry 对应 artifact 内部必须包含一个文件名为 `motion.npz` 的文件

否则 `train.py` 会报：

```text
Artifact ... did not contain motion.npz
```

### 12.4 用 WandB run 做回放

如果模型已经上传到了 WandB，可以用：

```bash
python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/play.py \
  --task Tracking-Flat-PM01-v0 \
  --num_envs 2 \
  --wandb_path your-org/pm01_tracking/abcd1234
```

如果该 run 关联了动作 artifact，`play.py` 会自动尝试复用对应的 `motion.npz`。

## 13. 常见问题

### 13.1 `Motion file not found`

优先检查：

- `csv_to_npz.py` 是否真的生成了 `/home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz`
- `train.py` 或 `play.py` 里传入的 `--motion_file` 是否写成了别的名字

### 13.2 `--registry_name` 可用，但 artifact 里没有 `motion.npz`

当前训练脚本会固定查找 artifact 内部的 `motion.npz`。  
如果你上传的是别的文件名，训练会失败。

### 13.3 Isaac Sim 或 GPU 初始化很慢

第一次启动、切换环境、首次加载资产时，`Isaac Sim` 慢一些是正常现象。  
只要不是持续报错，先给它一点时间，不要把启动慢误判成卡死。

### 13.4 `timeout` 只适合 smoke test

`timeout` 适合：

- 一次性 `csv -> npz`
- 短时训练链路检查

`timeout` 不适合正式训练，否则会在中途直接杀掉进程。

### 13.5 找不到日志目录

先按下面路径找：

- `/home/dex/beyondmimic_ws/whole_body_tracking/logs/rsl_rl/pm01_flat/`

如果还是没有，再确认：

- 当前训练任务是不是 `Tracking-Flat-PM01-v0`
- 当前训练是不是在 `whole_body_tracking` 根目录启动
- 训练是不是在创建环境前就提前报错退出
