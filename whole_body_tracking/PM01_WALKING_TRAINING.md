# PM01 Walking 训练说明（最新版，抗推增强）

## 1. 推荐流程

1. 先做 smoke test（小规模，确认配置和依赖无误）。
2. smoke test 正常后，启动正式训练（大规模并行）。
3. 训练完成后用 `Play` 任务做回放验收。

---

## 2. Smoke Test

```bash
./start_isaac.sh lm_ws 6779
cd workspace
conda activate isaaclab-300b
cd beyondmimic_ws/whole_body_tracking

python scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Push-Robust-v0 \
  --motion_file motions/walk_wander_pm01.npz \
  --headless \
  --logger wandb \
  --log_project_name pm01_walking \
  --run_name walk_wander_push_robust_smoke \
  --device cuda:1 \
  --num_envs 512 \
  --max_iterations 200
```

---

## 3. 正式训练（抗推增强版）

```bash
./start_isaac.sh lm_ws 6779
cd workspace
conda activate isaaclab-300b
cd beyondmimic_ws/whole_body_tracking

python scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Push-Robust-v0 \
  --motion_file motions/walk_wander_pm01.npz \
  --headless \
  --logger wandb \
  --log_project_name pm01_walking \
  --run_name walk_wander_push_robust \
  --device cuda:1 \
  --num_envs 4096
```

参数说明：

- `--task Tracking-Flat-PM01-Push-Robust-v0`：使用最新抗推任务，包含 push curriculum 和 self-collision。
- `--motion_file motions/walk_wander_pm01.npz`：使用本地 motion，不走 WandB 动作拉取。
- `--headless`：无窗口训练，适合服务器。
- `--logger wandb + --log_project_name + --run_name`：训练日志上传到 W&B。
- `--device cuda:1`：使用第 2 块 GPU。
- `--num_envs 4096`：并行环境数；显存不足可降到 `1024` 或 `512`。

---

## 4. 当前配置（按最新版代码）

### 4.1 观测

- `PM01FlatEnvCfg` 继承 `TrackingEnvCfg` 的完整观测定义。
- `PM01PushRobustEnvCfg` 当前继承 `PM01FlatWoStateEstimationEnvCfg`，所以 **policy 观测去掉了**：
  - `motion_anchor_pos_b`
  - `base_lin_vel`

基线 policy 观测（`PM01FlatEnvCfg`）：

- `command`
- `motion_anchor_pos_b`（噪声 `U[-0.25, 0.25]`）
- `motion_anchor_ori_b`（噪声 `U[-0.05, 0.05]`）
- `base_lin_vel`（噪声 `U[-0.5, 0.5]`）
- `base_ang_vel`（噪声 `U[-0.2, 0.2]`）
- `joint_pos`（噪声 `U[-0.01, 0.01]`）
- `joint_vel`（噪声 `U[-0.5, 0.5]`）
- `actions`

critic 观测：

- `command`
- `motion_anchor_pos_b`
- `motion_anchor_ori_b`
- `body_pos`
- `body_ori`
- `base_lin_vel`
- `base_ang_vel`
- `joint_pos`
- `joint_vel`
- `actions`

### 4.2 奖励

基础项（`TrackingEnvCfg`）：

- `motion_global_anchor_pos: 0.5`
- `motion_global_anchor_ori: 0.5`
- `motion_body_pos: 1.0`
- `motion_body_ori: 1.0`
- `motion_body_lin_vel: 1.0`
- `motion_body_ang_vel: 1.0`
- `action_rate_l2: -1e-1`
- `joint_limit: -10.0`
- `undesired_contacts: -0.1`

Push-Robust 任务额外调整：

- `action_rate_l2 = -7.5e-2`
- `motion_global_anchor_pos = 0.7`
- `motion_global_anchor_ori = 0.7`

### 4.3 域随机化

启动随机化：

- `physics_material`
  - `static_friction_range=(0.3, 1.6)`
  - `dynamic_friction_range=(0.3, 1.2)`
  - `restitution_range=(0.0, 0.5)`
  - `num_buckets=64`
- `add_joint_default_pos`
  - `pos_distribution_params=(-0.01, 0.01)`
- `base_com`
  - `torso_link`
  - `x=(-0.025, 0.025)`
  - `y=(-0.05, 0.05)`
  - `z=(-0.05, 0.05)`

基础任务（`Tracking-Flat-PM01-v0`）push：

- `interval_range_s=(3.0, 6.0)`
- `velocity_range`
  - `x=(-0.6, 0.6)`
  - `y=(-0.6, 0.6)`
  - `z=(0.0, 0.0)`
  - `roll=(-0.08, 0.08)`
  - `pitch=(-0.08, 0.08)`
  - `yaw=(-0.35, 0.35)`

抗推任务（`Tracking-Flat-PM01-Push-Robust-v0`）push curriculum：

- `step >= 0`
  - `interval: (6.0, 8.0)`
  - `x/y=±0.5, roll/pitch=±0.06, yaw=±0.2`
- `step >= 20000`
  - `interval: (4.0, 6.0)`
  - `x/y=±1.0, roll/pitch=±0.10, yaw=±0.45`
- `step >= 40000`
  - `interval: (3.0, 4.5)`
  - `x/y=±1.5, roll/pitch=±0.14, yaw=±0.7`
- `step >= 60000`
  - `interval: (2.0, 3.0)`
  - `x/y=±2.5, roll/pitch=±0.18, yaw=±0.9`
- 所有阶段 `z=0.0`

另外，Push-Robust 的自碰撞是 curriculum 启用：

- `step < 20000`：`enabled_self_collisions=False`
- `step >= 20000`：`enabled_self_collisions=True`

### 4.4 终止条件

默认终止条件保持不变：

- `time_out`
- `anchor_pos`
- `anchor_ori`
- `ee_body_pos`

---

## 5. 训练与回放变体

标准基线训练：

```bash
python scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-v0 \
  --motion_file motions/walk_wander_pm01.npz \
  --headless
```

低频训练：

```bash
python scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Low-Freq-v0 \
  --motion_file motions/walk_wander_pm01.npz \
  --headless
```

无状态估计训练：

```bash
python scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-Wo-State-Estimation-v0 \
  --motion_file motions/walk_wander_pm01.npz \
  --headless
```

walking 回放：

```bash
python scripts/rsl_rl/play.py \
  --task Tracking-Flat-PM01-Walk-Play-v0 \
  --num_envs 1 \
  --motion_file motions/walk_wander_pm01.npz \
  --load_run <训练目录名> \
  --checkpoint <模型文件名>
```

WSE 回放：

```bash
python scripts/rsl_rl/play.py \
  --task Tracking-Flat-PM01-Wo-State-Estimation-Play-v0 \
  --num_envs 1 \
  --motion_file motions/walk_wander_pm01.npz
```

---

## 6. 推荐顺序（当前版本）

1. `Tracking-Flat-PM01-v0`（快速建立 baseline）
2. `Tracking-Flat-PM01-Push-Robust-v0`（正式抗推训练）
3. `Tracking-Flat-PM01-Low-Freq-v0`（部署频率受限场景）
4. `Tracking-Flat-PM01-Wo-State-Estimation-v0`（弱观测鲁棒性）

---

## 7. Native SDK 依赖（如需真机或 SDK 编译）

```bash
cd /home/dex/beyondmimic_ws
./motion_tracking_controller/scripts/setup_native_sdk_deps.sh --validate
```

若 `/opt/engineai_robotics_third_party` 无权限：

```bash
sudo mkdir -p /opt/engineai_robotics_third_party
sudo chown -R $USER:$USER /opt/engineai_robotics_third_party
```

依赖完成后编译示例：

```bash
cd /home/dex/beyondmimic_ws/motion_tracking_controller/packages/pm01_native_sdk
source ./env.sh
./build.sh -m pm01_mujoco_wse_real
```

---

## 8. 关键配置代码说明（Push-Robust）

对应 `PM01PushRobustEnvCfg.__post_init__`：

```python
if self.scene.robot.spawn.articulation_props is not None:
    self.scene.robot.spawn.articulation_props.enabled_self_collisions = False

self.events.push_robot.interval_range_s = PUSH_INTERVAL_SCHEDULE[0][1]
self.events.push_robot.params["velocity_range"] = PUSH_VELOCITY_SCHEDULE[0][1]

# Keep nominal walking quality while learning stronger push recovery.
self.rewards.action_rate_l2.weight = -7.5e-2
self.rewards.motion_global_anchor_pos.weight = 0.7
self.rewards.motion_global_anchor_ori.weight = 0.7
```

作用解释：

- `enabled_self_collisions = False`（初始）  
  训练前期先关闭自碰撞，减少早期探索时由碰撞引起的不稳定；到 `step >= 20000` 再由 curriculum 自动打开。

- `push_robot.interval_range_s = PUSH_INTERVAL_SCHEDULE[0][1]`  
  初始化 push 频率为 curriculum 第一阶段（较稀疏扰动），保证训练早期先学稳态步态。

- `push_robot.params["velocity_range"] = PUSH_VELOCITY_SCHEDULE[0][1]`  
  初始化 push 强度为第一阶段（较弱扰动），后续由 curriculum 按步数逐级增强。

- `action_rate_l2.weight = -7.5e-2`  
  相比默认 `-1e-1`，降低动作变化惩罚强度，给抗干扰恢复留出更多控制带宽。

- `motion_global_anchor_pos/ori.weight = 0.7`  
  提高全局锚点跟踪权重，增强受扰后回到参考轨迹主姿态的能力。
