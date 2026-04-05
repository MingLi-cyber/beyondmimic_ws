# BVH 到 GMR（L1）对齐操作流程

这份文档用于把 `BVH -> GMR -> L1` 跑通并进入可重复调参状态，避免“凭感觉调”。

## 1. 目标与原则

目标：

- 跑通 BVH 到 L1 的重定向链路
- 让腿朝向正确、脚底放平、减少腿交叉
- 每轮调参可回放、可记录、可回退

原则：

1. 先跑通链路，再调参数
2. 先调 `rot_offset`，再调权重
3. 每轮只改 2~3 个参数

## 2. 先确认环境

```bash
cd /Users/hanah/Desktop/Code/G1-Imitation-Learning-Pipeline/GMR
```

建议先在可用环境里确认依赖（如 `mink/mujoco`）可导入。

## 3. 跑通 BVH -> L1

当前仓库已支持：

- `bvh_lafan1 -> l1` IK 配置：`GMR/general_motion_retargeting/ik_configs/bvh_lafan1_to_l1.json`
- `bvh_to_robot.py --robot l1`

执行：

```bash
python scripts/bvh_to_robot.py \
  --bvh_file /ABS/PATH/TO/your_motion.bvh \
  --format lafan1 \
  --robot l1 \
  --record_video \
  --save_path motions/L1/bvh_example.pkl
```

产物：

- `motions/L1/bvh_example.pkl`
- 回放视频（默认 `videos/example.mp4` 或你自定义路径）

## 4. 导出 CSV（给后续训练/回放）

```bash
python scripts/batch_gmr_pkl_to_csv.py --folder motions/L1
```

产物：

- `motions/L1/csv/bvh_example.csv`

## 5. 规范调参顺序（核心）

IK 文件：

- `GMR/general_motion_retargeting/ik_configs/bvh_lafan1_to_l1.json`

### 第一步：标定 rot_offset（最关键）

按关节链顺序调：

1. `hip_*`
2. `knee_*`
3. `ankle_*`

操作方法：

1. 先把目标节点 `rot_offset` 设为单位四元数（或当前值备份后临时置零旋转）。
2. 在 MuJoCo 对比人体目标坐标系与机器人该 link 坐标系差异。
3. 求“人体坐标系 -> 机器人坐标系”旋转差，写回四元数（`wxyz`）。

脚底是否放平，优先看并调整 `ankle_*` 的 `rot_offset`，其次才改权重。

### 第二步：调权重与偏移

推荐顺序：

1. 腿方向先对齐：`hip/knee` 提升 `rot_weight`，`pos_weight` 保守
2. 去交叉：逐步增大腿链 `y offset`（步长 `0.01~0.02`）
3. 脚底放平：先 `ankle rot_offset`，再 `ankle rot_weight`
4. 上身站直：最后才调 `torso/waist`

## 6. 每轮验收标准（固定三段动作）

每轮都用 3 段动作回归：`静站`、`直行`、`转身`。

通过标准：

- 静站：脚底平、无明显脚尖上翘
- 直行：腿不交叉、步态连续
- 转身：右腿不外甩、上身不过度前倾

规则：

- 3 段里任一显著退化，则回退该轮参数
- 只有整体更好才保留并提交

## 7. 常见问题

### Q1: 报 `TargetNotSet` 或类似任务未设置

原因通常是 `ik_match_table1` 中同一个 human body 被多个 active task 复用。  
处理：保证一个 human body 只被一个 active task 使用，或把冲突项权重置零。

### Q2: 脚仍穿地

先查 XML 接触模型，不要只改 IK：

- `GMR/assets/l1/xml/serial_dex_l1.xml`
- `GMR/assets/l1/xml/serial_links.xml`

### Q3: 参考教程参数直接照抄效果差

BVH 教程里的参数可以用作“方法参考”，不应直接用于你的 SMPLX/GVHMR 链路。  
优先复用流程，数值需要按你自己的模型与动作分布重新标定。
