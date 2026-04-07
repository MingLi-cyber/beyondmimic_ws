# L1 IK 配置逐项说明

## 1. 文档目的

这份文档专门解释当前 L1 主 IK 配置：

- [smplx_to_l1.json](/Users/hanah/Desktop/Code/beyondmimic_ws/GMR/general_motion_retargeting/ik_configs/smplx_to_l1.json)

它记录的是当前已经调到“动作大致流畅”的新 XML 坐标系版本。通用原理请先看：

- [gmr_principle_and_ik_guide.md](/Users/hanah/Desktop/Code/beyondmimic_ws/docs/gmr_principle_and_ik_guide.md)

## 2. 当前整体结论

当前这份 `smplx_to_l1.json` 的策略是：

- 启用两阶段 IK：`use_ik_match_table1 = true`，`use_ik_match_table2 = true`
- `pelvis` 和双脚是主要位置锚点
- `spine3` 只作为上躯干姿态参考，不作为强位置点
- 髋、膝主要做姿态参考，位置权重为 `0`
- 膝盖按铰链关节思路弱化，不强追完整 3D frame
- 肘部权重接近关闭，只保留极弱位置项让 motion frame 能显示在肘附近
- 手臂主要由 shoulder + wrist 控制，wrist 只追位置，不追朝向
- 当前 L1 XML 已替换成新的 `serial_links.xml` frame convention，旧版本的 `rot_offset` 结论不再适用

## 3. 顶层字段

当前关键顶层字段：

```json
{
  "robot_root_name": "torso_base_link",
  "human_root_name": "pelvis",
  "ground_height": -0.46,
  "human_height_assumption": 1.87,
  "use_ik_match_table1": true,
  "use_ik_match_table2": true
}
```

说明：

- `ground_height = -0.46` 是当前用于避免 L1 穿地/悬空的全局地面补偿。
- `table1` 是主对齐阶段。
- `table2` 是 refinement 阶段，用更低或更保守的权重继续从 table1 的结果微调。

## 4. `human_scale_table`

当前配置：

```json
{
  "pelvis": 0.92,
  "spine3": 0.96,
  "left_hip": 0.98,
  "right_hip": 0.98,
  "left_knee": 1.0,
  "right_knee": 1.0,
  "left_foot": 1.0,
  "right_foot": 1.0,
  "left_shoulder": 0.68,
  "right_shoulder": 0.68,
  "left_elbow": 0.82,
  "right_elbow": 0.82,
  "left_wrist": 1.08,
  "right_wrist": 1.08
}
```

当前调参意图：

- 腿部基本保留原始 reach，方便脚落点稳定。
- 肩部缩到 `0.68`，减少双臂自然下垂时外展过大。
- 肘部和腕部相对拉长，帮助手臂更接近伸直，减少“卡限位式弯曲”。
- 左右上肢缩放保持对称，避免配置本身制造左右偏差。

## 5. `ik_match_table1` 当前主约束

### 5.1 根部和躯干

```json
"torso_base_link": ["pelvis", 120, 30, [0.019749, 0.007998, -0.115557], [0.5, -0.5, -0.5, -0.5]]
"waist_yaw_link": ["spine3", 0, 0, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]]
"waist_roll_link": ["spine3", 0, 30, [0.003342, -0.002646, -0.476988], [0.5, -0.5, -0.5, -0.5]]
```

解释：

- `torso_base_link -> pelvis` 是根部主锚点，位置和姿态都很重要。
- `waist_yaw_link -> spine3` 当前为占位，两个权重都是 `0`。
- `waist_roll_link -> spine3` 只追姿态，不追位置；这是学习 G1 的做法，避免把 `spine3` 强拉到机器人腰部导致目标点飞到奇怪位置。

### 5.2 左腿

```json
"hip_roll_l_j2_link": ["left_hip", 0, 50, [0.001085, -0.003371, -0.458497], [0.426776, -0.563793, -0.563793, -0.426776]]
"knee_pitch_l_j4_link": ["left_knee", 0, 15, [-0.007591, -0.009851, -0.425279], [0.5, -0.5, -0.5, -0.5]]
"ankle_roll_l_j6_link": ["left_foot", 150, 50, [-0.017079, 0.008308, -0.386656], [0.5, -0.5, -0.5, -0.5]]
```

解释：

- 左髋和左膝位置权重为 `0`，只提供姿态参考，避免中间关节强行抢位置。
- 左脚是强位置和强姿态目标，负责稳定落脚和腿链末端。

### 5.3 右腿

```json
"hip_roll_r_j2_link": ["right_hip", 0, 55, [0.000805, 0.003241, -0.457747], [0.426776, -0.563793, -0.563793, -0.426776]]
"knee_pitch_r_j4_link": ["right_knee", 0, 10, [-0.003977, 0.010117, -0.425597], [0.5, -0.5, -0.5, -0.5]]
"ankle_roll_r_j6_link": ["right_foot", 150, 50, [-0.015139, -0.006474, -0.316178], [0.5, -0.5, -0.5, -0.5]]
```

解释：

- 右髋比左髋姿态权重略高。
- 右膝比左膝更弱，因为右膝强追 3D frame 会更容易拖坏髋和脚。
- 右脚仍是强末端约束。

### 5.4 左臂

```json
"shoulder_pitch_l_j1_link": ["left_shoulder", 24, 2, [-0.063338, 0.139018, -0.286099], [0.707107, 0.0, -0.707107, 0.0]]
"elbow_pitch_l_j3_link": ["left_elbow", 0.001, 0, [-0.292882, 0.354945, -0.569814], [1.0, 0.0, 0.0, 0.0]]
"wrist_roll_l_j7_link": ["left_wrist", 32, 0, [-0.133834, 0.143813, -0.781323], [1.0, 0.0, 0.0, 0.0]]
```

解释：

- 左肩现在映射到 `shoulder_pitch_l_j1_link`，不再是旧文档里的 `shoulder_roll_l_j2_link`。
- 这样更符合“手臂从身前/身后抡到头顶”的肩 pitch 语义。
- 左肘几乎不控制 IK，只用 `0.001` 的位置权重把调试用 motion frame 放回肘附近。
- 左腕只追位置，朝向权重为 `0`，这样左手自然下垂时更不容易被 wrist 姿态约束撑开。

### 5.5 右臂

```json
"shoulder_pitch_r_j1_link": ["right_shoulder", 24, 16, [-0.053748, -0.151843, -0.253049], [0.0, 0.707107, 0.0, 0.707107]]
"elbow_pitch_r_j3_link": ["right_elbow", 0.001, 0, [-0.237619, -0.189961, -0.502066], [0.0, 0.0, 0.0, -1.0]]
"wrist_roll_r_j7_link": ["right_wrist", 32, 0, [-0.15914, -0.10727, -0.632144], [-0.0, 0.0, 0.0, -1.0]]
```

解释：

- 右肩也改为 `shoulder_pitch_r_j1_link`。
- 右肩姿态权重高于左肩，是为了让挥拍阶段右肩更多参与抬臂，而不是把动作推给 wrist 或末端。
- 右肘和左肘一样，基本不参与 IK。
- 右腕关闭朝向约束，主要是为了避免 `WRIST_YAW_R_J6` / `WRIST_ROLL_R_J7` 在挥拍时贴限位。

## 6. `ik_match_table2` refinement

当前 table2 已启用。它不是备选表，而是在 table1 求解后继续跑一次的 refinement。

### 6.1 根部和躯干

```json
"torso_base_link": ["pelvis", 100, 30, [0.019749, 0.007998, -0.215557], [0.5, -0.5, -0.5, -0.5]]
"waist_roll_link": ["spine3", 0, 30, [0.003342, -0.002646, -0.476988], [0.5, -0.5, -0.5, -0.5]]
```

说明：

- 第二阶段根部位置略低于 table1，但仍然很强。
- `spine3` 继续只追姿态。
- `torso_base_link` 的 z offset 与 table1 不同，是当前高度/地面补偿调参后的结果。

### 6.2 下肢

```json
"hip_roll_l_j2_link": ["left_hip", 0, 50, ...]
"knee_pitch_l_j4_link": ["left_knee", 0, 10, ...]
"ankle_roll_l_j6_link": ["left_foot", 100, 50, ...]
"hip_roll_r_j2_link": ["right_hip", 0, 55, ...]
"knee_pitch_r_j4_link": ["right_knee", 0, 5, ...]
"ankle_roll_r_j6_link": ["right_foot", 100, 50, ...]
```

说明：

- 脚在第二阶段仍然是强约束，但位置权重从 `150` 降到 `100`。
- 膝盖在第二阶段进一步弱化，尤其右膝只保留很弱姿态参考。

### 6.3 上肢

```json
"shoulder_pitch_l_j1_link": ["left_shoulder", 6, 2, ...]
"elbow_pitch_l_j3_link": ["left_elbow", 0.001, 0, ...]
"wrist_roll_l_j7_link": ["left_wrist", 16, 0, ...]
"shoulder_pitch_r_j1_link": ["right_shoulder", 6, 8, ...]
"elbow_pitch_r_j3_link": ["right_elbow", 0.001, 0, ...]
"wrist_roll_r_j7_link": ["right_wrist", 16, 0, ...]
```

说明：

- 第二阶段上肢位置权重整体更低，避免手臂末端过度拉扯身体。
- 双肘仍然只是弱显示/弱参考。
- 双腕继续只追位置，不追朝向。
- 右肩在 refinement 中仍保留更高姿态权重，帮助挥拍阶段右臂向上走。

## 7. 当前配置反映出的调参哲学

可以把这版 L1 配置理解为：

1. 根部和双脚先保证整体站位与接地。
2. `spine3`、髋、膝更多提供方向，不强追位置。
3. 膝盖承认铰链限制，不追完整 3D frame。
4. 手臂不用肘强控，改用 shoulder + wrist 控整条链。
5. wrist 关闭朝向，优先保证轨迹和避免腕部限位。
6. `table2` 用更保守的权重做第二阶段微调。

## 8. 后续调参建议

### 8.1 脚陷地或悬空

优先看：

- `ground_height`
- `torso_base_link -> pelvis` 的 `pos_offset[2]`
- 双脚 `ankle_roll_*_j6_link` 的 `pos_offset[2]`

如果是整体高低问题，优先改 `ground_height` 或 pelvis z；如果只有单脚偏差，再改单脚 offset。

### 8.2 手臂平举、下垂不自然或挥拍不到头顶

优先看：

- `left_shoulder/right_shoulder` 的 `pos_offset` 与 `rot_weight`
- `left_wrist/right_wrist` 的 `pos_offset`
- `human_scale_table` 的 `shoulder/elbow/wrist`

不要优先把肘部权重加大。当前经验是：肘部强约束会让手臂更容易弯曲或出现“卡限位感”。

### 8.3 手腕贴限位

当前策略是 wrist 只追位置、`rot_weight = 0`。如果后续又出现腕部贴限位，优先保持 wrist 朝向约束关闭，再调 shoulder 或 wrist 的位置 offset。

### 8.4 膝盖 frame 数字不好看

这不一定是问题。L1 膝盖是单轴铰链，不能合理追完整 3D knee frame。当前配置更看重整条腿、髋和脚自然，而不是把 knee frame compare 压到最低。

## 9. 快速总结

当前最关键的几条：

1. `table2` 已启用。
2. 新 XML 后的肩映射是 `shoulder_pitch_*_j1_link`。
3. `spine3` 只管姿态，不管位置。
4. 髋/膝位置权重为 `0`，脚和 pelvis 是主要位置锚点。
5. 肘几乎关闭，手臂主要由 shoulder + wrist 控。
6. wrist 朝向权重为 `0`，用于减少挥拍时的腕部限位问题。
