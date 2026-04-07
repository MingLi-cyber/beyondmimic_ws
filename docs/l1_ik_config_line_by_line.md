# L1 IK 配置逐项说明

## 1. 文档目的

这份文档专门解释当前 L1 主 IK 配置：

- [smplx_to_l1.json](/Users/hanah/Desktop/Code/beyondmimic_ws/GMR/general_motion_retargeting/ik_configs/smplx_to_l1.json)

它和通用说明文档的区别是：

- 通用原理文档解释“GMR 为什么这样工作”
- 这份文档解释“当前 L1 这份配置每一项具体在做什么”

建议配合下面两份文档一起看：

- [gmr_principle_and_ik_guide.md](/Users/hanah/Desktop/Code/beyondmimic_ws/docs/gmr_principle_and_ik_guide.md)
- [motion_retarget.py](/Users/hanah/Desktop/Code/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py)

## 2. 先看整体结论

当前这份 `smplx_to_l1.json` 有几个明显特征：

1. 主线只启用了 `ik_match_table1`
2. 下肢和根部的位置约束最强
3. 躯干更强调姿态辅助
4. 手臂参与跟踪，但整体优先级低于下肢
5. `ik_match_table2` 被保留为第二阶段 refinement 参考，但当前没有启用

所以它的整体调参思路很像：

- 先保住根部和双脚
- 再给躯干一个姿态参考
- 最后再让手臂尽量跟上

## 3. 顶层字段逐项说明

### 3.1 `robot_root_name`

当前值：

```json
"robot_root_name": "torso_base_link"
```

含义：

- L1 的机器人根 body 选为 `torso_base_link`

说明：

- 这代表整台 L1 的参考 body 是躯干根部
- 后面很多全身姿态理解，都会默认围绕这个 base body 来看

### 3.2 `human_root_name`

当前值：

```json
"human_root_name": "pelvis"
```

含义：

- SMPL-X 的人体根节点是 `pelvis`

说明：

- GMR 会用它来计算所有其它人体 body 相对 root 的局部位移
- `human_scale_table` 也是围绕它生效

### 3.3 `ground_height`

当前值：

```json
"ground_height": -0.012
```

含义：

- 用于地面补偿的 z 偏移

说明：

- 这通常是经验调参值
- 它可以帮助缓解整体悬空或轻微陷地

### 3.4 `human_height_assumption`

当前值：

```json
"human_height_assumption": 1.87
```

含义：

- 当前配置默认按 1.87 米人体来估计比例

说明：

- 如果运行时指定了真实人体身高，GMR 会按比例修正 `human_scale_table`

### 3.5 `use_ik_match_table1`

当前值：

```json
"use_ik_match_table1": true
```

含义：

- 第一阶段 IK 任务表启用

### 3.6 `use_ik_match_table2`

当前值：

```json
"use_ik_match_table2": false
```

含义：

- 第二阶段 IK 任务表关闭

说明：

- 当前 `SMPL-X -> L1` 主线运行时不会真正用到 `table2`
- 但 `table2` 仍值得保留，因为它反映了“如果未来启用第二阶段 refinement，大概会怎么配权重”

## 4. `human_scale_table` 逐项说明

当前配置：

```json
"human_scale_table": {
  "pelvis": 0.92,
  "spine3": 0.96,
  "left_hip": 0.98,
  "right_hip": 0.98,
  "left_knee": 1.0,
  "right_knee": 1.0,
  "left_foot": 1.0,
  "right_foot": 1.0,
  "left_shoulder": 0.9,
  "right_shoulder": 0.9,
  "left_elbow": 0.92,
  "right_elbow": 0.92,
  "left_wrist": 0.94,
  "right_wrist": 0.94
}
```

整体趋势：

- 躯干和上肢大多小于 `1.0`
- 膝和脚保持 `1.0`
- 骨盆也略缩小

可以这样理解：

- 配置作者希望保留腿部 reach
- 同时稍微收一下上半身和骨盆的有效尺寸
- 这样常见动作里更不容易出现上半身或手臂“张得过开”

逐项可读为：

- `pelvis = 0.92`
  - 根部平移略收一点，减少整体骨盆位移幅度
- `spine3 = 0.96`
  - 上躯干略缩，减少胸口到骨盆之间的有效拉伸
- `left_hip/right_hip = 0.98`
  - 髋部几乎保持原比例，只做很轻微收缩
- `left_knee/right_knee = 1.0`
  - 膝部完全保留原始局部长度
- `left_foot/right_foot = 1.0`
  - 双脚完全保留原始局部 reach，方便保持步态和落脚点
- `left_shoulder/right_shoulder = 0.9`
  - 肩部明显收一点，减轻手臂外展过大的倾向
- `left_elbow/right_elbow = 0.92`
  - 肘部略收，减少前臂过长带来的目标偏离
- `left_wrist/right_wrist = 0.94`
  - 手腕略收，但比肩部收得少

## 5. `ik_match_table1` 总体理解

`table1` 是当前真正在运行的主任务表。

从它的权重分布可以看出几个策略：

- 根部位置约束很强
- 脚位置约束最强
- 腿部位置比姿态更重要
- 腰部更偏向姿态参考
- 手臂有位置约束，但姿态权重不高

换句话说，这张表优先保证：

- 身体整体站位合理
- 双脚尽量落对
- 腿部链条先稳定
- 上肢跟随但不过度抢约束

## 6. `ik_match_table1` 逐项说明

### 6.1 `torso_base_link -> pelvis`

```json
"torso_base_link": ["pelvis", 120, 12, [0, 0, 0], [0.9961946980917455, 0, -0.08715574274765817, 0]]
```

解释：

- L1 躯干根部追人体骨盆
- 位置权重 `120` 很高，说明整机根位置非常重要
- 旋转权重 `12` 也不低，但明显次于位置
- `rot_offset` 不是单位四元数，表示 L1 根部坐标轴与人体骨盆坐标轴存在固定夹角

直观作用：

- 保住整个机器人主体的位置
- 让骨盆朝向大致对齐，但不要让姿态约束压过位置

### 6.2 `waist_yaw_link -> spine3`

```json
"waist_yaw_link": ["spine3", 0, 0, [0, 0, 0], [1, 0, 0, 0]]
```

解释：

- 这一行是占位项
- 因为位置和旋转权重都为 `0`，当前不会参与求解

直观作用：

- 目前没有直接单独约束 `waist_yaw_link`
- 这个关节更多是通过其它整体 body 约束间接被带动

### 6.3 `waist_roll_link -> spine3`

```json
"waist_roll_link": ["spine3", 6, 14, [0, 0, 0.02], [0.9990482215818578, 0, -0.043619387365336, 0]]
```

解释：

- 腰部 roll link 参考人体上躯干 `spine3`
- 位置权重 `6` 很低
- 旋转权重 `14` 明显更高
- `pos_offset` 在局部 z 方向向上偏 `0.02`

直观作用：

- 这不是为了让腰部去精确贴点
- 更像是给躯干一个“朝向参考”
- 轻微上移偏置，可能是为了让参考点更接近胸腰过渡处

### 6.4 左腿三项

#### `hip_roll_l_j2_link -> left_hip`

```json
"hip_roll_l_j2_link": ["left_hip", 45, 4, [0, 0.08, 0], [0.4267755048530407, -0.5637931078484661, -0.5637931078484661, -0.4267755048530407]]
```

解释：

- 左髋 roll link 追踪人体左髋
- 位置权重 `45` 明显高于旋转权重 `4`
- `pos_offset` 往局部 y 正方向偏 `0.08`

直观作用：

- 强调左髋目标点位置
- 不强求左髋姿态完全一致
- 偏移量把人体髋目标点移到更接近 L1 左腿 link 的几何位置

#### `knee_pitch_l_j4_link -> left_knee`

```json
"knee_pitch_l_j4_link": ["left_knee", 36, 4, [0, 0.09, 0], [0.5, -0.5, -0.5, -0.5]]
```

解释：

- 左膝位置重要，姿态次要
- `pos_offset` 略大于髋部，说明目标点进一步沿腿链偏开
- `rot_offset` 说明人体膝与 L1 膝 link 坐标轴差异较大

#### `ankle_roll_l_j6_link -> left_foot`

```json
"ankle_roll_l_j6_link": ["left_foot", 150, 5, [0, 0.1, 0], [0.5, -0.5, -0.5, -0.5]]
```

解释：

- 左脚位置权重 `150` 是当前最高一档
- 旋转权重只有 `5`
- `pos_offset` 再往 y 方向偏到 `0.1`

直观作用：

- 左脚落点非常重要
- 左脚朝向有参考，但不如落点重要
- 这是典型“先保步态支撑，再看脚朝向”的配置风格

### 6.5 右腿三项

右腿和左腿基本镜像：

#### `hip_roll_r_j2_link -> right_hip`

- 权重与左髋一致
- `pos_offset` 改为 `y = -0.08`
- 这是因为右侧链条是镜像方向

#### `knee_pitch_r_j4_link -> right_knee`

- 权重与左膝一致
- `pos_offset` 改为 `y = -0.09`

#### `ankle_roll_r_j6_link -> right_foot`

- 权重与左脚一致
- `pos_offset` 改为 `y = -0.1`

整体含义：

- 双腿被设计成尽量对称
- 如果左右表现差异很大，通常优先怀疑输入人体数据或局部坐标系，而不是先怀疑表本身

### 6.6 左臂三项

#### `shoulder_roll_l_j2_link -> left_shoulder`

```json
"shoulder_roll_l_j2_link": ["left_shoulder", 35, 2, [0, 0.02, 0], [-0.7071067811865475, 0, 0.7071067811865475, 0]]
```

解释：

- 左肩位置权重中等
- 姿态权重较小
- `rot_offset` 说明肩关节局部轴系差异明显

直观作用：

- 主要让肩位置跟住
- 不强求肩坐标轴完全一致

#### `elbow_pitch_l_j3_link -> left_elbow`

```json
"elbow_pitch_l_j3_link": ["left_elbow", 35, 1, [0, 0.03, 0], [0.7071067811865475, 0, 0.7071067811865475, 0]]
```

解释：

- 左肘位置继续跟踪
- 姿态权重只有 `1`

直观作用：

- 左肘主要作为几何位置约束
- 让整条手臂在空间上大体合理即可

#### `wrist_roll_l_j7_link -> left_wrist`

```json
"wrist_roll_l_j7_link": ["left_wrist", 40, 1, [0, 0.04, 0], [0, -0.7071067811865475, 0, -0.7071067811865475]]
```

解释：

- 左手腕位置权重略高于肩肘
- 姿态权重仍很低

直观作用：

- 说明配置更关心“手大概到位”
- 不特别强调末端手腕姿态精确一致

### 6.7 右臂三项

右臂也是镜像设计：

#### `shoulder_roll_r_j2_link -> right_shoulder`

- 权重与左肩一致
- `pos_offset` 改为 `y = -0.02`

#### `elbow_pitch_r_j3_link -> right_elbow`

- 权重与左肘一致
- `pos_offset` 改为 `y = -0.03`

#### `wrist_roll_r_j7_link -> right_wrist`

- 权重与左腕一致
- `pos_offset` 改为 `y = -0.04`

整体意义：

- 上肢目标也是左右对称设计
- 这有利于减少配置本身带来的左右偏差

## 7. `ik_match_table2` 总体理解

虽然 `table2` 当前没启用，但它很有参考价值。

它反映出一个很明显的第二阶段策略：

- 根部和腰部更重视姿态 refinement
- 脚部旋转权重显著上升
- 手臂位置权重大幅下降，姿态权重上升

也就是说，如果以后打开 `table2`，它更像在做：

- 第一轮先把全身大位置摆对
- 第二轮再把一些关键 body 的朝向补得更像

## 8. `ik_match_table2` 与 `table1` 的主要差异

### 8.1 根部

`torso_base_link`：

- `table1`: `pos=120, rot=12`
- `table2`: `pos=100, rot=15`

说明：

- 第二轮里根部位置稍微放松一点
- 姿态稍微更重视一点

### 8.2 腰部

`waist_roll_link`：

- `table1`: `pos=6, rot=14`
- `table2`: `pos=0, rot=50`

说明：

- 第二轮几乎完全不管腰部位置
- 主要强行修躯干姿态

### 8.3 双腿

髋和膝：

- `table2` 中位置权重略降
- 旋转权重升到 `8`

脚踝：

- `table1`: `pos=150, rot=5`
- `table2`: `pos=100, rot=45`

说明：

- 第二轮对双脚从“先保落点”转成“落点仍重要，但朝向也非常重要”

### 8.4 双臂

肩、肘、腕在 `table2` 中：

- 位置权重都降到 `5`
- 旋转权重都升到 `6`
- 且 `pos_offset` 被清成 `0`

说明：

- 第二轮如果启用，会更关注“手臂朝向像不像”
- 不再太强调手臂末端去贴位置点

## 9. 这份 L1 配置反映出的调参哲学

如果把当前作者的调参思路总结成几句话，大概是：

1. 主线阶段先保双脚和根部位置
2. 腿部位置优先于腿部姿态
3. 腰部给适量姿态约束，但不过度抢权重
4. 上肢先求空间上大体合理，不追很强的末端姿态
5. 如果以后要追更细的姿态质量，再考虑启用第二阶段表

## 10. 当前配置里哪些项最值得优先调

如果你后面要继续改 `smplx_to_l1.json`，建议优先关注下面这些项。

### 10.1 第一优先级

- `torso_base_link`
- `ankle_roll_l_j6_link`
- `ankle_roll_r_j6_link`
- `hip_roll_l_j2_link`
- `hip_roll_r_j2_link`

原因：

- 它们决定整机站位、脚落点和下肢主结构

### 10.2 第二优先级

- `waist_roll_link`
- `knee_pitch_l_j4_link`
- `knee_pitch_r_j4_link`

原因：

- 它们会明显影响上半身气质和腿部中段形态

### 10.3 第三优先级

- 双肩
- 双肘
- 双腕

原因：

- 当前配置下，上肢不是最核心稳定项
- 先把下肢和根部稳定，再调上肢更划算

## 11. 调参时的具体建议

### 11.1 如果脚落点不对

优先检查：

- `ankle_roll_*`
- `hip_roll_*`
- `human_scale_table` 里的腿长相关项

### 11.2 如果腿方向怪但落点差不多

优先检查：

- `hip_roll_*` / `knee_pitch_*` / `ankle_roll_*` 的 `rot_offset`

### 11.3 如果上半身扭得怪

优先检查：

- `torso_base_link` 的 `rot_offset`
- `waist_roll_link` 的 `rot_weight`

### 11.4 如果手臂老是飘

优先检查：

- `left_shoulder/right_shoulder`
- `left_elbow/right_elbow`
- `left_wrist/right_wrist`

但建议：

- 在双脚和骨盆已经稳定后再处理

## 12. 快速总结

如果只想记住当前 L1 配置最关键的特点，可以记下面这些：

1. 当前 `smplx_to_l1.json` 实际只跑 `table1`。
2. 这份 `table1` 明显优先下肢和根部位置。
3. `waist_roll_link` 更像姿态参考点，而不是强位置点。
4. 上肢现在属于“跟随型约束”，不是主稳定约束。
5. `table2` 像一个未来可启用的姿态 refinement 阶段。
