# GMR 原理、操作流程与 IK 配置说明

## 1. 文档目的

这份文档用于把当前工程里 GMR 的三件事讲清楚：

- GMR 在数学上到底在做什么
- 当前工程里从人体动作到 L1 机器人的实际操作流程是什么
- `ik config` 里的每个字段、每类数据分别代表什么

本文默认当前工作区为：

`/home/dex/beyondmimic_ws`

当前主线主要关注：

- 人体来源：`SMPL-X` 或 `GVHMR`
- 机器人：`L1`
- 主 IK 配置：`GMR/general_motion_retargeting/ik_configs/smplx_to_l1.json`

补充说明：

- BVH 调参流程可参考 [bvh_gmr_alignment_playbook.md](/home/dex/beyondmimic_ws/docs/bvh_gmr_alignment_playbook.md)
- GMR 安装可参考 [gmr_installation_and_pico.md](/home/dex/beyondmimic_ws/docs/gmr_installation_and_pico.md)

## 2. 先用一句话理解 GMR

GMR 可以理解为：

“先把人体每个关键 body 的目标位置和目标姿态准备好，再让机器人通过逆运动学，尽量去贴近这些目标。”

它不是直接把人体关节角抄给机器人，因为：

- 人体骨架和机器人骨架不同
- 关节数量不同
- 关节轴方向不同
- 连杆长度不同
- 机器人有关节限位和运动学约束

所以 GMR 做的是“目标约束匹配”，不是“关节角复制”。

## 3. GMR 的数学原理

### 3.1 GMR 优化的对象是什么

对于某一帧人体动作，GMR 会先构造一批 IK 目标。

每个目标大致是：

- 机器人某个 body
- 要去追踪的人体某个 body
- 追踪位置的权重
- 追踪姿态的权重
- 在人体 body 上额外加的平移偏移
- 在人体 body 上额外加的旋转偏移

然后 GMR 会求机器人关节变量的增量 `Δq`，使机器人尽量满足这些目标。

可以把它近似理解为最小化下面这个目标函数：

```text
min over Δq:

sum_i w_pos_i * || p_i(q) - p_i* ||^2
+ sum_i w_rot_i * || rot_error_i(q, R_i*) ||^2
+ λ * ||Δq||^2
```

其中：

- `q` 是机器人当前姿态
- `p_i(q)` 是机器人第 `i` 个 body 在当前姿态下的位置
- `p_i*` 是这个 body 对应的人体目标位置
- `R_i*` 是这个 body 对应的人体目标姿态
- `w_pos_i` 是位置权重
- `w_rot_i` 是旋转权重
- `λ` 是阻尼项，对应求解时的 damping

简单说：

- 位置误差越小越好
- 姿态误差越小越好
- 同时不要让单步关节变化过大

### 3.2 为什么要有阻尼

逆运动学在以下场景容易不稳定：

- 目标很多，而且彼此冲突
- 某些姿态接近奇异位形
- 机器人关节轴和人体目标差别很大

所以 GMR 在求解时会加入阻尼，避免解发散或者抖动过大。

在当前实现里，这些核心逻辑在：

- [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L231)

### 3.3 GMR 不是直接用原始人体数据

在真正进入 IK 之前，GMR 还会先对人体目标做三类处理：

1. 缩放
2. 姿态偏移
3. 位置偏移

这样做的原因是：

- 人和机器人比例不同
- 人体坐标轴和机器人 body 坐标轴不一致
- 某些“跟踪点”不应该正好落在人体关节中心，而应该偏到更适合机器人 link 的位置

这些预处理对应代码：

- 缩放： [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L311)
- 偏移： [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L336)

## 4. 当前实现里的数据流

### 4.1 输入的人体动作是什么格式

GMR 内部把每一帧人体动作理解成：

```text
{
  human_body_name: [global_translation_xyz, global_rotation_quaternion]
}
```

其中旋转默认使用四元数，顺序是：

`wxyz`

这点非常重要，因为很多外部库默认是：

`xyzw`

如果顺序写错，姿态会完全错误。

### 4.2 机器人输出是什么

每一帧机器人动作最终会变成：

- 根平移
- 根旋转
- 各关节位置

在代码里，`retarget()` 返回的是机器人 `qpos`：

- [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L277)

## 5. 当前工程里的实际操作流程

下面用当前主线 `GVHMR -> GMR -> L1` 来说明。

### 5.1 总流程

```text
视频
-> GVHMR 输出人体动作
-> GMR 读取人体动作
-> 按 ik_config 构造目标
-> IK 求解机器人姿态
-> 导出 pkl
-> 再转 csv / npz
```

### 5.2 GMR 内部单帧流程

对于人体的每一帧，GMR 主要做下面几步：

1. 读取当前帧人体各 body 的全局位置和全局旋转
2. 按 `human_scale_table` 对人体局部骨段长度做缩放
3. 按 `rot_offset` 旋转人体 body 坐标系
4. 按 `pos_offset` 在人体 body 局部坐标系里加平移偏移
5. 把处理后的目标写入 IK task
6. 求解机器人当前帧的 IK
7. 输出该帧机器人 `qpos`

对应代码：

- 加载配置： [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L59)
- 建任务： [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L149)
- 更新目标： [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L208)
- 执行求解： [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L231)

### 5.2.1 `update_targets()` 现在到底在做什么

当前代码入口是：

- [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py)

`update_targets()` 的作用不是直接求解 IK，而是：

- 把这一帧人体动作先处理成“机器人要追的目标位姿”
- 然后把这些目标写进 `mink.FrameTask`

按执行顺序看，它做了 4 层处理。

#### 第 1 步：把输入统一成 numpy

```python
human_data = self.to_numpy(human_data)
```

作用：

- 把每个 body 的 `position` 和 `quaternion` 统一转成 `numpy.ndarray`
- 这样后面才能稳定做缩放、旋转和矩阵运算

这一步没有改变几何含义，只是做数据标准化。

#### 第 2 步：按 `human_scale_table` 做局部骨段缩放

```python
human_data = self.scale_human_data(
    human_data, self.human_root_name, self.human_scale_table
)
```

这里最关键的是：

- 不是把整个人体所有点统一乘一个数
- 而是先以 `human_root_name` 为参考，计算每个 body 相对 root 的局部位移，再按 body 自己的缩放因子缩放

可以近似写成：

```text
p_root' = s_root * p_root
p_i' = p_root' + s_i * (p_i - p_root)
q_i' = q_i
```

其中：

- `p_i` 是人体某个 body 的世界坐标位置
- `s_i` 是 `human_scale_table[body_name]`
- `q_i` 是这个 body 的旋转，缩放步骤里不改旋转

它的目的，是把人体骨段长度近似改成更接近机器人结构的长度比例。

#### 第 3 步：生成一套共享 target

这里要特别注意当前官方实现的真实行为。

```python
human_data = self.offset_human_data(human_data, self.pos_offsets1, self.rot_offsets1)
```

也就是说，当前官方代码里：

- 只用 `pos_offsets1 / rot_offsets1` 处理人体目标
- 处理完后得到唯一的一套 `human_data`
- 这同一套目标会同时喂给 `tasks1` 和 `tasks2`

因此在官方实现中：

- `ik_match_table2` 确实会参与第二轮求解
- 但 `ik_match_table2` 里的 `pos_offset / rot_offset` 并不会单独生成第二套 target

换句话说，官方代码的两阶段 IK 是：

- 两轮 task / 两轮权重
- 一套共享 target

`offset_human_data()` 里做了两件事：

1. 先对 body 旋转叠加 `rot_offset`
2. 再把 `pos_offset` 当成 body 局部坐标系里的偏移，旋转到世界系后加到位置上

可以近似理解成：

```text
q_i^target = q_i * q_offset
p_i^target = p_i + R(q_i^target) * Δp_local
```

其中：

- `Δp_local` 就是 `pos_offset`
- `R(q_i^target)` 表示目标 body 当前朝向对应的旋转矩阵

所以 `pos_offset` 不是世界坐标里的直接平移，而是：

- “在这个 body 自己的局部坐标系里，往前/往侧/往上偏一点”

这也是为什么调 `pos_offset` 时，看起来像是在改“局部抓取点”。

#### 第 4 步：应用地面偏移，并写入两轮 task

```python
human_data = self.apply_ground_offset(human_data)
...
if offset_to_ground:
    human_data = self.offset_human_data_to_ground(human_data)
```

这里有两层：

- `apply_ground_offset()`：减去 `self.ground_offset`
- `offset_human_data_to_ground()`：如果开启，就把整帧动作整体抬到地面上方一点

然后才真正写入 task：

```python
task.set_target(mink.SE3.from_rotation_and_translation(mink.SO3(rot), pos))
```

意思是：

- 每个 `FrameTask` 都会拿到一个 SE(3) 目标
- 这个目标包含位置 `pos` 和旋转 `rot`

所以 `update_targets()` 的结果可以一句话总结成：

- 它把原始人体姿态变成一套共享的 SE(3) 目标，再同时写入第一轮和第二轮 task

### 5.2.2 `retarget()` 的数学原理是什么

`retarget()` 的逻辑分两层：

1. 先调用 `update_targets()`，把这一帧的目标准备好
2. 再按 `table1 -> table2` 两轮差分 IK 依次求解

代码入口在：

- [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py)

#### 第一轮 IK

```python
vel1 = mink.solve_ik(
    self.configuration, self.tasks1, dt, self.solver, self.damping, self.ik_limits
)
self.configuration.integrate_inplace(vel1, dt)
```

这里的 `solve_ik()` 不是一次性直接求最终关节角，而是在当前姿态附近求一个“小步长”的关节速度/增量。

可以把它近似理解为一个带阻尼的加权最小二乘问题：

```text
min_v  Σ_i || W_i (J_i(q) v - ξ_i) ||^2 + λ ||v||^2
```

其中：

- `q` 是当前机器人关节配置
- `v` 是这一小步要求出来的关节速度
- `J_i(q)` 是第 `i` 个 task 对当前配置的雅可比
- `ξ_i` 是当前 task 的位姿误差
- `W_i` 由 `position_cost` 和 `orientation_cost` 体现
- `λ` 对应阻尼，防止奇异位形附近发散

求出 `v` 之后，再做：

```text
q <- Integrate(q, v, dt)
```

也就是把这一小步积分进当前机器人姿态。

#### 最简流程图：`task error -> Jacobian -> vel -> qpos`

如果只想抓住最核心的量之间关系，可以看这张最简图：

```text
human_data
  -> update_targets()
  -> 得到每个 FrameTask 的目标 SE(3)

当前机器人配置 q
  + task 目标
  -> 计算 task error ξ
  -> 计算 Jacobian J(q)
  -> solve_ik(...)
  -> 得到小步更新 vel
  -> integrate_inplace(vel, dt)
  -> 得到新的机器人配置 qpos
```

也可以压缩成一行：

```text
target + 当前 q -> error ξ + Jacobian J(q) -> vel -> 积分 -> 新 qpos
```

这里四个量各自代表：

- `task error ξ`
  - 当前机器人 frame 和目标 frame 之间还差多少
- `Jacobian J(q)`
  - 当前关节动一点，会让目标 frame 怎么变化
- `vel`
  - 这一小步应该怎样调整关节
- `qpos`
  - 把这一步积分进去之后得到的新姿态

所以 IK 最终要的仍然是姿态 `qpos`，只是中间先经过了“求速度增量再积分”这一步。

#### 为什么要 while 循环多次

```python
while curr_error - next_error > 0.001 and num_iter < self.max_iter:
```

原因是单次差分 IK 往往只能把误差降一部分。

所以当前实现会：

1. 先求一次
2. 看误差是否还有明显下降
3. 如果还能降，就继续迭代
4. 直到：
   - 误差下降不到 `0.001`
   - 或达到 `max_iter`

这本质上是：

- 在同一帧内做局部迭代优化
- 不是跨帧滤波

#### 第二轮 IK 在数学上意味着什么

第二轮并不是把机器人重置回原始姿态再求一次。

它是：

1. 先保留第一轮求解后的当前机器人配置
2. 再拿同一套共享 target 和 `tasks2`
3. 从这个新起点继续做一次差分 IK

也就是：

```text
q0 --(table1 solve)--> q1 --(table2 solve)--> q2
```

因此第二轮更像：

- refinement
- 局部修正
- 在第一轮已经基本对齐的前提下，再按第二套任务权重把姿态往另一种偏好方向拉

这也是为什么两张表适合做：

- 第一轮主对齐
- 第二轮手臂/末端/姿态精修

### 5.2.3 这段代码和 `ik_match_table` 的关系

把 `update_targets()` 和 `retarget()` 合起来看，每个 `ik_match_table` 条目实际上定义了 3 件事：

1. 追谁
   - `human_body_name`
2. 怎么构造共享目标
   - 在当前官方实现里，实际生效的是 `table1` 的 `pos_offset` 和 `rot_offset`
3. 追多重
   - `position_cost`
   - `orientation_cost`

因此：

- 改 `rot_offset`，本质上是在改目标局部坐标系
- 改 `pos_offset`，本质上是在改这个 body 的局部参考点
- 改权重，才是在改优化器“更在乎谁”
- 在当前官方实现里，如果你只改 `table2` 的 offset，运行效果通常不会像改 `table2` 权重那样直接生效

这三类参数在数学上作用于不同层级，不应混成一回事。

### 5.3 当前 L1 主线用的是哪个配置

当前主线配置文件是：

- [smplx_to_l1.json](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/ik_configs/smplx_to_l1.json)

在这个文件里：

- `use_ik_match_table1 = true`
- `use_ik_match_table2 = true`

也就是说，当前 `SMPL-X -> L1` 主线使用两阶段 IK：`table1` 做主对齐，`table2` 从第一轮结果继续做 refinement。

## 6. IK 配置文件的整体结构

一个典型的 ik config 顶层大致长这样：

```json
{
  "robot_root_name": "...",
  "human_root_name": "...",
  "ground_height": 0.0,
  "human_height_assumption": 1.8,
  "use_ik_match_table1": true,
  "use_ik_match_table2": true,
  "human_scale_table": { ... },
  "ik_match_table1": { ... },
  "ik_match_table2": { ... }
}
```

下面逐个解释。

## 7. 顶层字段的含义

### 7.1 `robot_root_name`

含义：

- 机器人根 body 的名字

作用：

- 作为机器人整体参考 body
- 帮助统一机器人坐标系理解

L1 当前值：

```json
"robot_root_name": "torso_base_link"
```

### 7.2 `human_root_name`

含义：

- 人体源动作里的根 body 名

作用：

- GMR 做局部缩放时，要先从这个 root 出发计算“相对 root 的局部位移”

SMPL-X 当前值：

```json
"human_root_name": "pelvis"
```

BVH 数据里常见的是：

```json
"human_root_name": "Hips"
```

### 7.3 `ground_height`

含义：

- 地面高度补偿项

作用：

- 当前实现里会把它变成 `[0, 0, ground_height]`
- 然后在 `pos_offset` 上做修正

直觉上可以理解为：

- 让目标点和地面参考更对齐
- 避免整体漂浮或整体陷地

### 7.4 `human_height_assumption`

含义：

- 这份配置默认假设的人体身高

作用：

- 如果运行时传了 `actual_human_height`
- 那么 GMR 会计算：

```text
ratio = actual_human_height / human_height_assumption
```

- 再用这个比例整体缩放 `human_scale_table`

对应代码：

- [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L76)

### 7.5 `use_ik_match_table1`

含义：

- 是否启用第一轮 IK 任务表

一般用途：

- 主任务
- 粗对齐
- 主体 body 的主要约束

### 7.6 `use_ik_match_table2`

含义：

- 是否启用第二轮 IK 任务表

一般用途：

- 第二阶段 refinement
- 从第一轮结果继续优化
- 用不同权重做补充修正

当前 L1 主线里它是 `true`，所以第二轮会在第一轮 IK 之后继续参与运行。

### 7.7 `human_scale_table`

含义：

- 每个人体 body 的局部长度缩放系数

注意：

- 它缩放的是“相对 `human_root_name` 的局部位移”
- 不是直接把世界坐标整体乘一个值

当前实现做法是：

1. 先取出 `body_pos - root_pos`
2. 对这个局部向量乘缩放系数
3. 再加回缩放后的 root 位置

对应代码：

- [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L311)

直观理解：

- 小于 `1.0`：缩短这一段的有效 reach
- 等于 `1.0`：保持原样
- 大于 `1.0`：放大这一段的有效 reach

## 8. `ik_match_table` 的结构和每列含义

### 8.1 一行数据的格式

每一行长这样：

```json
"robot_body_name": [
  "human_body_name",
  pos_weight,
  rot_weight,
  [offset_x, offset_y, offset_z],
  [qw, qx, qy, qz]
]
```

可以读成：

“让机器人 `robot_body_name` 去追人体 `human_body_name`，位置和旋转分别按对应权重参与优化，追踪之前先给人体目标加一段局部平移和一段局部旋转。”

### 8.2 第 1 列：`human_body_name`

含义：

- 这个机器人 body 追踪的是人体哪个 body

例子：

```json
"torso_base_link": ["pelvis", ...]
```

意思是：

- 机器人躯干根部主要参考人体骨盆

### 8.3 第 2 列：`pos_weight`

含义：

- 位置误差的权重

越大意味着：

- 优化器越在意“这个机器人 body 要贴近人体目标点”

经验理解：

- 脚、根部往往位置权重较高
- 因为脚的位置对稳定和接地影响大

### 8.4 第 3 列：`rot_weight`

含义：

- 姿态误差的权重

越大意味着：

- 优化器越在意“这个 body 的朝向要像目标朝向”

经验理解：

- 躯干、脚踝、上臂这些经常需要一定姿态约束
- 但如果权重过大，也容易与其它目标冲突

### 8.5 第 4 列：`pos_offset`

含义：

- 在人体 body 的局部坐标系中加的三维平移偏移

注意：

- 它不是直接在世界坐标里加
- 代码会先应用 `rot_offset`
- 再用更新后的姿态把这个局部偏移转到全局坐标

对应代码：

- [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L342)

这意味着：

- `pos_offset` 的方向会跟着 body 朝向一起转

直观作用：

- 把目标点从“人体关节中心”挪到更接近机器人 link 上合适的位置
- 例如从 hip 中心偏到腿 link 一侧

### 8.6 第 5 列：`rot_offset`

含义：

- 在人体 body 原始姿态基础上额外施加的旋转偏移

格式：

- 四元数
- 顺序必须是 `wxyz`

作用：

- 把人体 body 坐标轴转到更适合机器人 body 坐标轴的参考方向

这通常是调参最关键的一项。

因为：

- 人体骨架的局部轴方向和机器人 link 的局部轴方向通常并不一致
- 如果不先把坐标系对齐，机器人就会“追错方向”

## 9. 为什么教程总让你查四元数转换

原因有三个。

### 9.1 `rot_offset` 就是旋转

教程让你看四元数，是因为 `rot_offset` 本质上就是：

- “给目标 body 先转一个固定旋转”

这个固定旋转最稳定的表达方式就是四元数。

### 9.2 人脑更容易想欧拉角，机器更适合存四元数

调参时，人通常会想：

- “这里先绕 x 转 90 度”
- “这里绕 y 再转 -90 度”

所以教程会让你：

1. 先用欧拉角思考
2. 再把欧拉角转成四元数
3. 写回 `rot_offset`

### 9.3 不同库的四元数顺序不同

这是最容易出错的地方。

常见情况：

- SciPy `Rotation.as_quat()` 默认给的是 `xyzw`
- GMR 这里用的是 `wxyz`

所以如果你直接复制 SciPy 的输出，不换顺序，就会错。

## 10. 为什么会有两个 IK table

很多人第一次看到这里都会以为：

- 是不是两份备选配置
- 是不是一份给上半身，一份给下半身

在当前实现里，都不是。

当前代码逻辑是：

1. 先按 `ik_match_table1` 建一批任务并求解
2. 把机器人姿态积分更新
3. 如果开启了 `ik_match_table2`
4. 再从当前机器人姿态继续按 `ik_match_table2` 求解一次

对应代码：

- 第一轮： [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L235)
- 第二轮： [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py#L255)

所以更准确的理解应该是：

- `ik_match_table1` 是第一阶段约束
- `ik_match_table2` 是第二阶段约束

它们常见用途是：

- 第一轮做主对齐
- 第二轮做 refinement
- 或者第一轮更看重位置，第二轮更看重姿态

但并不是所有机器人都必须用两轮。

当前 `smplx_to_l1.json` 里：

```json
"use_ik_match_table1": true,
"use_ik_match_table2": true
```

所以当前 L1 主线会跑两轮：第一轮负责主要位置/姿态对齐，第二轮负责更保守的 refinement。

## 11. 结合 L1 配置看几个具体例子

配置文件：

- [smplx_to_l1.json](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/ik_configs/smplx_to_l1.json)

### 11.1 `torso_base_link -> pelvis`

```json
"torso_base_link": [
  "pelvis",
  120,
  30,
  [0.019749, 0.007998, -0.115557],
  [0.5, -0.5, -0.5, -0.5]
]
```

含义：

- L1 的 `torso_base_link` 去追人体 `pelvis`
- 位置权重很高，说明根部位置很重要
- 姿态也追，但比位置弱
- `rot_offset` 不是单位四元数，说明骨盆坐标系和 L1 躯干根坐标系并不完全一致，需要先做固定对齐

### 11.2 `ankle_roll_l_j6_link -> left_foot`

```json
"ankle_roll_l_j6_link": [
  "left_foot",
  150,
  50,
  [-0.017079, 0.008308, -0.386656],
  [0.5, -0.5, -0.5, -0.5]
]
```

含义：

- 左脚踝 link 追人体左脚
- 位置权重非常高，说明脚落点很关键
- 姿态权重也较高，说明当前版本同时重视脚落点和脚朝向
- `pos_offset` 是在新 L1 XML 坐标系下重新标定后的局部偏移
- `rot_offset` 说明左脚目标坐标系被做过固定旋转

### 11.3 `shoulder_pitch_*_j1_link -> shoulder`

当前 L1 上肢肩部映射使用 `shoulder_pitch_*_j1_link`，不是旧版本里的 `shoulder_roll_*_j2_link`。

```json
"shoulder_pitch_l_j1_link": [
  "left_shoulder",
  24,
  2,
  [-0.063338, 0.139018, -0.286099],
  [0.707107, 0.0, -0.707107, 0.0]
]
```

含义：

- 肩部更直接对应抡臂时的 pitch 语义
- 左肩姿态权重较低，避免下垂时被撑得太开
- 右肩姿态权重更高，用来帮助挥拍阶段右臂向上走

### 11.4 `elbow_pitch_*_j3_link -> elbow`

当前肘部几乎不参与 IK：

```json
"elbow_pitch_l_j3_link": [
  "left_elbow",
  0.001,
  0,
  [-0.292882, 0.354945, -0.569814],
  [1.0, 0.0, 0.0, 0.0]
]
```

含义：

- `position_cost = 0.001` 主要是为了让调试用 motion frame 显示在肘附近
- `orientation_cost = 0`，不让肘部 frame 强行控制整条手臂
- 当前手臂主要由 shoulder + wrist 控制

### 11.5 `wrist_roll_*_j7_link -> wrist`

当前 wrist 只追位置，不追朝向：

```json
"wrist_roll_r_j7_link": [
  "right_wrist",
  32,
  0,
  [-0.15914, -0.10727, -0.632144],
  [-0.0, 0.0, 0.0, -1.0]
]
```

含义：

- 关闭 wrist 朝向约束可以减少挥拍时 `WRIST_YAW` / `WRIST_ROLL` 贴限位
- wrist 仍保留位置约束，用来控制手部轨迹
- 如果手臂下垂或挥拍方向不自然，优先调 shoulder/wrist 的位置偏移和权重，不优先加强 elbow

### 11.6 `waist_yaw_link`

```json
"waist_yaw_link": [
  "spine3",
  0,
  0,
  [0.0, 0.0, 0.0],
  [1.0, 0.0, 0.0, 0.0]
]
```

含义：

- 这行虽然存在，但位置权重和姿态权重都为 `0`
- 当前实现里它不会参与求解

也就是说：

- 配置里可以保留一行做占位
- 但只要两个权重都为 `0`，这行不会生效

## 12. 实际调参时应该怎么改

### 12.1 调参优先顺序

建议按这个顺序：

1. `rot_offset`
2. `human_scale_table`
3. `pos_offset`
4. `pos_weight / rot_weight`

原因：

- 如果坐标轴都没对齐，先调权重通常没有意义
- 如果比例不合适，后面位置再怎么追也会怪

### 12.2 为什么先调 `rot_offset`

因为很多“看起来像位置不对”的问题，本质上是：

- 坐标系方向不一致

例如：

- 腿朝向完全别扭
- 手腕方向翻转
- 脚板角度非常奇怪

这种问题通常优先怀疑 `rot_offset`。

### 12.3 什么时候调 `pos_offset`

当你发现：

- 方向已经大体正确
- 但目标点总是落在不合适的位置

这时再去调 `pos_offset` 更合适。

### 12.4 什么时候调权重

当你发现：

- 多个约束互相拉扯
- 某个 body 追得太死，导致别处变差
- 某个 body 完全没被重视

这时再去调 `pos_weight` 和 `rot_weight`。

## 13. 当前工程的推荐操作流程

### 13.1 跑通主线

先确保下面这条链路是通的：

```text
GVHMR -> GMR -> CSV -> NPZ
```

也就是先确认：

- GMR 能正常读人体动作
- L1 能正常输出 `pkl`
- 导出 CSV 没问题

### 13.2 再做 IK 调参

调参时推荐：

1. 先固定一个测试动作
2. 每次只改 1 到 2 个 link
3. 每轮都保留结果文件便于对比

推荐的第一帧调参命令如下：

```bash
cd /home/dex/beyondmimic_ws/GMR

/opt/anaconda3/bin/conda run -n gmr mjpython scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file /home/dex/beyondmimic_ws/GVHMR/outputs/demo/tennis/hmr4d_results.pt \
  --robot l1 \
  --motion_frame_scale 0.35 \
  --show_target_names \
  --target_names pelvis,left_foot,right_foot \
  --freeze_first_frame
```

这条命令的用途是：

- 固定在第 1 帧
- 放大动作目标坐标系
- 显示目标名称
- 只看 `pelvis`、`left_foot`、`right_foot` 三个关键目标

如果后面要看更多目标，可以把 `--target_names` 改成例如：

```text
pelvis,left_hip,left_knee,left_foot,right_hip,right_knee,right_foot
```

### 13.3 观察时要分清两件事

你需要同时看：

- 人体目标坐标系
- 机器人原始 body 坐标系

因为调 `rot_offset` 本质上就是在做：

- “把人体目标坐标系转到机器人 body 坐标系”

### 13.4 用 MuJoCo 参考 frame 校准手臂坐标系

当你希望手臂 motion frame 和 MuJoCo 里的机器人参考 frame 尽量同向时，推荐按下面这个顺序做：

1. 在可视化里同时显示
   - 人体目标坐标系
   - MuJoCo 机器人参考坐标系
   - 参考骨架线
2. 先只看一条测试动作的前几帧，最好是第一帧附近的 5 到 8 帧平均。
3. 先调 `rot_offset`，让三轴方向大致一致，再调 `pos_offset`，让目标原点靠近参考原点。
4. 调整顺序建议是：
   - 先肩
   - 再肘
   - 最后腕
   这样可以避免手腕代偿把肩肘带歪。

这里可以把每个关节的校准理解成两步：

```text
R_delta = R_target^{-1} * R_robot
p_local = R_robot^{-1} * (p_robot - p_target)
```

含义是：

- `R_target`：人体 motion frame 的当前朝向
- `R_robot`：MuJoCo 中机器人参考 body 的朝向
- `R_delta`：把人体坐标系转到机器人坐标系需要补的旋转
- `p_local`：把世界平移误差换算成目标局部坐标系里的 `pos_offset`

实操里有两个经验点很重要：

- 先把方向调对，再调位置
- `table1` 和 `table2` 如果仍然共用同一套官方 target 流程，最终校准值最好保持同步，避免两张表看的是两套不一致的手臂语义

如果你只是想验证手臂坐标系对齐是否变好，推荐配合下面这些参数看：

```bash
--show_target_names
--show_reference_skeleton
--robot_reference_names shoulder_roll_r_j2_link,elbow_pitch_r_j3_link,wrist_roll_r_j7_link
--frame_compare_pairs right_shoulder:shoulder_roll_r_j2_link,right_elbow:elbow_pitch_r_j3_link,right_wrist:wrist_roll_r_j7_link
```

对齐的判断标准可以简单记成三条：

- 三轴方向大致同向
- 原点距离明显缩小
- 视觉上不再出现明显的掌心翻反、前臂拧死、肩肘代偿

## 14. 常见误区

### 14.1 误区一：GMR 是复制人体关节角

不是。

GMR 是：

- 构造目标
- 做 IK 优化
- 求一个机器人可执行的姿态

### 14.2 误区二：`human_scale_table` 是全局缩放

不是。

它主要作用于：

- 相对人体 root 的局部位移

### 14.3 误区三：`pos_offset` 是世界坐标偏移

不是。

它是：

- 先定义在局部坐标系里
- 再根据当前旋转转到全局坐标

### 14.4 误区四：两个 table 是两份独立备选方案

不是。

在当前实现里它们是：

- 两阶段顺序求解

### 14.5 误区五：四元数随便写顺序都行

不行。

当前 GMR 配置里要的是：

`wxyz`

## 15. 快速总结

如果只记住最关键的几句话，可以记下面这些：

1. GMR 的本质是“带权重的多目标逆运动学”。
2. `ik_match_table` 的每一行都在说“机器人哪个 body 去追人体哪个 body，怎么追，追多重”。
3. `rot_offset` 是最关键的坐标系对齐参数，通常最先调。
4. `pos_offset` 是局部坐标系里的目标点偏移，不是世界坐标直接平移。
5. 两个 IK table 在当前实现里代表两阶段求解，不是两份候选配置。
6. 当前 `SMPL-X -> L1` 主线启用了 `ik_match_table1` 和 `ik_match_table2` 两阶段求解。
7. 当前配置里的四元数顺序是 `wxyz`，不是很多库默认的 `xyzw`。

## 16. 相关文件入口

- GMR 主实现： [motion_retarget.py](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/motion_retarget.py)
- L1 主 IK 配置： [smplx_to_l1.json](/home/dex/beyondmimic_ws/GMR/general_motion_retargeting/ik_configs/smplx_to_l1.json)
- GMR 官方配置说明补充： [DOC.md](/home/dex/beyondmimic_ws/GMR/DOC.md)
- BVH 对齐调参流程： [bvh_gmr_alignment_playbook.md](/home/dex/beyondmimic_ws/docs/bvh_gmr_alignment_playbook.md)
