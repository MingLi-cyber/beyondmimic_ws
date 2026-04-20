# Ready/Wander 改动工作流（核心实现链路）

本文档用于复盘并复用你在 `pm01_native_sdk` 中实现 `ready` 与 `wander` 的核心改动流程。  
组织方式按“工作流阶段”展开，不按 raw diff 堆砌。

## 对外接口变更点（先看）

1. 新增 motion 状态：`ready`、`wander`
2. 新增 runner 名称：`ready_runner`、`wander_runner`
3. 新增参数 tag：`ready`、`wander`，并分别绑定到对应 YAML 配置

---

## 阶段1：状态机接线（让 ready/wander 可被切换）

### 1. 目的

把 `ready` 和 `wander` 纳入现有 motion task 状态机，形成可切换闭环：`pd_stand -> ready -> wander`。

### 2. 新增/修改文件清单

- `assets/config/pm01_edu/mode.yaml`
- `assets/config/pm01_edu/task_motion/default.yaml`

### 3. 关键字段或关键函数

- `mode.yaml`
  - 在 `robot` 与 `sim` 模式下新增：
    - `tag: ready`, `scope: ready/default`
    - `tag: wander`, `scope: wander/default`
- `task_motion/default.yaml`
  - 将 `pd_stand` 的可切换目标从旧状态替换为 `ready`
  - 新增 `motion: ready`
    - `runner.name: ready_runner`
    - `param_tag: ready`
    - `manual_transition` 包含 `wander`
    - 按键：`[ RB, A ]`
  - 新增 `motion: wander`
    - `runner.name: wander_runner`
    - `param_tag: wander`
    - 按键：`[ RB, Y ]`

### 4. 与前后阶段的依赖关系

- 前置依赖：无（这是入口接线层）
- 后续依赖：
  - 阶段2需要提供 `ready/wander` 的参数定义与 YAML 内容
  - 阶段3/4需要 runner 名称与 `param_tag` 已可解析

---

## 阶段2：参数与配置（让 runner 有可加载参数）

### 1. 目的

定义 `ready` 与 `wander` 的配置结构和参数类型，建立“YAML -> Param 类 -> Runner 读取”的通道。

### 2. 新增/修改文件清单

- `assets/config/pm01_edu/ready/default.yaml`
- `assets/config/pm01_edu/wander/default.yaml`
- `src/data/_param/ready_param/ready_param.h`
- `src/data/_param/wander_param/wander_param.h`

### 3. 关键字段或关键函数

- `ready/default.yaml`
  - 轨迹入口：`trajectory_file_npz`
  - 过渡时长：`duration`
  - 安全阈值：`initial_joint_position_bias_threshold`
  - 控制目标关节序列：`joint_names`
  - PD 参数：`joint_stiffness`、`joint_damping`
- `wander/default.yaml`
  - 策略模型：`policy_file`
  - 轨迹文件：`trajectory_file_npz`
  - 关节域：`joint_names`、`default_joint_pos`
  - PD 参数：`joint_stiffness`、`joint_damping`
  - 观测定义：`observation_names`、`observation_history_lengths`
  - 动作定义：`action_scale`、`resident_control`
- `ReadyParam`
  - 与 `ready` tag 绑定，声明轨迹/关节/PD/阈值/持续时间等加载项
- `WanderParam`
  - 与 `wander` tag 绑定，声明策略、轨迹、观测与动作缩放相关加载项

### 4. 与前后阶段的依赖关系

- 前置依赖：阶段1中的 `param_tag: ready/wander` 已接入
- 后续依赖：
  - 阶段3依赖 `ReadyParam + ready/default.yaml`
  - 阶段4依赖 `WanderParam + wander/default.yaml`

---

## 阶段3：Ready Runner 实现（平滑进入姿态）

### 1. 目的

在进入策略前完成“安全、平滑”的姿态过渡：从当前姿态插值到参考轨迹首帧。

### 2. 新增/修改文件清单

- `src/runner/ready/CMakeLists.txt`
- `src/runner/ready/include/ready/ready_runner.h`
- `src/runner/ready/src/ready_runner.cc`

### 3. 关键字段或关键函数

- 入口与注册
  - `REGISTER_RUNNER(ReadyRunner, "ready_runner", kMotion)`
- `Enter()`
  - 依据 `param_tag_` 创建 `ReadyParam`
  - 建立 `policy joint -> deploy joint` 映射
  - 加载轨迹 `joint_pos`，校验维度与空值
  - 构造控制参数 `kp/kd` 与目标位姿 `q_goal_`
  - 安全检查 `CheckJointPositionBias()`；在非仿真下支持按条件强制进入
- `Run()`
  - 每周期执行五次插值 `QuinticInterpolate(q_init_, q_goal_, ...)`
  - 输出 `SetCommand(q_cmd_, qd_cmd_, kp_, kd_, tau_ff_cmd_)`
- 扭矩前馈
  - `tau_ff_cmd_` 在 ready 中为全零，ready 角色定位为 PD 平滑过渡

### 4. 与前后阶段的依赖关系

- 前置依赖：阶段2中 ready 参数可加载且轨迹资源可读
- 后续依赖：
  - 阶段4默认从 ready 后进入 wander
  - 阶段5需要保证编译系统能包含 `src/runner/ready`

---

## 阶段4：Wander Runner 实现（观测 -> 推理 -> 控制）

### 1. 目的

将策略执行流程完整落地：构造观测、调用 MNN 推理、生成关节目标并发送控制命令。

### 2. 新增/修改文件清单

- `src/runner/wander/CMakeLists.txt`
- `src/runner/wander/include/wander/wander_runner.h`
- `src/runner/wander/src/wander_runner.cc`
- `src/runner/wander/include/wander/wander_obs_registry.h`
- `src/runner/wander/src/wander_obs_registry.cc`

### 3. 关键字段或关键函数

- 入口与注册
  - `REGISTER_RUNNER(WanderRunner, "wander_runner", kMotion)`
- `Enter()`
  - 参数加载与周期校验
  - 建立关节映射，加载 `kp/kd/default_joint_pos/action_scale`
  - 加载 `policy.mnn` 与轨迹 `joint_pos/joint_vel/body_quat_w`
  - 观测维度总和检查（当前实现固定期待 129）
  - 初始化历史观测 buffer 与 yaw 对齐基准
- `Run()`
  - 主循环：`CalculateObservation()` -> `CalculateMotorCommand()` -> `SendMotorCommand()`
- `CalculateObservation()`
  - 按 `observation_names` 从注册表取观测
  - 按 `observation_history_lengths` 组织历史拼接
- `wander_obs_registry`
  - 当前观测项实现：`command`、`motion_anchor_ori_b`、`base_ang_vel`、`joint_pos`、`joint_vel`、`actions`
- `CalculateMotorCommand()`
  - 推理：`mlp_net_->Inference(obs)`
  - 动作缩放：`scaled_action = action * action_scale`
  - 输出目标：
    - `resident_control=true`：残差跟踪 `q_ref + scaled_action`
    - `resident_control=false`：直接模式 `q_default + scaled_action`
- `SendMotorCommand()`
  - 当前实现 `tau_ff_des_` 为全零，仅发送 PD + q_des

### 4. 与前后阶段的依赖关系

- 前置依赖：
  - 阶段1已接入 `wander_runner` 与 `param_tag: wander`
  - 阶段2已提供策略/轨迹/观测参数
  - 阶段3提供更平滑的进入路径
- 后续依赖：
  - 阶段5保障模型与轨迹资源存在、构建目标可编译

---

## 阶段5：资源与构建约束（模型/轨迹/编译入口）

### 1. 目的

保证运行时依赖完整，并明确“最小可编译入口”和构建行为。

### 2. 新增/修改文件清单

- `assets/config/pm01_edu/wander/policies/policy.mnn`
- `assets/config/pm01_edu/wander/trajectories/walk_wander_pm01.npz`
- `assets/config/pm01_edu/wander/policies/.gitkeep`
- `src/runner/ready/CMakeLists.txt`
- `src/runner/wander/CMakeLists.txt`

### 3. 关键字段或关键函数

- 资源路径约束
  - `wander/default.yaml` 中：
    - `policy_file: "wander/policies/policy.mnn"`
    - `trajectory_file_npz: "wander/trajectories/walk_wander_pm01.npz"`
  - `ready/default.yaml` 中：
    - `trajectory_file_npz: "wander/trajectories/walk_wander_pm01.npz"`
- 构建接入约束
  - `src/runner/CMakeLists.txt` 自动扫描 runner 子目录
  - 可通过 `ENGINEAI_ROBOTICS_USED_RUNNERS` 按 runner 名选择性编译
  - `ready/wander` 目录具备独立 `CMakeLists.txt`，满足自动编译接入条件

### 4. 与前后阶段的依赖关系

- 前置依赖：阶段2/3/4已定义对应配置字段与加载逻辑
- 收束关系：本阶段把“配置、代码、资源、构建”闭环固化，避免运行时报错（缺模型、缺轨迹、runner 未编译）

---

## 执行顺序建议（可直接复用）

1. 先做阶段1接线，让状态机认识 `ready/wander`
2. 再做阶段2参数定义，保证 runner 可读配置
3. 实现阶段3 ready（先解决进入策略前的过渡与安全）
4. 实现阶段4 wander（观测/推理/控制主链路）
5. 最后做阶段5资源与构建检查，闭环验证

这个顺序的核心原因是：先打通“可切状态 + 可加载参数”，再写控制逻辑，最后用资源和构建把运行条件收口。
