# BeyondMimic 项目结构说明

## 1. 文档目的

这份文档用于说明当前工作区中 `GVHMR`、`GMR`、`whole_body_tracking`、`motion_tracking_controller` 四部分之间的关系，以及它们与 BeyondMimic 论文流程的对应关系。

当前工作区根目录如下：

- `/home/dex/beyondmimic_ws/GVHMR`
- `/home/dex/beyondmimic_ws/GMR`
- `/home/dex/beyondmimic_ws/whole_body_tracking`
- `/home/dex/beyondmimic_ws/motion_tracking_controller`

## 2. 整体流程

当前项目的主流程可以概括为：

1. `GVHMR` 从视频恢复人体动作。
2. `GMR` 将人体动作重定向为机器人参考动作。
3. `whole_body_tracking` 在 Isaac Lab 中训练 motion tracking policy。
4. `motion_tracking_controller` 加载导出的 ONNX policy，在 MuJoCo 或真机上执行推理与控制。

可以理解为：

- `GVHMR + GMR` 负责生成参考动作
- `whole_body_tracking` 负责训练策略
- `motion_tracking_controller` 负责部署策略

## 3. 各模块职责

### 3.1 GVHMR

`GVHMR` 的作用是从输入视频恢复人体运动结果。

它输出的通常是人体运动预测文件，例如：

- `hmr4d_results.pt`

这一层解决的是“从视频中拿到人怎么动”。

### 3.2 GMR

`GMR` 的作用是把人体动作重定向到目标机器人。

在当前工作流中，它负责：

- 读取 `GVHMR` 产生的人体运动
- 根据机器人配置进行重定向
- 输出机器人侧动作文件
- 再转换成 `csv`

这一层解决的是“把人的动作映射成机器人参考动作”。

### 3.3 whole_body_tracking

`whole_body_tracking` 是 BeyondMimic 的 motion tracking 训练部分。

它负责：

- 读取 `csv / npz` 形式的机器人参考动作
- 在 Isaac Lab 中构建 tracking 环境
- 定义 observation、reward、termination
- 训练一个 tracking policy
- 导出 ONNX 模型用于部署

这一层解决的是“让机器人在物理仿真中学会跟踪参考动作”。

需要特别说明的是：

- 这里训练的是 `motion tracking policy`
- 不是直接播放动作序列
- 也不是简单监督拟合关节角
- 而是在物理仿真中通过 RL 学一个闭环控制策略

### 3.4 motion_tracking_controller

`motion_tracking_controller` 是 BeyondMimic 的 motion tracking 推理与部署部分。

它负责：

- 加载 `whole_body_tracking` 导出的 ONNX policy
- 读取 ONNX metadata 中保存的关节顺序、阻抗等参数
- 组织与训练时一致的 observation
- 在 MuJoCo 或真机中执行策略推理

它本质上是：

- `whole_body_tracking` 的下游部署模块
- 不是训练模块
- 也不是参考动作生成模块

这一层解决的是“如何把训练好的 tracking policy 跑起来”。

## 4. 与论文流程的对应关系

结合 BeyondMimic 论文，当前工作区大致对应如下：

| 论文模块 | 当前工作区对应部分 | 当前状态 |
|---|---|---|
| 从视频得到人体动作 | `GVHMR` | 已接入 |
| 将人体动作转成机器人动作 | `GMR` | 已接入 |
| Motion tracking policy 训练 | `whole_body_tracking` | 已接入 |
| Motion tracking policy 推理 / 部署 | `motion_tracking_controller` | 已接入 |

因此，当前工作区已经覆盖了论文中与 `motion tracking` 主线直接相关的核心链路。

## 5. 当前需要注意的理解

虽然 `whole_body_tracking` 的 README 中提到了论文里的 “guided diffusion-based controllers”，但就当前工作区的代码组织来看：

- `whole_body_tracking` 主要覆盖的是 motion tracking training
- `motion_tracking_controller` 主要覆盖的是 motion tracking inference / deployment

也就是说，当前已经明确落地的是：

- reference motion 生成
- tracking policy 训练
- ONNX 导出
- MuJoCo / 真机侧推理执行

从代码结构上看，当前最清晰、最稳定的主线应理解为：

- 一个完整的 motion tracking 系统
- 而不是“论文所有模块都已经在当前工作区完整复现”

## 6. 当前项目状态

就目前工作进展而言，已经完成：

- `PM01` 在 `whole_body_tracking` 中的接入
- `PM01` 行走动作训练链路打通
- `PM01` 训练、回放、导出流程验证
- `motion_tracking_controller` 模块加入当前项目结构

目前仍在继续推进的主要内容包括：

- `MuJoCo` 侧联调与验证
- 动作质量的进一步优化
- 多动作训练与更复杂技能扩展

## 7. 当前一句话总结

当前工作区已经形成了一条完整主线：

`GVHMR` 生成人体动作，`GMR` 重定向到机器人，`whole_body_tracking` 训练 tracking policy，`motion_tracking_controller` 部署该策略到 MuJoCo 或真机。
