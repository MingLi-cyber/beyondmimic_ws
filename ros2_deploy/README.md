# ros2_deploy

ROS 2 Humble 下的 PM01 部署工作区（当前主路径：`mimic_policy`）。

## 工程结构

```text
ros2_deploy/
├── src/
│   ├── dexe_interfaces/                 # joint/chassis/... 消息接口（普通目录，不再作为子模块）
│   ├── simulation/
│   │   ├── mujoco/                      # package: mujoco_simulator
│   │   └── assets/                      # config + robot 资源
│   └── deploy/
│       ├── robo_deploy/
│       │   └── launch/                  # sim_deploy.launch.py / real_deploy.launch.py
│       ├── script/
│       │   └── ros2_deploy.py           # mimic policy + 状态机
│       └── config/
│           └── pm01/
│               ├── mimic_assets/
│               │   └── motions/
│               │       ├── fight/
│               │       │   ├── pt/
│               │       │   └── trajectory/
│               │       └── wander/
│               │           ├── pt/
│               │           └── trajectory/
│               └── param/
│                   └── mimic_policy.yaml
├── script/
│   └── build.sh
└── third_party/
```

## 重要文件位置

- `fight` 模型：`src/deploy/config/pm01/mimic_assets/motions/fight/pt/policy.pt`
- `fight` 轨迹：`src/deploy/config/pm01/mimic_assets/motions/fight/trajectory/fight_pm01.npz`
- `wander` 模型：`src/deploy/config/pm01/mimic_assets/motions/wander/pt/policy.pt`
- `wander` 轨迹：`src/deploy/config/pm01/mimic_assets/motions/wander/trajectory/wander_pm01.npz`
- 推理配置：`src/deploy/config/pm01/param/mimic_policy.yaml`

## 首次构建 / 更新后构建

```bash
cd /home/dex/beyondmimic_ws/ros2_deploy
source /opt/ros/humble/setup.bash
./script/build.sh
source /home/dex/beyondmimic_ws/ros2_deploy/install/setup.bash
```

## 每个新终端

```bash
source /opt/ros/humble/setup.bash
source /home/dex/beyondmimic_ws/ros2_deploy/install/setup.bash
```

可选检查：

```bash
ros2 pkg list | grep -E '^(robo_deploy|mujoco_simulator|joint_interfaces)$'
```

## 仿真启动（默认手柄状态机）

```bash
ros2 launch robo_deploy sim_deploy.launch.py
```

默认行为：

- 固定 `product:=pm01`
- 固定启动 `/joy` 输入
- 默认动作 `wander`
- 使用 `mimic_policy` 控制后端

指定动作示例：

```bash
ros2 launch robo_deploy sim_deploy.launch.py \
  motion:=fight \
  policy_path:=src/deploy/config/pm01/mimic_assets/motions/fight/pt/policy.pt \
  trajectory_path:=src/deploy/config/pm01/mimic_assets/motions/fight/trajectory/fight_pm01.npz
```

## 真机部署步骤（重点）

`real_deploy.launch.py` 当前是“无手柄、直接进策略、结束自动回 PD_STAND”。

### 1) 机器人侧准备

1. 机器人先进入自身 PD 站立模式（官方流程）。
2. 清场，确保机器人周围安全。
3. 进入关节桥接模式（官方说明示例按键：`BACK + A`）。

### 2) PC 侧启动

```bash
cd /home/dex/beyondmimic_ws/ros2_deploy
source /opt/ros/humble/setup.bash
source /home/dex/beyondmimic_ws/ros2_deploy/install/setup.bash

ros2 launch robo_deploy real_deploy.launch.py \
  motion:=fight \
  policy_path:=src/deploy/config/pm01/mimic_assets/motions/fight/pt/policy.pt \
  trajectory_path:=src/deploy/config/pm01/mimic_assets/motions/fight/trajectory/fight_pm01.npz
```

### 3) 真机运行行为

- 不订阅 `/joy`，不走手柄状态机。
- 节点启动后直接进入 `policy` 执行。
- tracking 轨迹播放结束后自动切回 `PD_STAND`。

### 4) 结束流程

1. 停止 launch（`Ctrl+C`）。
2. 机器人侧切回 PD 站立或 Passive。

## 仿真手柄状态机（仅 sim）

主流程：

`idle -> passive -> pd_stand -> ready -> policy`

按键：

- `LB + RB`：任意状态 -> `passive`
- `LB + START`：`passive` -> `idle`
- `LB + A`：`passive` -> `pd_stand`
- `RB + A`：`pd_stand` -> `ready`
- `RB + Y`：进入/切换 `fight` 并进入 `policy`
- `RB + X`：仅在 `ready` 状态进入 `wander` 并进入 `policy`
- `LB + A`：`ready/policy` -> `pd_stand`

说明：

- `motion:=...` 只决定启动时初始动作。
- `wander` 必须先到 `ready` 再按 `RB+X`。
- 按键映射支持 `auto`（dinput/xinput 自动匹配）。

## 什么时候需要重新编译 / 重新 source

需要重新 `source`：

- 每次新开终端。
- 每次执行完 `./script/build.sh`。
- 切换过其他 ROS overlay 后。

需要重新编译（`./script/build.sh`）：

- 改了 C++ 代码（`src/deploy/robo_deploy`、`src/simulation/mujoco`）。
- 改了 launch 文件并从 install 空间启动。
- 改了接口消息（`src/dexe_interfaces`）。
- 改了 `CMakeLists.txt` / `package.xml`。

通常不需要重新编译：

- 仅改 `src/deploy/script/ros2_deploy.py`。
- 仅替换 `.pt/.npz` 文件。
