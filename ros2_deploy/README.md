# ros2_deploy

ROS 2 Humble 下的 PM01 仿真与部署工作区（仅保留 `mimic_policy + 手柄状态机` 路径）。

## 工程结构

```text
ros2_deploy/
├── src/
│   ├── dexe_interfaces/                 # joint/chassis/... 消息接口
│   ├── simulation/
│   │   ├── mujoco/                      # package: mujoco_simulator
│   │   └── assets/                      # config + robot 资源
│   └── deploy/
│       ├── robo_deploy/
│       │   └── launch/                  # sim_deploy.launch.py / real_deploy.launch.py
│       ├── script/
│       │   └── ros2_deploy.py           # 手柄状态机 + 策略推理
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

默认模型路径（不传 `policy_path` 时）：

- `src/deploy/config/pm01/mimic_assets/motions/fight/pt/policy.pt`
- `src/deploy/config/pm01/mimic_assets/motions/wander/pt/policy.pt`

## 操作流程

### 1) 首次使用或代码变更后

```bash
cd /home/dex/beyondmimic_ws/ros2_deploy

# 接口子模块（缺失会导致 joint_interfaces 找不到）
git submodule update --init --recursive src/dexe_interfaces

source /opt/ros/humble/setup.bash
./script/build.sh
source /home/dex/beyondmimic_ws/ros2_deploy/install/setup.bash
```

### 2) 每个新终端

```bash
source /opt/ros/humble/setup.bash
source /home/dex/beyondmimic_ws/ros2_deploy/install/setup.bash
```

可选检查：

```bash
ros2 pkg list | grep -E '^(robo_deploy|mujoco_simulator|joint_interfaces)$'
```

## 启动命令（PM01）

### 默认启动（手柄状态机控制）

```bash
ros2 launch robo_deploy sim_deploy.launch.py
```

说明：

- 默认就是 `pm01`。
- 默认动作是 `wander`。
- 默认会启动手柄输入与 `mimic_policy`。

### 指定 fight

```bash
ros2 launch robo_deploy sim_deploy.launch.py \
  motion:=fight \
  policy_path:=src/deploy/config/pm01/mimic_assets/motions/fight/pt/policy.pt \
  trajectory_path:=src/deploy/config/pm01/mimic_assets/motions/fight/trajectory/fight_pm01.npz
```

### 指定 wander

```bash
ros2 launch robo_deploy sim_deploy.launch.py \
  motion:=wander \
  policy_path:=src/deploy/config/pm01/mimic_assets/motions/wander/pt/policy.pt \
  trajectory_path:=src/deploy/config/pm01/mimic_assets/motions/wander/trajectory/wander_pm01.npz
```

### 真机启动（同一状态机）

```bash
ros2 launch robo_deploy real_deploy.launch.py \
  motion:=fight \
  policy_path:=src/deploy/config/pm01/mimic_assets/motions/fight/pt/policy.pt \
  trajectory_path:=src/deploy/config/pm01/mimic_assets/motions/fight/trajectory/fight_pm01.npz
```

真机默认行为（`real_deploy.launch.py`）：

- 不使用 `/joy`（禁用手柄状态机）。
- 启动后直接进入 `policy` 执行。
- 当 tracking 策略轨迹播放完成后自动切回 `PD_STAND`。

## 手柄状态机

主流程：

`idle -> passive -> pd_stand -> ready -> policy`

按键：

- `LB + RB`：任意状态 -> `passive`
- `LB + START`：`passive` -> `idle`
- `LB + A`：`passive` -> `pd_stand`
- `RB + A`：`pd_stand` -> `ready`
- `RB + Y`：切到 `fight` 并进入/保持 `policy`
- `RB + X`：仅在 `ready` 状态切到 `wander` 并进入 `policy`
- `LB + A`：`ready/policy` -> `pd_stand`

说明：

- `motion:=...` 只决定初始动作。
- `wander` 必须先到 `ready` 再按 `RB+X` 进入。

## 什么时候需要重新 source / 编译

需要重新 `source`：

- 每次新开终端。
- 每次 `./script/build.sh` 后。
- 切换过其他 ROS overlay 后。

需要重新编译（`./script/build.sh`）：

- 改了 C++（`src/deploy/robo_deploy` 或 `src/simulation/mujoco`）。
- 改了 launch 文件并从安装空间启动。
- 改了接口消息（`src/dexe_interfaces`）。
- 改了 `CMakeLists.txt` / `package.xml`。

通常不需要重新编译：

- 仅改 `src/deploy/script/ros2_deploy.py`。
- 仅替换 `.pt/.npz` 文件。
