# PM01 Native SDK 操作指南（MuJoCo 仿真 -> 真机切换）

本指南只使用 `pm01_native_sdk`，不依赖 `motion_tracking_controller`。

跨机器部署依赖清单请配合阅读：
`DEPENDENCY_REQUIREMENTS.md`

## 1. 目标

- 在 MuJoCo 中验证 `wander` 策略。
- 使用同一套策略与状态机，从仿真切换到真机。
- 切网时仅改部署目标（主要是 `remote_host`）。

## 2. 固定路径与配置

- 策略文件：`assets/config/pm01_edu/wander/policies/policy.mnn`
- 轨迹文件：`assets/config/pm01_edu/wander/trajectories/walk_wander_pm01.npz`
- 策略配置：`assets/config/pm01_edu/wander/default.yaml`
- `ready` 配置：`assets/config/pm01_edu/ready/default.yaml`
- 状态机配置：`assets/config/pm01_edu/task_motion/default.yaml`
- 模式切换：`assets/config/pm01_edu/mode.yaml`

关键字段应为：

```yaml
# assets/config/pm01_edu/wander/default.yaml
policy_file: "wander/policies/policy.mnn"
trajectory_file_npz: "wander/trajectories/walk_wander_pm01.npz"
resident_control: false
```

## 3. 容器与 GPU 环境

### 3.1 生成并进入容器

在主机执行：

```bash
cd /home/dex/beyondmimic_ws/pm01_native_sdk
./docker/generate.sh
engineai_robotics_env
```

建议后续构建和运行都在容器内完成。

### 3.2 确认 GPU 渲染真的生效

如果你改过 `docker/generate.sh` 的 `NVIDIA_GPU_AVAILABLE=y`，必须重建容器（旧容器不会自动切到 GPU runtime）：

```bash
engineai_robotics_env clean
cd /home/dex/beyondmimic_ws/pm01_native_sdk
./docker/generate.sh
engineai_robotics_env
```

自检命令：

```bash
docker inspect engineai_robotics_env --format '{{.HostConfig.Runtime}}'
docker exec engineai_robotics_env bash -lc 'glxinfo -B | egrep "OpenGL vendor|OpenGL renderer"'
```

期望看到：

- runtime 为 `nvidia`
- `OpenGL vendor` 为 `NVIDIA Corporation`

## 4. 构建

在容器内执行：

```bash
cd /home/dex/beyondmimic_ws/pm01_native_sdk
./build.sh
./scripts/build_mujoco.sh
```

若 `build.sh` 缓存异常：

```bash
rm -rf build/CMakeCache.txt build/CMakeFiles
./build.sh
```

## 5. 策略更新（ONNX -> MNN）

如需把 `play.py` 导出的 ONNX 转为 SDK 使用的 MNN：

```bash
cd /home/dex/beyondmimic_ws/pm01_native_sdk
./scripts/mnnconvert.sh
```

默认输出到：

`assets/config/pm01_edu/wander/policies/policy.mnn`

## 6. MuJoCo 仿真验证

### 6.0 每次仿真必须输入的命令（最小流程）

以下命令是“每次开新一轮仿真”都建议执行的最小集合：

```bash
# Terminal 0（宿主机）
engineai_robotics_env
cd /home/dex/beyondmimic_ws/pm01_native_sdk

# 每次确认模式（必须）
grep -n "active_mode" assets/config/pm01_edu/mode.yaml
# 若不是 sim，改成 sim
sed -i 's/^active_mode:.*/active_mode: sim/' assets/config/pm01_edu/mode.yaml
```

```bash
# Terminal A（容器内，控制器）
cd /home/dex/beyondmimic_ws/pm01_native_sdk
./run.sh pm01_edu
```

```bash
# Terminal B（容器内，MuJoCo）
cd /home/dex/beyondmimic_ws/pm01_native_sdk
./scripts/run_mujoco.sh pm01_edu
```

进入后按状态链路：

`idle -> passive -> pd_stand -> ready -> wander`

---

### 6.0.1 不是每次都要执行（仅首次/换容器/换机器）

```bash
# 仅首次构建或代码/依赖变化后执行
./build.sh
./scripts/build_mujoco.sh

# 仅策略更新后执行
./scripts/mnnconvert.sh
```

```bash
# 仅当出现动态库版本兼容问题时执行（通常新容器一次即可）
sudo ln -sf /opt/engineai_robotics_third_party/lib/libglog.so.3 /opt/engineai_robotics_third_party/lib/libglog.so.2
sudo ln -sf /opt/engineai_robotics_third_party/lib/libfmt.so.11 /opt/engineai_robotics_third_party/lib/libfmt.so.12
```

### 6.1 切到仿真模式

确认 `assets/config/pm01_edu/mode.yaml`：

```yaml
active_mode: sim
```

### 6.2 双进程运行

终端 A（控制器）：

```bash
cd /home/dex/beyondmimic_ws/pm01_native_sdk
./run.sh pm01_edu
```

终端 B（MuJoCo）：

```bash
cd /home/dex/beyondmimic_ws/pm01_native_sdk
./scripts/run_mujoco.sh pm01_edu
```

### 6.3 状态链与按键

目标链路：

`idle -> passive -> pd_stand -> ready -> wander`

状态按键表（按当前 `task_motion/default.yaml`）：

| 当前状态 | 目标状态 | 按键 |
|---|---|---|
| `idle` | `passive` | `LB + RB` |
| `passive` | `idle` | `LB + START` |
| `passive` | `pd_stand` | `LB + A` |
| `pd_stand` | `walk` | `LB + B` |
| `pd_stand` | `dance` | `RB + B` |
| `pd_stand` | `ready` | `RB + A` |
| `walk` | `pd_stand` | `LB + A` |
| `walk` | `dance` | `RB + B` |
| `dance` | `pd_stand` | `LB + A` |
| `dance` | `walk` | `LB + B` |
| `ready` | `pd_stand` | `LB + A` |
| `ready` | `wander` | `RB + Y` |
| `wander` | `pd_stand` | `LB + A` |

说明：

- `ready` 只做 PD，到轨迹首帧后保持站立。
- `ready` 不自动跳转 `wander`，必须手动按 `RB + Y`。
- 任意状态可用 `LB + RB` 强制回 `passive`（软急停）。

## 7. 真机部署与切网

### 7.1 设置部署目标

方式 1：改 `install.sh` 默认值。

方式 2：用环境变量覆盖（推荐）：

```bash
export ENGINEAI_ROBOTICS_REMOTE_USER=user
export ENGINEAI_ROBOTICS_REMOTE_HOST=192.168.0.163
export ENGINEAI_ROBOTICS_REMOTE_DIR=~/projects/engineai_robotics
```

### 7.2 安装到真机并切 robot 模式

在容器执行：

```bash
cd /home/dex/beyondmimic_ws/pm01_native_sdk
./install.sh pm01_edu robot
```

脚本会在远端把 `mode.yaml` 的 `active_mode` 改为 `robot`。

### 7.3 真机启动

```bash
ssh user@192.168.0.163
sudo systemctl stop robotics.service
cd ~/projects/engineai_robotics
sudo ./run_robot.sh pm01_edu
```

真机状态链与仿真一致：

`idle -> passive -> pd_stand -> ready -> wander`

## 8. 常见问题

### 8.1 `libglog.so.2` / `libfmt.so.12` not found

表现：`./run.sh` 启动时报动态库找不到。

处理（容器内）：

```bash
sudo ln -sf /opt/engineai_robotics_third_party/lib/libglog.so.3 /opt/engineai_robotics_third_party/lib/libglog.so.2
sudo ln -sf /opt/engineai_robotics_third_party/lib/libfmt.so.11  /opt/engineai_robotics_third_party/lib/libfmt.so.12
```

若 conda 路径优先，也可在 `.../conda/lib` 下做同样软链。

### 8.2 `libGL` / `glx failed to create dri3 screen` / `nouveau`

原因通常是容器未真正用 NVIDIA runtime，或 X11/GL 环境不完整。

处理：

1. 先按 3.2 章节重建 GPU 容器。  
2. 用 `glxinfo -B` 确认渲染器是 NVIDIA。  
3. 再重试 `./scripts/build_mujoco.sh` 与 `./scripts/run_mujoco.sh`。

### 8.3 `Transition ... is not allowed`

原因：状态切换不满足 FSM 规则。

示例：不能从 `passive` 直接去 `wander`，必须经 `pd_stand -> ready -> wander`。

### 8.4 进入 `wander` 后乱动/扭曲

最常见原因是动作语义不一致，不是 ONNX->MNN 转换精度问题。

`whole_body_tracking` 导出的策略动作通常按以下语义训练：

`q_des = default_joint_pos + action_scale * action`

请确认 `assets/config/pm01_edu/wander/default.yaml`：

```yaml
resident_control: false
```

说明：

- `resident_control: false`：`wander` 使用“纯策略直控”模式（不叠加 `ref_joint_pos`）。
- `resident_control: true`：使用残差模式 `q_des = ref_joint_pos + action_scale * action`，若策略并非按残差语义训练，通常会出现明显扭曲。

## 9. 最小验收清单

1. `./build.sh` 成功。  
2. `./scripts/build_mujoco.sh` 成功。  
3. 双进程可启动：`./run.sh pm01_edu` + `./scripts/run_mujoco.sh pm01_edu`。  
4. 能完成 `RB + A` 进 `ready`，`RB + Y` 进 `wander`，`LB + RB` 回 `passive`。  
5. `./install.sh pm01_edu robot` 成功，真机链路可复现。  
