# PM01 Mimic 问题记录与新增 Dance 动作流程

## 1. 本次问题记录（`./run.sh pm01_edu` 动态库报错）

### 1.1 现象

典型报错：

```bash
./src_executor: error while loading shared libraries: libpinocchio_default.so.4.0.0: cannot open shared object file: No such file or directory
```

以及历史中出现过的：

```bash
./src_executor: error while loading shared libraries: libmotor.so: cannot open shared object file: No such file or directory
```

### 1.2 根因

1. 运行环境变量未稳定初始化  
旧版 `env.sh` 只有在 `ENGINEAI_ROBOTICS_DIR` 为空时才会设置路径，导致某些 shell/脚本场景下 `LD_LIBRARY_PATH` 未完整注入。

2. Pinocchio soname 版本混用  
当前工程里同时存在：
- 部分库需要 `libpinocchio_*.so.3.1.0`（预编译 core 侧）
- 部分库需要 `libpinocchio_*.so.4.0.0`（本地依赖侧）

3. `libmotor.so` 依赖是硬件运行时依赖  
若不在正确容器/环境，或 `/opt/engineai_robotics_hardware/lib` 不可见，会直接报错。

### 1.3 已落地修复

已修改文件：

- [env.sh](/home/dex/beyondmimic_ws/pm01_native_sdk/env.sh)
- [run.sh](/home/dex/beyondmimic_ws/pm01_native_sdk/run.sh)
- [scripts/prepare_runtime_compat.sh](/home/dex/beyondmimic_ws/pm01_native_sdk/scripts/prepare_runtime_compat.sh)

修复点：

1. `env.sh` 每次 `source` 都会补齐路径（不再依赖“变量是否为空”）。
2. `run.sh` 启动前固定 `ENGINEAI_ROBOTICS_DIR` 到当前工程。
3. 启动时自动执行 `prepare_runtime_compat.sh`，在 `build/_compat/lib` 下补齐 pinocchio 3.1/4.0 的兼容 soname 链接，并纳入 `LD_LIBRARY_PATH`。

### 1.4 验证命令

```bash
cd ~/beyondmimic_ws/pm01_native_sdk
source ./env.sh
./scripts/prepare_runtime_compat.sh
ldd build/_install/bin/src_executor | grep -E "not found|pinocchio|libmotor"
./run.sh pm01_edu
```

---

## 2. 以后新增一个 Mimic 动作（以 `dance` 为例）

> 目标：不新写 runner，直接复用当前 `mimic_runner`，只新增一套动作资源与参数配置。

### 2.1 需要改哪些内容

1. 新增配置目录与资源
- `assets/config/pm01_edu/dance/default.yaml`
- `assets/config/pm01_edu/dance/policies/policy.mnn`
- `assets/config/pm01_edu/dance/trajectories/dance_pm01.npz`

2. 在 mode 接线中注册 `dance` tag
- 修改 `assets/config/pm01_edu/mode.yaml`（`robot/sim` 都加）

3. 在 motion 状态机中新增 `dance` motion
- 修改 `assets/config/pm01_edu/task_motion/default.yaml`
- runner 使用：`name: mimic_runner`
- 参数标签：`param_tag: dance`
- 配置按键：例如 `[ RB, B ]`

备注：仓库里已经有一个示教 `dance`（`rl_dance_example_runner`）。  
如果你要并存，建议新建 `motion: dance_mimic`，并分配一个不冲突按键；如果你要替换旧 dance，就直接把旧 dance 的 runner 改成 `mimic_runner`。

4. MNN 转换输出到 dance 目录
- 当前 `mnnconvert.sh` 默认只内建 `wander/fight` 路由
- 对 dance 直接用 `-d/-n` 指定输出目录即可（无需改脚本）

### 2.2 建议改动步骤（命令）

```bash
cd ~/beyondmimic_ws/pm01_native_sdk

# 1) 建资源目录
mkdir -p assets/config/pm01_edu/dance/policies
mkdir -p assets/config/pm01_edu/dance/trajectories

# 2) 放轨迹（示例）
cp ~/beyondmimic_ws/whole_body_tracking/motions/dance_pm01.npz \
  assets/config/pm01_edu/dance/trajectories/dance_pm01.npz

# 3) 以 wander 配置为模板生成 dance 配置
cp assets/config/pm01_edu/wander/default.yaml \
  assets/config/pm01_edu/dance/default.yaml

# 4) 转 MNN（直接指定 dance 输出目录）
./scripts/mnnconvert.sh \
  -i ~/beyondmimic_ws/whole_body_tracking/logs/rsl_rl/<your_exp>/exported/policy.onnx \
  -d ~/beyondmimic_ws/pm01_native_sdk/assets/config/pm01_edu/dance/policies \
  -n policy.mnn

# 5) 构建（至少编译 mimic 所在模块）
./build.sh -m wander
```

### 2.3 YAML 关键字段（dance/default.yaml）

下面这些字段必须与训练时语义一致：

- `policy_file`
- `trajectory_file_npz`
- `joint_names`
- `observation_names`
- `observation_history_lengths`
- `action_scale`
- `resident_control`

### 2.4 接线后自检

```bash
# 1) 查看状态机是否接上 dance
rg -n "motion: dance|param_tag: dance|name: mimic_runner|\\[ RB, B \\]" assets/config/pm01_edu/task_motion/default.yaml

# 2) 查看 mode 是否注册了 dance scope
rg -n "tag: dance|scope: dance/default" assets/config/pm01_edu/mode.yaml

# 3) 查看资源是否齐全
ls -la assets/config/pm01_edu/dance/policies/policy.mnn
ls -la assets/config/pm01_edu/dance/trajectories/dance_pm01.npz

# 4) 启动
./run.sh pm01_edu
```

### 2.5 常见坑

1. `Runner [mimic_runner] is not found in registry`  
- 说明 runner 名和注册名不一致，或未重新构建安装。

2. 进状态后动作扭曲  
- 先检查 `resident_control` 是否与训练语义匹配。  
- 再检查 `joint_names` 顺序与策略动作输出是否一致。

3. MNN 输出名不匹配  
- `mnnconvert.sh` 警告 `actions` 缺失时，优先检查导出模型输出 tensor 名。
