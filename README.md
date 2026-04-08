# L1 迁移改动与完整操作手册

## 1. 文档目的

这份文档用于完整说明本次工程迁移做了什么、当前工程已经具备哪些能力、以及如何从原始视频一路走到：

`GVHMR -> GMR(L1) -> CSV -> NPZ -> 动作回放 -> 策略训练 -> 策略仿真播放`

本文默认当前使用的工作区已经重命名为：

`/home/dex/beyondmimic_ws`

说明：

- 顶层工作区目录已经从 `G1-Imitation-Learning-Pipeline` 改名为 `beyondmimic_ws`
- 内部 Python 包名和 Isaac Lab 扩展名仍然保持 `whole_body_tracking`
- L1 在整个工程中的统一内部标识为 `l1`

相关补充文档：

- [docs/gvhmr_installation.md](/home/dex/beyondmimic_ws/docs/gvhmr_installation.md)
- [docs/gmr_installation_and_pico.md](/home/dex/beyondmimic_ws/docs/gmr_installation_and_pico.md)
- [docs/gmr_principle_and_ik_guide.md](/home/dex/beyondmimic_ws/docs/gmr_principle_and_ik_guide.md)
- [docs/l1_ik_config_line_by_line.md](/home/dex/beyondmimic_ws/docs/l1_ik_config_line_by_line.md)
- [docs/git_sync_and_large_files.md](/home/dex/beyondmimic_ws/docs/git_sync_and_large_files.md)
- [docs/problem_log.md](/home/dex/beyondmimic_ws/docs/problem_log.md)

## 0. 先进入正确目录再运行命令

这个工作区由三个独立子项目组成，很多脚本路径都是相对于各自子项目根目录写的。不要在 `/home/dex/beyondmimic_ws` 顶层直接运行子项目脚本。

最常用入口如下：

```bash
# GVHMR：视频 -> hmr4d_results.pt
cd /home/dex/beyondmimic_ws/GVHMR
conda activate gvhmr
python tools/demo/demo.py --video=docs/example_video/tennis.mp4 -s

# GMR：hmr4d_results.pt -> L1 pkl/csv
cd /home/dex/beyondmimic_ws/GMR
conda activate gmr
python scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file /home/dex/beyondmimic_ws/GVHMR/outputs/demo/tennis/hmr4d_results.pt \
  --robot l1 \
  --record_video \
  --save_path motions/L1/example.pkl
python scripts/batch_gmr_pkl_to_csv.py --folder motions/L1

# whole_body_tracking：csv -> npz -> replay/train/play
cd /home/dex/beyondmimic_ws/whole_body_tracking
conda activate env_isaaclab
python scripts/csv_to_npz.py \
  --robot l1 \
  --input_file /home/dex/beyondmimic_ws/GMR/motions/L1/csv/example.csv \
  --input_fps 30 \
  --output_name example \
  --headless
```

如果你看到下面这种错误：

```text
python: can't open file '/home/dex/beyondmimic_ws/tools/demo/demo.py': [Errno 2] No such file or directory
```

原因通常是还停在 `/home/dex/beyondmimic_ws` 顶层。正确做法是先执行：

```bash
cd /home/dex/beyondmimic_ws/GVHMR
```

## 2. 这次改动实现了什么

当前工程已经完成了 L1 机器人在这条模仿学习流水线中的基础接入，目标是让 L1 可以复用现有的 G1 训练框架。

现在已经具备的能力：

- 可以把 GVHMR 输出的人体动作结果重定向到 L1
- 可以将 GMR 输出的 L1 动作批量转换为 BeyondMimic 所需的 CSV
- 可以将 CSV 转为 Isaac Lab / BeyondMimic 使用的 NPZ 动作文件
- 可以在 Isaac Sim 中回放 L1 动作
- 可以以 L1 作为训练对象启动 BeyondMimic 的 tracking 训练
- 可以加载训练好的 L1 策略进行仿真播放
- 可以同时支持两种动作来源：
  - WandB Registry 动作
  - 本地 `motion.npz` 文件

## 3. 工程总体结构

整个工程现在可以理解为三段流水线：

### 3.1 GVHMR

作用：

- 从视频中恢复人体运动
- 输出 `hmr4d_results.pt` 这类人体预测结果

输入：

- 原始视频

输出：

- `pt` 格式人体动作结果

### 3.2 GMR

作用：

- 将人体动作重定向为机器人动作
- 这里已经新增支持 `l1`

输入：

- GVHMR 输出的 `pt`

输出：

- `pkl` 机器人动作文件
- 进一步导出为 `csv`

### 3.3 whole_body_tracking / BeyondMimic

作用：

- 使用 Isaac Lab 读取机器人动作
- 将 `csv` 转成 `npz`
- 做动作回放
- 做 tracking 策略训练
- 加载训练好的 checkpoint 进行策略播放

输入：

- GMR 导出的 `csv`

输出：

- `npz` 动作文件
- 训练日志
- checkpoint
- 策略播放结果

## 4. 本次代码改动总览

### 4.1 工作区重命名

已完成：

- 顶层目录从 `G1-Imitation-Learning-Pipeline` 重命名为 `beyondmimic_ws`
- 文档和示例命令中原本写死的旧工作区路径已清理

保留不变：

- `whole_body_tracking` 包名不变
- Isaac Lab 扩展名不变
- 现有 import 路径不变

### 4.2 L1 资产已复制进仓库

L1 机器人资产已经从 Isaac Lab L1 工程复制到当前仓库，当前仓库已经具备自包含的 L1 资产。

复制到以下两套位置：

- GMR 使用：
  - `GMR/assets/l1/`
- BeyondMimic 使用：
  - `whole_body_tracking/source/whole_body_tracking/whole_body_tracking/assets/l1/`

已复制的内容包括：

- `urdf`
- `xml`
- `meshes`
- `usd`

已处理：

- `backup/` 目录已排除

说明：

- 资产目录中仍可能包含手部网格文件，但本次接入目标使用的是 `dex_l1.urdf` / `serial_dex_l1.xml` 这一套主模型
- 当前训练和回放使用的是全身主模型配置，不依赖手工再次拷贝外部机器人文件

### 4.3 GMR 已新增 `l1` 机器人支持

GMR 侧已经完成以下接入：

- 在 `params.py` 中注册了 `l1`
- `ROBOT_XML_DICT["l1"]` 指向：
  - `GMR/assets/l1/xml/serial_dex_l1.xml`
- `ROBOT_BASE_DICT["l1"]` 设置为：
  - `torso_base_link`
- 新增 IK 映射文件：
  - `GMR/general_motion_retargeting/ik_configs/smplx_to_l1.json`

当前 L1 重定向匹配思路：

- 根节点：`torso_base_link`
- 躯干：`torso_base_link`、`waist_roll_link`
- 左腿：`hip_roll_l_j2_link`、`knee_pitch_l_j4_link`、`ankle_roll_l_j6_link`
- 右腿：`hip_roll_r_j2_link`、`knee_pitch_r_j4_link`、`ankle_roll_r_j6_link`
- 左臂：`shoulder_pitch_l_j1_link`、`elbow_pitch_l_j3_link`、`wrist_roll_l_j7_link`
- 右臂：`shoulder_pitch_r_j1_link`、`elbow_pitch_r_j3_link`、`wrist_roll_r_j7_link`

当前版本的处理原则：

- 头部关节保留在控制空间中
- 但头部不参与 v1 的 SMPL-X 关键点匹配
- 头部在导出动作中默认保持中立值
- 当前 L1 IK 已启用 `ik_match_table2`，第二阶段用于 refinement
- 当前手臂主要由 `shoulder + wrist` 控制，`elbow` 只保留极弱位置参考
- 当前 wrist 关闭朝向约束，减少挥拍时腕部贴限位

### 4.4 L1 关节顺序已统一

整个工程已经统一采用下面这 30 个 L1 关节顺序：

```text
HIP_PITCH_L_J1
HIP_ROLL_L_J2
HIP_YAW_L_J3
KNEE_PITCH_L_J4
ANKLE_PITCH_L_J5
ANKLE_ROLL_L_J6
HIP_PITCH_R_J1
HIP_ROLL_R_J2
HIP_YAW_R_J3
KNEE_PITCH_R_J4
ANKLE_PITCH_R_J5
ANKLE_ROLL_R_J6
WAIST_YAW
WAIST_ROLL
SHOULDER_PITCH_L_J1
SHOULDER_ROLL_L_J2
ELBOW_PITCH_L_J3
ELBOW_YAW_L_J4
WRIST_PITCH_L_J5
WRIST_YAW_L_J6
WRIST_ROLL_L_J7
SHOULDER_PITCH_R_J1
SHOULDER_ROLL_R_J2
ELBOW_PITCH_R_J3
ELBOW_YAW_R_J4
WRIST_PITCH_R_J5
WRIST_YAW_R_J6
WRIST_ROLL_R_J7
HEAD_YAW_J1
HEAD_PITCH_J2
```

这件事非常关键，因为它解决了两个问题：

- GMR 导出的关节顺序与 BeyondMimic 读取的关节顺序保持一致
- CSV 到 NPZ 再到训练时，不会因为关节列顺序不一致导致动作错位

### 4.5 GMR 导出逻辑已经补足 L1 元信息

当前 `smplx_to_robot.py`、`gvhmr_to_robot.py`、`smplx_to_robot_dataset.py` 导出的 `pkl` 中，会额外保存：

- `robot`
- `joint_names`

`batch_gmr_pkl_to_csv.py` 已支持：

- 读取 `robot` 和 `joint_names`
- 如果是 `l1`，自动重排成统一的 30 维关节顺序

因此现在导出的 L1 CSV 目标格式是：

- `3` 列 root position
- `4` 列 root quaternion
- `30` 列 joint position

总列数：

- `37`

### 4.6 whole_body_tracking 已新增 L1 机器人配置

BeyondMimic / Isaac Lab 侧已经新增：

- `whole_body_tracking/.../robots/l1.py`
- `whole_body_tracking/.../robots/registry.py`

这部分完成了：

- L1 机器人关节名定义
- 关节初始姿态定义
- 关节 effort / velocity / stiffness / damping / armature 设置
- `UrdfFileCfg` 资产加载
- L1 的 `action scale` 自动生成

当前 BeyondMimic 侧使用的主 URDF 是：

- `whole_body_tracking/source/whole_body_tracking/whole_body_tracking/assets/l1/urdf/dex_l1.urdf`

### 4.7 whole_body_tracking 已新增 L1 tracking 任务

当前已经注册以下任务：

- `Tracking-Flat-L1-v0`
- `Tracking-Flat-L1-Wo-State-Estimation-v0`
- `Tracking-Flat-L1-Low-Freq-v0`

这意味着当前已经可以像 G1 一样直接指定任务名来训练 L1，而不需要手改环境代码。

当前 L1 跟踪时使用的 anchor body 为：

- `torso_base_link`

当前默认跟踪 body 列表为：

- `torso_base_link`
- `waist_roll_link`
- `hip_roll_l_j2_link`
- `knee_pitch_l_j4_link`
- `ankle_roll_l_j6_link`
- `hip_roll_r_j2_link`
- `knee_pitch_r_j4_link`
- `ankle_roll_r_j6_link`
- `head_pitch_j2_link`
- `shoulder_pitch_l_j1_link`
- `elbow_pitch_l_j3_link`
- `wrist_roll_l_j7_link`
- `shoulder_pitch_r_j1_link`
- `elbow_pitch_r_j3_link`
- `wrist_roll_r_j7_link`

### 4.8 预处理与回放脚本已通用化

以下脚本已经新增 `--robot` 参数，并支持 `g1` / `l1`：

- `whole_body_tracking/scripts/csv_to_npz.py`
- `whole_body_tracking/scripts/replay_npz.py`

当前行为：

- `--robot g1` 时走 G1 配置
- `--robot l1` 时走 L1 配置

同时训练和播放脚本已经支持两种动作来源：

- `--registry_name`
- `--motion_file`

这解决了之前必须手工修改脚本内部路径的问题。

## 5. 当前关键文件位置

### 5.1 L1 资产

- GMR 侧 XML：
  - `GMR/assets/l1/xml/serial_dex_l1.xml`
- BeyondMimic 侧 URDF：
  - `whole_body_tracking/source/whole_body_tracking/whole_body_tracking/assets/l1/urdf/dex_l1.urdf`

### 5.2 GMR 配置

- `GMR/general_motion_retargeting/params.py`
- `GMR/general_motion_retargeting/ik_configs/smplx_to_l1.json`

### 5.3 BeyondMimic 机器人配置

- `whole_body_tracking/source/whole_body_tracking/whole_body_tracking/robots/l1.py`
- `whole_body_tracking/source/whole_body_tracking/whole_body_tracking/robots/registry.py`

### 5.4 BeyondMimic 任务配置

- `whole_body_tracking/source/whole_body_tracking/whole_body_tracking/tasks/tracking/config/l1/__init__.py`
- `whole_body_tracking/source/whole_body_tracking/whole_body_tracking/tasks/tracking/config/l1/flat_env_cfg.py`
- `whole_body_tracking/source/whole_body_tracking/whole_body_tracking/tasks/tracking/config/l1/agents/rsl_rl_ppo_cfg.py`

## 6. 一条完整流程到底在做什么

这一节非常重要，建议熟悉这条链路。

### 第 1 步：从视频提取人体动作

输入一段视频后，GVHMR 负责生成人体运动恢复结果。

输入：

- 原始视频，例如舞蹈视频、走路视频、打拳视频

输出：

- 人体动作结果 `hmr4d_results.pt`

这个阶段得到的还不是机器人动作，而是人体动作。

### 第 2 步：把人体动作重定向给 L1

GMR 会读取人体动作，然后结合：

- L1 的 XML 机器人模型
- L1 的 IK 映射文件
- 根节点定义
- 机器人 body 对应关系

最终把人体动作解算成 L1 的根部位姿和关节角序列。

输出结果是：

- `pkl`

这个 `pkl` 本质上已经是 L1 动作轨迹，但还不是 BeyondMimic 直接训练用的格式。

### 第 3 步：把 `pkl` 转成 `csv`

这一步的目的是把 GMR 结果标准化为更简单的表格格式。

每一帧的结构是：

- 根位置 `x,y,z`
- 根四元数 `x,y,z,w`
- 30 个 L1 关节角

这一阶段很关键，因为后面 Isaac Lab 的预处理脚本正是从这个 CSV 读入动作。

### 第 4 步：把 `csv` 转成 `npz`

这一步不是简单改扩展名，而是通过 Isaac Lab：

- 重新加载 L1 机器人
- 将 CSV 中的每一帧写入机器人状态
- 用正运动学计算每个 body 的位置、姿态、线速度、角速度

最后生成包含以下内容的 `npz`：

- `joint_pos`
- `joint_vel`
- `body_pos_w`
- `body_quat_w`
- `body_lin_vel_w`
- `body_ang_vel_w`
- `fps`

这就是 BeyondMimic 训练和动作回放直接消费的标准动作文件。

### 第 5 步：回放 `npz` 检查动作

在训练之前，先用 `replay_npz.py` 看动作是不是对的。

这一步的目的不是训练，而是检查：

- 身体是否倒置
- 根部朝向是否错误
- 脚是否穿地
- 左右肢体是否交换
- 手臂是否明显抽搐
- 头部是否异常转动

如果这一步不对，训练通常也不会好。

### 第 6 步：训练 tracking 策略

训练阶段会让策略学会：

- 在仿真中让 L1 跟踪参考动作
- 尽量复制参考轨迹中的身体姿态、速度、节奏和落脚状态

训练输入：

- `motion.npz`
- L1 机器人模型
- tracking 奖励函数
- PPO 超参数

训练输出：

- 模型 checkpoint
- 日志
- WandB 记录

### 第 7 步：播放训练好的策略

训练完成后，用 `play.py` 加载 checkpoint，让策略实际在仿真里控制 L1。

这一步看的是：

- 策略是否稳定
- 是否还原了参考动作节奏
- 是否有明显漂移
- 是否会摔倒
- 上肢和下肢动作是否协调

## 7. 运行前需要准备什么

这套流程依赖三个环境或工具链：

- GVHMR 环境
- GMR 环境
- Isaac Lab / whole_body_tracking 环境

建议将它们视为三段独立环境，不要混在一个 Python 环境里。

### 7.1 GVHMR 环境

官方标准安装方式如下：

```bash
git clone https://github.com/zju3dv/GVHMR.git
cd GVHMR

conda create -y -n gvhmr python=3.10
conda activate gvhmr
pip install -r requirements.txt
pip install -e .
```

说明：

- 如果 `pip install -r requirements.txt` 在 `chumpy` 上报错，再切换到兼容安装方式
- 如果后面还需要 DPVO，再去看单独文档里的可选安装部分
- 安装完成后，至少要保证 demo 能跑通并成功生成 `hmr4d_results.pt`

单独的安装说明见：

- [docs/gvhmr_installation.md](/home/dex/beyondmimic_ws/docs/gvhmr_installation.md)

### 7.2 GMR 环境

推荐安装方式如下：

```bash
conda create -n gmr python=3.10 -y
conda activate gmr

cd /home/dex/beyondmimic_ws/GMR
python -m pip install --upgrade pip setuptools wheel
python -m pip install -e .
conda install -c conda-forge libstdcxx-ng -y
```

说明：

- 安装目录必须是 `/home/dex/beyondmimic_ws/GMR`
- 不要在 `/home/dex/beyondmimic_ws` 顶层直接执行 `pip install -e .`
- 顶层工作区不是单独的 Python 包，直接安装会报：

```text
does not appear to be a Python project: neither 'setup.py' nor 'pyproject.toml' found
```

- 安装完成后，应确保 `scripts/gvhmr_to_robot.py` 可以运行

单独的安装说明和 PICO 备用方案见：

- [docs/gmr_installation_and_pico.md](/home/dex/beyondmimic_ws/docs/gmr_installation_and_pico.md)

### 7.3 Isaac Lab / whole_body_tracking 环境

需要准备：

- Isaac Sim 4.5.0
- Isaac Lab 2.1.0
- Python 3.10

然后在 `whole_body_tracking` 对应环境里安装扩展：

```bash
cd /home/dex/beyondmimic_ws/whole_body_tracking
python -m pip install -e source/whole_body_tracking
```

## 8. 最推荐的完整操作流程

下面给出一套从零开始最稳的跑法。

### 8.1 进入工作区

```bash
cd /home/dex/beyondmimic_ws
```

### 8.2 用 GVHMR 处理视频

示例命令：

```bash
python tools/demo/demo.py --video=docs/example_video/tennis.mp4 -s
```

需要得到类似：

- `hmr4d_results.pt`

后续示例中，假设这个文件路径为：

```text
/path/to/hmr4d_results.pt
```

### 8.3 在 GMR 中把人体动作转成 L1 动作

进入 GMR：

```bash
cd /home/dex/beyondmimic_ws/GMR
```

运行：

```bash
python scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file /path/to/hmr4d_results.pt \
  --robot l1 \
  --record_video \
  --save_path motions/L1/example.pkl
```

这一步会做三件事：

- 读取 GVHMR 结果
- 用 `smplx_to_l1.json` 做 L1 重定向
- 保存 `example.pkl`

应重点观察自动弹出的重定向回放：

- 如果机器人整体姿态和人体动作大致一致，说明 retarget 基本正常
- 如果出现明显朝向错误、上下颠倒、手脚反向，需要先修动作，不建议直接训练

### 8.4 把 GMR 的 `pkl` 批量转成 `csv`

```bash
python3 scripts/batch_gmr_pkl_to_csv.py --folder motions/L1
```

运行后会在这里生成：

```text
motions/L1/csv/example.csv
```

当前 L1 CSV 的每一帧总共 `37` 列：

- 前 3 列：root pos
- 中间 4 列：root quat
- 后 30 列：L1 joints

### 8.5 在 BeyondMimic 中把 CSV 转成 NPZ

进入 whole_body_tracking：

```bash
cd /home/dex/beyondmimic_ws/whole_body_tracking
```

运行：

```bash
python scripts/csv_to_npz.py \
  --robot l1 \
  --input_file /home/dex/beyondmimic_ws/GMR/motions/L1/csv/example.csv \
  --input_fps 30 \
  --output_name example \
  --headless
```

说明：

- `--robot l1` 表示使用 L1 机器人配置读取 CSV
- `--input_fps 30` 表示输入 CSV 的帧率
- `--output_name example` 表示输出文件名会是 `/tmp/example.npz`
- `--headless` 表示无界面运行

默认产物位置：

```text
/tmp/example.npz
```

建议复制到固定位置，便于训练和播放时直接复用：

```bash
mkdir -p /home/dex/beyondmimic_ws/whole_body_tracking/motions
cp /tmp/example.npz /home/dex/beyondmimic_ws/whole_body_tracking/motions/example.npz
```

### 8.6 先回放 NPZ 检查动作

方式一：直接回放本地文件

```bash
python scripts/replay_npz.py \
  --robot l1 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/example.npz
```

方式二：从 WandB Registry 拉取再回放

```bash
python scripts/replay_npz.py \
  --robot l1 \
  --registry_name your-org/my-l1-motions/example:latest
```

建议优先检查以下问题：

- 脚底是否明显插入地面
- 机器人是否朝向正确
- 根部是否跳动
- 手臂是否抖动过大
- 整体身体高度是否合理

如果回放有轻微倾斜，可以在 `csv_to_npz.py` 转换时尝试这些修正参数：

```bash
--z_offset
--roll_offset
--pitch_offset
```

它们分别用于：

- 高度修正
- 左右侧倾修正
- 前后俯仰修正

### 8.7 训练 L1 tracking 策略

### 方案 A：直接使用本地 NPZ 训练

```bash
python scripts/rsl_rl/train.py \
  --task Tracking-Flat-L1-v0 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/example.npz \
  --headless \
  --logger wandb \
  --log_project_name L1_Tracking \
  --run_name example_v1
```

### 方案 B：从 WandB Registry 读取动作训练

```bash
python scripts/rsl_rl/train.py \
  --task Tracking-Flat-L1-v0 \
  --registry_name your-org/my-l1-motions/example:latest \
  --headless \
  --logger wandb \
  --log_project_name L1_Tracking \
  --run_name example_v1
```

训练过程中会得到：

- 日志目录：`logs/rsl_rl/l1_flat/`
- 每次运行的时间戳子目录
- 多个 `model_XXXX.pt` checkpoint
- 对应参数快照

### 8.7.1 训练日志具体落在哪个目录

这个工程的训练日志目录不是随机的，而是由训练脚本固定生成的：

- 日志根目录：
  - `/home/dex/beyondmimic_ws/whole_body_tracking/logs/rsl_rl/<experiment_name>/`
- L1 默认 `experiment_name`：
  - `l1_flat`
- 所以 L1 训练日志默认落在：
  - `/home/dex/beyondmimic_ws/whole_body_tracking/logs/rsl_rl/l1_flat/`

每次运行会在这个目录下再创建一个子目录，命名规则是：

```text
YYYY-MM-DD_HH-MM-SS_<run_name>
```

例如：

```text
/home/dex/beyondmimic_ws/whole_body_tracking/logs/rsl_rl/l1_flat/2026-04-03_12-34-56_example_v1
```

这个 run 目录里通常会有：

- `model_*.pt`
  - 训练 checkpoint
- `params/env.yaml`
  - 环境配置快照
- `params/agent.yaml`
  - PPO/训练配置快照
- `videos/train/`
  - 训练录像，只有开启录屏时才会生成

如果你用了 `--logger wandb`，除了上面的本地目录外，还会额外生成：

- `/home/dex/beyondmimic_ws/whole_body_tracking/wandb/`
  - WandB 的本地缓存和同步文件

快速查看最新一次训练目录：

```bash
cd /home/dex/beyondmimic_ws/whole_body_tracking
find logs/rsl_rl/l1_flat -maxdepth 1 -mindepth 1 -type d | sort | tail
```

快速查看某次训练里有哪些产物：

```bash
cd /home/dex/beyondmimic_ws/whole_body_tracking
find logs/rsl_rl/l1_flat/2026-04-03_12-34-56_example_v1 -maxdepth 2 -type f | sort
```

### 训练命令里每个关键参数的意义

- `--task Tracking-Flat-L1-v0`
  - 指定使用 L1 的 tracking 环境
- `--motion_file`
  - 直接指定本地动作文件
- `--registry_name`
  - 从 WandB Registry 读取动作文件
- `--headless`
  - 不显示图形界面，适合长时间训练
- `--logger wandb`
  - 将训练日志同步到 WandB
- `--log_project_name`
  - 当前训练实验项目名
- `--run_name`
  - 当前训练任务名

### 训练完成后应重点观察什么

重点看：

- 奖励是否整体上升
- 机器人是否越来越稳定
- 是否能较好地跟住参考动作
- 是否频繁跌倒

如果早期一直站不稳，优先检查的是动作数据本身，而不是马上去改奖励。

### 8.8 播放训练好的 L1 策略

训练完成后，先找到本次训练的日志目录，例如：

```text
logs/rsl_rl/l1_flat/2026-04-03_12-34-56_example_v1
```

然后播放：

```bash
python scripts/rsl_rl/play.py \
  --task Tracking-Flat-L1-v0 \
  --num_envs 1 \
  --load_run 2026-04-03_12-34-56_example_v1 \
  --checkpoint 5000 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/example.npz
```

说明：

- `--load_run` 填日志目录名，不是完整路径
- `--checkpoint 5000` 对应 `model_5000.pt`
- `--motion_file` 建议显式传入，这样最稳定

如果是从 WandB run 加载模型，也可以使用 `--wandb_path`。

## 9. 每一步产物分别长什么样

### 9.1 GVHMR 输出

- 文件类型：`.pt`
- 含义：人体动作估计结果

### 9.2 GMR 输出

- 文件类型：`.pkl`
- 关键字段：
  - `fps`
  - `root_pos`
  - `root_rot`
  - `dof_pos`
  - `robot`
  - `joint_names`

### 9.3 GMR CSV 输出

- 文件类型：`.csv`
- 每帧列数：`37`
- 格式：
  - `3` 根位置
  - `4` 根四元数
  - `30` 关节角

### 9.4 BeyondMimic NPZ 输出

- 文件类型：`.npz`
- 关键数组：
  - `joint_pos`
  - `joint_vel`
  - `body_pos_w`
  - `body_quat_w`
  - `body_lin_vel_w`
  - `body_ang_vel_w`
  - `fps`

### 9.5 训练输出

- 目录：`whole_body_tracking/logs/rsl_rl/l1_flat/...`
- 内容：
  - `model_*.pt`
  - `params/env.yaml`
  - `params/agent.yaml`
  - 视频和其他日志

## 10. 当前工程支持的典型功能

现在这套工程最适合做以下事情：

- 将单段视频动作迁移到 L1
- 为 L1 生成标准化 reference motion
- 在 Isaac Lab 中验证 L1 动作质量
- 基于 reference motion 训练 L1 的 tracking policy
- 加载 checkpoint 观察策略是否学会跟踪动作

如果目标是“先在仿真里学会动作，再逐步尝试下游 sim2real”，那么当前这套接入已经是一个可工作的起点。

## 11. 当前版本的边界与注意事项

虽然主链路已经打通，但仍有一些边界需要明确：

- 当前重点是先打通 L1 的 tracking 训练链路
- 头部关节目前保留在 30 DoF 中，但不参与 v1 的 SMPL-X body match
- 奖励项、终止条件、domain randomization 目前基本沿用 G1 结构
- 这意味着它首先追求“能跑通、能训练、能回放”，不代表已经完成针对 L1 的最优调参

这也是一个合理顺序：

1. 先打通
2. 再验证
3. 再调参
4. 最后做更高质量的部署

## 12. 常见问题排查

### 12.1 `csv_to_npz.py` 生成的动作站不稳

优先检查：

- GMR 回放阶段动作本身是否合理
- CSV 是否是正确的 L1 数据
- 是否误用了 `g1` 而不是 `l1`
- root 四元数顺序是否被外部脚本篡改

### 12.2 回放时机器人朝向不对

优先尝试：

- 在 `csv_to_npz.py` 中使用 `--roll_offset`
- 在 `csv_to_npz.py` 中使用 `--pitch_offset`
- 检查 GMR 的根节点和 IK 映射是否与当前 L1 模型一致

### 12.3 训练时提示找不到动作文件

检查：

- 本地训练是否真的传了 `--motion_file`
- WandB 方式是否真的传了 `--registry_name`
- `motion.npz` 路径是否存在

### 12.4 训练时能启动但动作很差

优先排查：

- 原始视频质量是否足够高
- GVHMR 人体恢复是否稳定
- GMR 重定向是否有明显姿态错误
- NPZ 回放是否已经出现问题

记住：

- 如果 NPZ 回放就不对，训练结果通常不会好

## 13. 推荐的最小跑通命令清单

如果只想先验证整条链路，最少需要执行下面这些命令。

### 13.1 GVHMR

```bash
python tools/demo/demo.py --video=/path/to/video.mp4 -s
```

### 13.2 GMR 重定向

```bash
cd /home/dex/beyondmimic_ws/GMR
python scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file ../GVHMR/outputs/demo/tennis/hmr4d_results.pt \
  --robot l1 \
  --record_video \
  --save_path motions/L1/tennis.pkl
python3 scripts/batch_gmr_pkl_to_csv.py --folder motions/L1
```

### 13.3 BeyondMimic 预处理与回放

```bash
cd /home/dex/beyondmimic_ws/whole_body_tracking
python scripts/csv_to_npz.py \
  --robot l1 \
  --input_file /home/dex/beyondmimic_ws/GMR/motions/L1/csv/example.csv \
  --input_fps 30 \
  --output_name example \
  --headless

python scripts/replay_npz.py \
  --robot l1 \
  --motion_file /tmp/example.npz
```

### 13.4 L1 训练

```bash
python scripts/rsl_rl/train.py \
  --task Tracking-Flat-L1-v0 \
  --motion_file /tmp/example.npz \
  --headless \
  --logger wandb \
  --log_project_name L1_Tracking \
  --run_name example_v1
```

### 13.5 L1 策略播放

```bash
python scripts/rsl_rl/play.py \
  --task Tracking-Flat-L1-v0 \
  --num_envs 1 \
  --load_run <训练输出目录名> \
  --checkpoint 5000 \
  --motion_file /tmp/example.npz
```

## 14. 接下来最推荐的使用方式

推荐按下面顺序推进：

1. 先挑一个短视频动作
2. 跑通 `GVHMR -> GMR -> CSV -> NPZ`
3. 先只做 `replay_npz.py` 检查动作质量
4. 动作没问题后，再开始训练
5. 训练出第一版 checkpoint 后，用 `play.py` 看策略质量
6. 确认基础链路稳定后，再做更多动作数据和调参

## 15. 本文对应的核心结论

这次迁移之后，当前工程已经不再是只面向 G1 的工作区，而是已经具备：

- 保留原有 G1 能力
- 新增 L1 资产
- 新增 L1 重定向
- 新增 L1 tracking 任务
- 新增 L1 预处理和回放
- 新增训练与播放对本地动作文件的直接支持

也就是说，当前 `beyondmimic_ws` 已经具备了 L1 的基础模仿学习训练能力。

如果后续需要继续推进，下一步最适合做的是：

- 先一起挑一个具体动作样例
- 逐步执行每个命令
- 每一步都检查输入输出和产物是否正确
- 直到第一条 L1 动作训练成功

## 16. 本机改代码、仿真机拉代码、大文件留本地

推荐协作方式：

- 本机负责修改代码、配置和文档
- 代码通过 `git push bm main` 同步
- 仿真机通过 `git pull bm main` 拉取更新
- 权重、数据集、`pkl/pt/npz`、训练输出只保留在本地磁盘，不进入 Git 仓库

仓库当前已经忽略以下大文件和目录：

- `*.pt`
- `*.pth`
- `*.pkl`
- `*.npz`
- `*.onnx`
- `GVHMR/inputs/checkpoints/`
- `**/checkpoints/`
- `GVHMR/train_test_dataset/`
- `outputs/`
- `videos/`
- `wandb/`

如果仿真机还有其他机器专用目录，不希望影响仓库其他机器，建议补充到：

- `.git/info/exclude`

常用流程：

```bash
# 本机开发前检查
git status --short

# 本机提交代码和文档
git add README.md docs .gitignore
git commit -m "Update docs or code"
git push bm main

# 仿真机同步代码
cd /home/dex/beyondmimic_ws
git pull bm main
```

如果某个大文件或大目录已经被 Git 跟踪过，需要先取消跟踪：

```bash
git rm -r --cached <path>
git commit -m "Stop tracking local large files"
```

详细说明见：

- [docs/git_sync_and_large_files.md](/home/dex/beyondmimic_ws/docs/git_sync_and_large_files.md)
