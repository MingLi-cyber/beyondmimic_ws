# 问题记录

## 记录 01：GVHMR 安装、权重、数据与输出理解

### 问题 1：`gvhmr_installation.md` 中的权重准备和数据准备分别是为了什么

结论：

- 权重准备：为了让模型具备直接推理能力
- 数据准备：为了训练、微调、评测与复现实验

说明：

- 权重文件本质上是模型已经训练好的参数
- 这些参数加载后，GVHMR 才能从视频中恢复人体运动
- 数据集支持文件主要用于训练流程和测试流程，不是 demo 推理的首要前提

### 问题 2：什么是预训练

结论：

- 预训练指模型已经在较大规模数据上完成过一次训练
- 当前阶段通常直接加载这些训练好的参数做推理

说明：

- 预训练模型已经学到“视频到人体运动”的基本映射能力
- 当前工程使用预训练模型时，重点是推理而不是重新训练

### 问题 3：需要下载哪些 SMPL / SMPL-X 文件

结论：

- GVHMR 需要：
  - `inputs/checkpoints/body_models/smpl/SMPL_FEMALE.pkl`
  - `inputs/checkpoints/body_models/smpl/SMPL_MALE.pkl`
  - `inputs/checkpoints/body_models/smplx/SMPLX_NEUTRAL.npz`
  - `inputs/checkpoints/body_models/smplx/SMPLX_FEMALE.npz`
  - `inputs/checkpoints/body_models/smplx/SMPLX_MALE.npz`
- GMR 需要：
  - `assets/body_models/smplx/SMPLX_NEUTRAL.pkl`
  - `assets/body_models/smplx/SMPLX_FEMALE.pkl`
  - `assets/body_models/smplx/SMPLX_MALE.pkl`

补充说明：

- SMPL 下载时，重点关注 `.pkl` body model 文件
- GMR 的 SMPL-X 重点关注 `.pkl` body model 文件
- GVHMR 的 SMPL-X 重点关注 `.npz` body model 文件
- Maya、Unity、Blender、Unreal Plugin、`.fbx` 等资源不属于当前主流程所需文件

### 问题 4：这些训练集和测试集数据一定要安装吗

结论：

- 如果目标只是运行 demo、生成 `hmr4d_results.pt`，这些训练/测试数据可以先不安装
- 如果目标是训练 GVHMR、复现实验或做 benchmark 评估，则需要准备

涉及的数据包括：

```bash
# Train
AMASS_hmr4d_support.tar.gz
BEDLAM_hmr4d_support.tar.gz
H36M_hmr4d_support.tar.gz

# Test
3DPW_hmr4d_support.tar.gz
EMDB_hmr4d_support.tar.gz
RICH_hmr4d_support.tar.gz
```

### 问题 5：为什么这些数据分成 Train 和 Test

结论：

- Train：用于训练模型
- Test：用于评估模型泛化能力

说明：

- 训练集用于让模型学习参数
- 测试集用于验证模型在未见数据上的表现
- 不区分训练集和测试集，会导致评估结果失真

### 问题 6：不安装这些数据集，仅安装预训练模型，是否也能从视频生成人体运动 `pt`

结论：

- 可以

说明：

- 只要环境安装完成
- 权重文件准备正确
- demo 运行正常

通常就可以执行：

```bash
python tools/demo/demo.py --video=/path/to/video.mp4 -s
```

并生成：

```text
hmr4d_results.pt
```

### 问题 7：安装数据集之后是否就可以训练 GVHMR

结论：

- 可以

说明：

- GVHMR 本质上是一个神经网络系统
- 在准备好数据、权重和训练环境后，可以进行训练、微调和评估
- 训练完成后，模型对视频生成人体运动 `pt` 的效果可能发生变化

### 问题 8：这些数据集是不是就是各种动作，模型训练后就具备泛化能力

结论：

- 可以这样理解

说明：

- 这些数据集中包含了大量人体动作和场景样本
- 例如走路、跑步、跳跃、转身、坐下、起身等
- 训练过程会让模型学习视频到 3D 人体运动的映射关系
- 数据覆盖越丰富，模型通常越容易获得更好的泛化能力

需要注意：

- 泛化能力不是无限的
- 训练数据分布仍然会影响模型擅长和不擅长的动作类型

### 问题 9：`chumpy` 安装报错应如何处理

结论：

- 推荐先单独安装 `chumpy`，再安装其余依赖

推荐命令：

```bash
conda activate gvhmr

python -m pip install --upgrade pip setuptools wheel
python -m pip install numpy==1.23.5
python -m pip install chumpy --no-build-isolation
python -m pip install -r requirements.txt
python -m pip install -e .
```

原因：

- `chumpy` 属于较老的包
- 在隔离构建环境中，常出现构建依赖处理异常
- 单独安装通常更稳定

## 后续记录方式

后续遇到的新问题，建议继续按下面结构追加：

- 问题背景
- 现象或报错
- 定位结果
- 解决方案
- 是否影响主流程

## 记录 02：GMR 安装目录错误导致 `pip install -e .` 失败

### 问题 1：在 `~/beyondmimic_ws` 顶层执行 `pip install -e .`，报错不是 Python project

报错现象：

```text
ERROR: file:///home/dex/beyondmimic_ws does not appear to be a Python project:
neither 'setup.py' nor 'pyproject.toml' found.
```

结论：

- 这是安装目录错误，不是 GMR 包本身损坏

原因：

- `~/beyondmimic_ws` 顶层目录是工作区
- 顶层工作区不是一个单独的 Python 包
- 当前要安装的是 `~/beyondmimic_ws/GMR` 子目录

正确做法：

```bash
conda activate gmr
cd ~/beyondmimic_ws/GMR
python -m pip install --upgrade pip setuptools wheel
python -m pip install -e .
conda install -c conda-forge libstdcxx-ng -y
```

补充说明：

- `conda create -n gmr python=3.10 -y` 正常
- `conda install -c conda-forge libstdcxx-ng -y` 也正常
- 唯一需要重跑的是在正确目录下重新执行 `python -m pip install -e .`

### 问题 2：当前工作区里的几个 Python 项目应分别从哪里安装

结论：

- GVHMR 从 `~/beyondmimic_ws/GVHMR` 安装
- GMR 从 `~/beyondmimic_ws/GMR` 安装
- whole_body_tracking 从 `~/beyondmimic_ws/whole_body_tracking` 安装

对应命令：

```bash
# GVHMR
cd ~/beyondmimic_ws/GVHMR
python -m pip install -e .

# GMR
cd ~/beyondmimic_ws/GMR
python -m pip install -e .

# whole_body_tracking
cd ~/beyondmimic_ws/whole_body_tracking
python -m pip install -e source/whole_body_tracking
```

## 记录 03：GVHMR demo 缺少 `coco_aug_dict.pth`

### 问题 1：运行 `python tools/demo/demo.py --video=... -s` 时，报 `coco_aug_dict.pth` 缺失

报错现象：

```text
FileNotFoundError: [Errno 2] No such file or directory:
'/home/dex/beyondmimic_ws/GVHMR/hmr4d/utils/body_model/coco_aug_dict.pth'
```

结论：

- 根因不是 conda 环境损坏
- 根因不是权重目录放错
- 根因是之前下载的 `GVHMR` 代码库不是官方仓库，导致仓库内容不完整

定位结果：

- 代码在 `hmr4d/utils/geo/augment_noisy_pose.py` 中会直接加载：

```text
hmr4d/utils/body_model/coco_aug_dict.pth
```

- 当前本地 `GVHMR` 目录中缺少这个文件
- 结合排查结果，最终确认是 `GVHMR` 代码来源不对，不是官方仓库版本

解决方案：

1. 删除当前错误来源的 `GVHMR` 文件夹
2. 重新从官方仓库获取 `GVHMR`
3. 按安装文档重新配置环境、权重和 demo

建议处理方式：

```bash
cd ~/beyondmimic_ws
rm -rf GVHMR
git clone https://github.com/zju3dv/GVHMR.git
```

后续再重新执行：

```bash
cd ~/beyondmimic_ws/GVHMR
conda activate gvhmr
python tools/demo/demo.py --video=docs/example_video/tennis.mp4 -s
```

### 问题 2：这一类问题的判断原则

结论：

- 如果缺失的是仓库内部代码资源文件，优先怀疑仓库来源或仓库完整性

说明：

- 权重缺失通常发生在 `inputs/checkpoints/...`
- 仓库内部资源缺失通常发生在项目源码目录内部
- 如果缺失路径位于源码目录中，且官方仓库正常情况下应包含该文件，优先检查：
  - 是否为官方仓库
  - 是否 clone 完整
  - 是否误用了其他来源的压缩包或二次打包版本

## 记录 04：本机改代码、仿真机运行，但权重和数据不进入 Git 仓库

### 问题 1：仿真机已下载很多大文件，后续仍需在本机修改代码和文档，并由仿真机接收代码更新运行，但不希望上传 `pkl/pt/npz` 等大文件

结论：

- 推荐继续使用 Git 同步代码
- 大文件只保留在仿真机本地
- 代码和文档提交到 `bm/main`
- 仿真机通过 `git pull bm main` 获取更新

推荐原则：

- 代码进仓库
- 数据和权重留本地

仓库级处理方式：

- 通过 `.gitignore` 忽略：
  - `*.pt`
  - `*.pth`
  - `*.pkl`
  - `*.npz`
  - `*.onnx`
  - `GVHMR/inputs/checkpoints/`
  - `**/checkpoints/`
  - `GVHMR/train_test_dataset/`

仿真机本地附加保护：

- 如有机器专用目录，可写入 `.git/info/exclude`

### 问题 2：为什么仅靠 `.gitignore` 还不够

结论：

- `.gitignore` 只对未跟踪文件生效
- 已经被 Git 跟踪过的大文件或目录，需要先取消跟踪

处理方式：

```bash
git rm -r --cached <path>
git commit -m "Stop tracking local large files"
```

说明：

- `--cached` 只移除 Git 跟踪关系
- 本地实际文件仍然保留

### 问题 3：推荐保留在仿真机本地、不进入仓库的目录有哪些

建议目录：

- `GVHMR/inputs/checkpoints/`
- `GVHMR/train_test_dataset/`
- `outputs/`
- `videos/`
- `wandb/`

### 问题 4：推荐日常操作流程是什么

本机：

```bash
git status --short
git add README.md docs .gitignore
git commit -m "Update code or docs"
git push bm main
```

仿真机：

```bash
cd ~/beyondmimic_ws
git pull bm main
```

## 记录 05：GVHMR demo 路径错误与 PyTorch 2.6+ 权重加载兼容问题

### 问题 1：在工作区顶层运行 GVHMR demo，提示找不到 `tools/demo/demo.py`

报错现象：

```text
python: can't open file '/home/dex/beyondmimic_ws/tools/demo/demo.py': [Errno 2] No such file or directory
```

结论：

- 这是运行目录错误，不是 GVHMR 环境损坏

原因：

- `beyondmimic_ws` 顶层是总工作区
- `tools/demo/demo.py` 位于 `GVHMR/tools/demo/demo.py`
- 在顶层直接运行 `python tools/demo/demo.py ...` 时，Python 会去找 `/home/dex/beyondmimic_ws/tools/demo/demo.py`，这个文件不存在

正确做法：

```bash
cd /home/dex/beyondmimic_ws/GVHMR
conda activate gvhmr
python tools/demo/demo.py --video=docs/example_video/tennis.mp4 -s
```

补充说明：

- 如果已经在 `/home/dex/beyondmimic_ws/GVHMR`，不要再执行 `cd GVHMR/`
- 这时再执行 `cd GVHMR/` 会报：

```text
bash: cd: GVHMR/: 没有那个文件或目录
```

### 问题 2：GVHMR demo 在 YOLO 权重加载时报 `_pickle.UnpicklingError`

报错现象：

```text
_pickle.UnpicklingError: Weights only load failed.
In PyTorch 2.6, we changed the default value of the `weights_only` argument in `torch.load` from `False` to `True`.
Unsupported global: GLOBAL ultralytics.nn.tasks.DetectionModel
```

结论：

- 根因是 PyTorch 2.6+ 的 `torch.load` 默认行为变化，与当前 `ultralytics` 加载本地 `yolov8x.pt` 的方式不兼容
- 不是 `yolov8x.pt` 缺失；本地权重文件存在于：

```text
/home/dex/beyondmimic_ws/GVHMR/inputs/checkpoints/yolo/yolov8x.pt
```

定位结果：

- 报错发生在：

```text
GVHMR/hmr4d/utils/preproc/tracker.py
```

- 触发代码是 `Tracker()` 初始化中的：

```python
YOLO(PROJ_ROOT / "inputs/checkpoints/yolo/yolov8x.pt")
```

解决方案：

- 在 `tracker.py` 中增加一个局部兼容补丁
- 只在初始化 YOLO 本地可信权重时，临时把 `torch.load` 的 `weights_only` 默认值设为 `False`
- 初始化完成后立即恢复原始 `torch.load`

验证方式：

```bash
cd /home/dex/beyondmimic_ws/GVHMR
conda activate gvhmr
python -c "from hmr4d.utils.preproc.tracker import Tracker; Tracker(); print('tracker ok')"
```

成功标准：

```text
tracker ok
```

然后重新运行：

```bash
python tools/demo/demo.py --video=docs/example_video/tennis.mp4 -s
```

如果最终生成下面文件，说明 GVHMR demo 成功：

```text
outputs/demo/tennis/hmr4d_results.pt
```

## 记录 06：PM01 训练与新版 `rsl_rl` 接口兼容问题

### 问题 1：`Tracking-Flat-PM01-v0` 启动训练时，报 `KeyError: 'class_name'`

触发命令：

```bash
cd /home/dex/beyondmimic_ws/whole_body_tracking
conda activate env_isaaclab

timeout 180s python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-v0 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz \
  --num_envs 64 \
  --max_iterations 5 \
  --headless
```

报错现象：

```text
KeyError: 'class_name'
```

结论：

- 根因不是 `PM01 npz` 动作文件损坏
- 根因不是 `PM01` 环境注册失败
- 根因是当前 `whole_body_tracking` 里仍在使用旧版 `policy` 配置写法，而本机 `env_isaaclab` 中的 `rsl_rl` 已经按新版 `actor/critic` schema 取配置

定位结果：

- 旧配置来自各任务的 `rsl_rl_ppo_cfg.py`，例如：
  - `whole_body_tracking/source/whole_body_tracking/whole_body_tracking/tasks/tracking/config/pm01/agents/rsl_rl_ppo_cfg.py`
- 训练入口在：
  - `whole_body_tracking/scripts/rsl_rl/train.py`
- CLI 配置更新在：
  - `whole_body_tracking/scripts/rsl_rl/cli_args.py`
- 当前训练流程会把 `agent_cfg.to_dict()` 直接交给新版 `rsl_rl`
- 新版 `rsl_rl` 在构造 PPO 时会读取：

```text
cfg["actor"]["class_name"]
cfg["critic"]["class_name"]
```

- 但旧配置只有 `policy`，没有 `actor/critic`，因此触发 `KeyError: 'class_name'`

解决方案：

- 在 `whole_body_tracking/scripts/rsl_rl/cli_args.py` 中增加兼容逻辑
- 在 CLI 更新完成后，自动调用 Isaac Lab 提供的 deprecated config 迁移逻辑
- 把旧版 `policy` 配置自动转换成新版 `actor/critic`
- 同时补上默认的：

```python
obs_groups = {"actor": ["policy"], "critic": ["critic"]}
```

修复后效果：

- `train.py`
- `play.py`
- `export.py`

都会通过同一条配置兼容逻辑，避免分别报错

### 问题 2：修复 `class_name` 后，训练在保存第一个模型时又报 `AttributeError: 'MotionOnPolicyRunner' object has no attribute 'logger_type'`

报错现象：

```text
AttributeError: 'MotionOnPolicyRunner' object has no attribute 'logger_type'
```

结论：

- 根因不是训练本身没跑起来
- 根因是训练已经进入第 0 个 iteration，并在保存 checkpoint 时触发了自定义 runner 的旧接口兼容问题

定位结果：

- 自定义 runner 文件在：
  - `whole_body_tracking/source/whole_body_tracking/whole_body_tracking/utils/my_on_policy_runner.py`
- 当前文件仍按旧版 `rsl_rl` 接口使用：

```python
self.logger_type
self.alg.policy
self.obs_normalizer
```

- 但新版 `rsl_rl` 的 logger 信息在：

```python
self.logger.logger_type
```

- 导出时也更适合通过 `self.alg.get_policy()` 获取当前 policy

解决方案：

- 在 `my_on_policy_runner.py` 中补充新版兼容访问方式
- 通过辅助函数统一获取：
  - logger 类型
  - 导出用 policy
  - actor normalizer
- 只有当 logger 实际为 `wandb` 且 `wandb.run` 存在时，才执行 ONNX 导出和 artifact 关联逻辑

### 问题 3：修复后如何验证训练链路已经打通

验证方法 1：短训练 smoke test

```bash
timeout 180s python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-v0 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz \
  --num_envs 64 \
  --max_iterations 5 \
  --headless
```

验证结果：

- 命令成功跑完 `5/5` iteration
- 训练过程可以正常打印 reward / termination / motion metrics
- 进程以退出码 `0` 正常结束

验证方法 2：更短的一轮回归检查

```bash
timeout 120s python /home/dex/beyondmimic_ws/whole_body_tracking/scripts/rsl_rl/train.py \
  --task Tracking-Flat-PM01-v0 \
  --motion_file /home/dex/beyondmimic_ws/whole_body_tracking/motions/walk_pm01.npz \
  --num_envs 64 \
  --max_iterations 1 \
  --headless
```

验证结果：

- 单轮训练可以正常完成
- 不再出现：
  - `KeyError: 'class_name'`
  - `AttributeError: 'MotionOnPolicyRunner' object has no attribute 'logger_type'`

### 问题 4：这次问题是否影响主流程

结论：

- 会影响 `PM01` 训练主流程
- 不修复时，`train.py` 无法正常完成 smoke test
- 修复后，`PM01` 本地 `motion_file` 训练链路已可正常运行

补充说明：

- 控制台里仍可能看到 `policy` deprecated warning，这是旧配置风格的提示，不再阻塞训练
- 控制台里仍可能看到部分 `Isaac Sim / URDF` 警告，这些在当前验证中未阻塞训练完成
- 如果后续要进一步清理 warning，可以把各机器人 PPO 配置从旧版 `policy` 写法升级为新版原生 `actor/critic` 写法

## 记录 07：部署时参考轨迹不从 NPZ 读取，而是嵌入 policy.pt 的设计原因

### 问题：`ros2_deploy_fight_mimic.py` 中 `_get_reference()` 为什么传入全零观测让 policy 输出参考轨迹，而不是直接读 NPZ？

现象：部署脚本里有 `fight_pm01.npz`，但只用于获取总帧数（`_load_motion_frame_count`），真正的参考关节位置、速度、朝向全部通过 `policy.forward(zero_obs, time_step)` 从 `policy.pt` 内部获取。

结论：

- 这是有意设计，不是实现疏忽
- 目的是消除 policy 权重和参考轨迹之间的版本错配风险

版本错配场景：

- 你训练了一个 `policy.pt`，参考动作是视频 A 生成的 500 帧数据
- 几周后你用视频 B 重新生成了一份 `fight_pm01.npz`（600 帧，关节轨迹也不同）
- 部署时用了新的 `policy.pt`，但忘记更新 NPZ，或者反过来
- 没有任何报错——NPZ 能正常读、policy 能正常跑
- 但策略追的目标轨迹跟训练时见过的完全不同，在未见过的状态区域做外推，表现退化
- 你不会第一时间怀疑是"两个文件不搭"

实现方式：

- 导出脚本 `exporter.py` 中，`_OnnxMotionPolicyExporter` 在构造时把训练用的参考轨迹（`joint_pos`, `joint_vel`, `body_pos_w`, `body_quat_w`, `body_lin_vel_w`, `body_ang_vel_w`）全部以 tensor buffer 形式保存在模块属性中
- `forward(x, time_step)` 将 `time_step` 作为查表索引，同时返回 policy 推理的 action 和对应帧的参考数据
- `torch.jit.trace` 导出后，一个 `policy.pt` 文件 = 网络权重 + 完整参考轨迹，自包含、不可分割

为什么不全用 ONNX：

- `policy.onnx` 同样导出了完整的 7 个输出（含全部参考数据），理论上也可以用于部署
- 但 ONNX 推理需要 `onnxruntime`，部署环境不一定有；TorchScript 只需要 `torch`，部署机通常已有
- 因此部署脚本统一使用 `policy.pt`

设计收益：

- **版本一致性保证**：一个文件就是一个完整部署单元，不存在"选错配套文件"这件事
- **零额外成本**：一次 GPU 前向推理顺便完成查表，不需要额外 IO
- **部署简化**：只需携带一个 `policy.pt`，不依赖外部 NPZ 的版本匹配

### 问题 2：参考轨迹嵌入后，`output[3]` 是什么，为什么部署脚本不用？

结论：

- `output[3]` 是 `body_pos_w`（参考 anchor body 的世界坐标位置）

`exporter.py` 定义的 7 个输出：

| 索引 | 名称 | 部署脚本是否使用 |
|------|------|-----------------|
| output[0] | actions | 是 — 发给机器人 |
| output[1] | joint_pos | 是 — 构建观测中的参考关节位置 |
| output[2] | joint_vel | 是 — 构建观测中的参考关节速度 |
| output[3] | body_pos_w | 否 — 绝对世界位置，真机无全局定位 |
| output[4] | body_quat_w | 是 — yaw 对齐 + 构建观测 |
| output[5] | body_lin_vel_w | 否 — 当前观测不需要 |
| output[6] | body_ang_vel_w | 否 — 当前观测不需要 |

`body_pos_w` 是参考轨迹在 Isaac Sim 世界坐标系下的绝对位置。真机没有全局定位系统，无法提供自身世界坐标，因此自然无法使用这个信号来做观测对齐。部署脚本的核心对齐逻辑只依赖 yaw 朝向（`body_quat_w`），而非绝对位置。
