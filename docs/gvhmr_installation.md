# GVHMR 安装说明

## 1. 文档用途

这份文档根据提供的 GVHMR 安装流程整理，便于在当前 `beyondmimic_ws` 工程里单独参考。

在这条 L1 模仿学习链路里，GVHMR 的任务是：

- 从单目视频中恢复人体运动
- 产出后续 GMR 需要读取的 `hmr4d_results.pt`

完整链路如下：

`GVHMR -> GMR -> CSV -> NPZ -> replay -> train -> play`

## 2. 环境安装

### 2.1 官方标准安装流程

```bash
git clone https://github.com/zju3dv/GVHMR.git
cd GVHMR

conda create -y -n gvhmr python=3.10
conda activate gvhmr
pip install -r requirements.txt
pip install -e .
```

说明：

- 这里推荐单独创建一个 `gvhmr` conda 环境
- 不建议把 GVHMR、GMR、Isaac Lab 混装在一个环境里
- `pip install -e .` 表示以 editable 模式安装当前仓库

### 2.2 如果遇到 `chumpy` 安装报错

部分机器在执行：

```bash
pip install -r requirements.txt
```

时，可能会在 `chumpy` 上失败。  
如果出现这类问题，推荐改用下面这套兼容安装方式：

```bash
git clone https://github.com/zju3dv/GVHMR.git
cd GVHMR

conda create -y -n gvhmr python=3.10
conda activate gvhmr

python -m pip install --upgrade pip setuptools wheel
python -m pip install numpy==1.23.5
python -m pip install chumpy --no-build-isolation
python -m pip install -r requirements.txt
python -m pip install -e .
```

说明：

- 单独预装 `chumpy`，是为了避开 `pip install -r requirements.txt` 时常见的构建失败问题
- 如果官方标准流程能直接通过，优先使用官方标准流程
- 只有出现 `chumpy` 构建失败时，再切换到这一套兼容流程

补充说明：

- 如果需要在别的 repo 中以 editable 方式使用 `gvhmr`
- 可以尝试在 `settings.json` 中增加：

```json
{
  "python.analysis.extraPaths": ["path/to/your/package"]
}
```

### 2.3 可选安装：DPVO

说明：

- 这是可选项
- 如果需要更快的推理速度，官方这里注明了**不推荐**启用 DPVO

```bash
cd third-party/DPVO
wget https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.zip
unzip eigen-3.4.0.zip -d thirdparty && rm -rf eigen-3.4.0.zip
pip install torch-scatter -f "https://data.pyg.org/whl/torch-2.3.0+cu121.html"
pip install numba pypose
export CUDA_HOME=/usr/local/cuda-12.1/
export PATH=$PATH:/usr/local/cuda-12.1/bin/
pip install -e .
```

适用场景：

- 只有在明确需要 DPVO 相关功能时再装
- 如果只是为了打通 `视频 -> hmr4d_results.pt -> GMR -> L1` 这条链路，可以先不装

## 3. 输入输出目录

在 GVHMR 根目录下创建输入输出目录：

```bash
mkdir inputs
mkdir outputs
```

目录用途：

- `inputs`：放模型权重、数据集支持文件等
- `outputs`：放 demo 或推理生成的结果

## 4. 权重准备

先创建权重目录：

```bash
mkdir -p inputs/checkpoints
```

### 4.1 SMPL / SMPLX 权重

需要自行注册并下载：

- [SMPL](https://smpl.is.tue.mpg.de/)
- [SMPLX](https://smpl-x.is.tue.mpg.de/)

当前流程需要的**具体文件**如下。

#### SMPL 需要下载的文件

目标是拿到 SMPL 的 `pkl` body model 文件，并整理成：

```text
inputs/checkpoints/body_models/smpl/
├── SMPL_FEMALE.pkl
└── SMPL_MALE.pkl
```

如果下载包中的原始文件名类似下面这种，也属于正确文件：

```text
basicModel_f_lbs_10_207_0_v1.0.0.pkl
basicModel_m_lbs_10_207_0_v1.0.0.pkl
```

放置时可以直接保留原名，也可以按项目习惯整理成：

```text
SMPL_FEMALE.pkl
SMPL_MALE.pkl
```

不需要下载的内容包括：

- Maya 版本资源
- Unity 版本资源
- Blender add-on
- Unreal Plugin (USMPL)
- `.fbx` 资源

也就是说，当前流程需要的是 **SMPL body model 的 `.pkl` 文件本体**，而不是 DCC/引擎插件资源。

#### SMPL-X 需要下载的文件

目标是拿到 SMPL-X 的 `npz` body model 文件，并整理成：

```text
inputs/checkpoints/body_models/smplx/
├── SMPLX_NEUTRAL.npz
├── SMPLX_FEMALE.npz
└── SMPLX_MALE.npz
```

这一步优先关注：

- `SMPLX_NEUTRAL.npz`
- `SMPLX_FEMALE.npz`
- `SMPLX_MALE.npz`

如果下载包中包含更多附属文件，可以保留，但当前 GVHMR 主流程最核心的是上面这 3 个文件。

然后把文件放到下面的目录结构中：

```text
inputs/checkpoints/
├── body_models/smplx/
│   ├── SMPLX_NEUTRAL.npz
│   ├── SMPLX_FEMALE.npz
│   └── SMPLX_MALE.npz
└── body_models/smpl/
    ├── SMPL_FEMALE.pkl
    └── SMPL_MALE.pkl
```

含义说明：

- `SMPLX_NEUTRAL.npz` / `SMPLX_FEMALE.npz` / `SMPLX_MALE.npz`
  - 用于 SMPLX 参数预测和评估
- `SMPL_FEMALE.pkl` / `SMPL_MALE.pkl`
  - 用于渲染和评估

### 4.2 其他预训练模型

还需要从 Google Drive 下载其他预训练模型。

下载地址：

- [Google Drive - GVHMR pretrained models](https://drive.google.com/drive/folders/1eebJ13FUEXrKBawHpJroW0sNSxLjh9xD?usp=drive_link)

说明：

- 下载即代表同意对应许可证条款

下载后应放成下面的结构：

```text
inputs/checkpoints/
├── dpvo/
│   └── dpvo.pth
├── gvhmr/
│   └── gvhmr_siga24_release.ckpt
├── hmr2/
│   └── epoch=10-step=25000.ckpt
├── vitpose/
│   └── vitpose-h-multi-coco.pth
└── yolo/
    └── yolov8x.pt
```

## 5. 数据准备

官方提供了训练和评估用的**预处理数据**。

注意：

- 原始数据集由于许可证限制，官方不直接分发
- 需要从原始数据集官网自行下载原始数据、标注、视频等内容
- 这里提供的是预处理后的支持数据
- 下载这些预处理数据即表示同意原始数据集的使用条款，并且仅用于研究用途

下载地址：

- [Google Drive - GVHMR preprocessed data](https://drive.google.com/drive/folders/10sEef1V_tULzddFxzCmDUpsIqfv7eP-P?usp=drive_link)

将这些压缩包放到 `inputs/` 目录下，然后执行：

```bash
cd inputs
# Train
tar -xzvf AMASS_hmr4d_support.tar.gz
tar -xzvf BEDLAM_hmr4d_support.tar.gz
tar -xzvf H36M_hmr4d_support.tar.gz
# Test
tar -xzvf 3DPW_hmr4d_support.tar.gz
tar -xzvf EMDB_hmr4d_support.tar.gz
tar -xzvf RICH_hmr4d_support.tar.gz
```

解压完成后，目录结构应如下：

```text
inputs/
├── AMASS/hmr4d_support/
├── BEDLAM/hmr4d_support/
├── H36M/hmr4d_support/
├── 3DPW/hmr4d_support/
├── EMDB/hmr4d_support/
└── RICH/hmr4d_support/
```

## 6. 最小可用验证

如果目标只是打通当前 `beyondmimic_ws` 的 L1 流程，那么完成安装后，最重要的是验证 demo 能否正常运行。

运行：

```bash
cd /path/to/GVHMR
python tools/demo/demo.py --video=docs/example_video/tennis.mp4 -s
```

如果需要处理自定义视频：

```bash
python tools/demo/demo.py --video=/path/to/your_video.mp4 -s
```

验证通过的标准：

- 命令能正常运行完成
- 没有关键依赖报错
- 成功生成 `hmr4d_results.pt`

通常后续会得到类似这样的文件：

```text
GVHMR/outputs/demo/tennis/hmr4d_results.pt
```

## 7. 如何接到当前 L1 工程里

GVHMR 跑完后，下一步就是把结果送给 GMR 做 L1 重定向。

例如：

```bash
cd /Users/hanah/Desktop/Code/beyondmimic_ws/GMR
python scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file /path/to/hmr4d_results.pt \
  --robot l1 \
  --record_video \
  --save_path motions/L1/example.pkl
```

这一步如果也能跑通，说明：

- GVHMR 的输出格式正确
- GMR 能成功读取这份人体动作结果
- L1 流程第一段已经打通

## 8. 当前工程里真正需要关心的点

如果只是为了本工程使用 GVHMR，不一定要立刻把它所有训练和评估数据都研究透。

当前最关键的是：

1. GVHMR 环境能正常创建
2. 权重位置正确
3. demo 能输出 `hmr4d_results.pt`
4. GMR 能读取这个 `pt`

只要这四点成立，后面的 L1 重定向和 BeyondMimic 训练就可以继续推进。

## 9. 一份最短操作清单

### 9.1 安装

```bash
git clone https://github.com/zju3dv/GVHMR.git
cd GVHMR

conda create -y -n gvhmr python=3.10
conda activate gvhmr
pip install -r requirements.txt
pip install -e .
```

### 9.2 准备目录

```bash
mkdir -p inputs/checkpoints
mkdir -p outputs
```

### 9.3 放置权重

确保至少这些内容到位：

- `inputs/checkpoints/body_models/smplx/...`
- `inputs/checkpoints/body_models/smpl/...`
- `inputs/checkpoints/gvhmr/...`
- `inputs/checkpoints/hmr2/...`
- `inputs/checkpoints/vitpose/...`
- `inputs/checkpoints/yolo/...`

### 9.4 跑 demo

```bash
python tools/demo/demo.py --video=/path/to/video.mp4 -s
```

### 9.5 接到 L1 流程

```bash
cd /Users/hanah/Desktop/Code/beyondmimic_ws/GMR
python scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file /path/to/hmr4d_results.pt \
  --robot l1 \
  --record_video \
  --save_path motions/L1/example.pkl
```

## 10. 总结

这份安装文档的核心目标不是替代官方仓库，而是在当前 `beyondmimic_ws` 项目里快速抓住重点：

- 怎么装 GVHMR
- 权重和数据放哪里
- demo 怎么跑
- 怎样验证它已经能接到 L1 迁移流程中

后续如果需要，可以继续补充一份 `GVHMR -> GMR` 的数据衔接文档，专门解释 `hmr4d_results.pt` 到 `example.pkl` 之间每一步在做什么。
