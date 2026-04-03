# GMR 安装说明与 PICO 备用方案

## 1. 文档用途

这份文档根据提供的 GMR 安装流程整理，并额外把 PICO Streaming to Robot 的方法单独保留下来，方便以后备用。

在当前 `beyondmimic_ws` 工程链路里，GMR 的核心任务是：

- 读取人体动作结果
- 把人体动作重定向为机器人动作
- 输出后续 BeyondMimic 可继续处理的机器人运动数据

当前主链路如下：

`GVHMR -> GMR -> CSV -> NPZ -> replay -> train -> play`

其中，PICO/TWIST2 这一部分不是当前 L1 训练主链路的必需项，而是保留为后续遥操作/流式输入方案的备用参考。

## 2. 适用系统

官方说明中提到：

- 代码已在 Ubuntu 22.04 / 20.04 上测试

建议优先在 Ubuntu 环境中安装和使用 GMR。

## 3. 环境安装

### 3.1 创建 conda 环境

```bash
conda create -n gmr python=3.10 -y
conda activate gmr
```

建议：

- 单独创建 `gmr` 环境
- 不要和 GVHMR、Isaac Lab 混装在一个环境里

### 3.2 安装 GMR

```bash
cd ~/beyondmimic_ws/GMR
conda activate gmr
python -m pip install --upgrade pip setuptools wheel
python -m pip install -e .
```

说明：

- 安装目录必须是 `~/beyondmimic_ws/GMR`，不能在 `~/beyondmimic_ws` 顶层工作区直接执行
- `python -m pip install -e .` 表示以 editable 模式安装当前 GMR 仓库
- 如果在工作区顶层直接执行 `pip install -e .`，通常会出现：

```text
does not appear to be a Python project: neither 'setup.py' nor 'pyproject.toml' found
```

原因是：

- `beyondmimic_ws` 顶层是工作区，不是单独的 Python 包
- `GMR/` 子目录才是当前要安装的 Python 项目

### 3.3 SMPLX 文件格式注意事项

在安装好 `smplx` 之后，如果使用的是 **SMPL-X 的 `pkl` 文件**，需要手动修改：

- `smplx/body_models.py`

将其中的：

- `ext = "npz"`

改成：

- `ext = "pkl"`

这个改动的目的，是让 `smplx` 正确读取本地 SMPL-X body model 文件格式。

### 3.4 解决可能的渲染问题

如果遇到一些渲染相关问题，可以执行：

```bash
conda install -c conda-forge libstdcxx-ng -y
```

## 4. 数据准备

## 4.1 SMPLX body model

需要从 [SMPL-X](https://smpl-x.is.tue.mpg.de/) 下载 SMPL-X body models，并放到：

- `assets/body_models`

当前流程需要的**具体文件**如下：

```text
assets/body_models/smplx/
├── SMPLX_NEUTRAL.pkl
├── SMPLX_FEMALE.pkl
└── SMPLX_MALE.pkl
```

也就是说，GMR 当前需要的是 **SMPL-X body model 的 `.pkl` 文件本体**。

优先确认下载到的是：

- `SMPLX_NEUTRAL.pkl`
- `SMPLX_FEMALE.pkl`
- `SMPLX_MALE.pkl`

不需要下载的内容包括：

- Maya 版本资源
- Unity 版本资源
- Blender add-on
- Unreal Plugin
- `.fbx` 资源

如果下载包中原始文件已经是以上名字，直接放到对应目录即可。

目录结构应如下：

```text
assets/body_models/smplx/
├── SMPLX_NEUTRAL.pkl
├── SMPLX_FEMALE.pkl
└── SMPLX_MALE.pkl
```

这一步很关键，因为 GMR 在读取 SMPL-X 人体动作时需要这些 body model 文件。

## 4.2 AMASS 动作数据

需要从 [AMASS](https://amass.is.tue.mpg.de/) 下载原始 **SMPL-X** 数据。

说明：

- 可以下载到任意目录
- 注意不要下载 `SMPL+H` 数据

也就是说，GMR 这里需要的是：

- AMASS 的原始 SMPL-X 数据

## 4.3 OMOMO 动作数据

可以从 OMOMO 官方提供的 Google Drive 下载原始 OMOMO 数据：

- [OMOMO 数据下载地址](https://drive.google.com/file/d/1tZVqLB7II0whI-Qjz-z-AU3ponSEyAmm/view?usp=sharing)

下载后，需要用下面这个脚本把数据转换成 SMPL-X 格式：

- `scripts/convert_omomo_to_smplx.py`

也就是说，这部分流程是：

1. 下载 OMOMO 原始数据
2. 使用 `convert_omomo_to_smplx.py`
3. 把它处理成 GMR 可用的 SMPL-X 格式

## 4.4 LAFAN1 动作数据

可以从 LAFAN1 官方仓库下载原始 BVH 文件：

- [LAFAN1 官方仓库](https://github.com/ubisoft/ubisoft-laforge-animation-dataset)
- [lafan1.zip](https://github.com/ubisoft/ubisoft-laforge-animation-dataset/blob/master/lafan1/lafan1.zip)

这部分主要用于：

- BVH 数据到机器人动作的重定向实验

## 5. 人体动作与机器人动作的数据形式

为了更好理解 GMR，可以先记住两个核心概念。

### 5.1 Human motion data

每一帧的人体动作数据可以理解为一个字典：

- `(human_body_name, 3D 全局平移 + 全局旋转)`

其中旋转通常使用四元数表示。

默认约定：

- 四元数顺序是 `wxyz`

这样做是为了和 MuJoCo 对齐。

### 5.2 Robot motion data

每一帧的机器人动作数据可以理解为一个三元组：

- `(robot_base_translation, robot_base_rotation, robot_joint_positions)`

也就是：

- 机器人根部平移
- 机器人根部旋转
- 机器人关节角

这个理解非常重要，因为后面 GMR 输出的 `pkl` / `csv` 本质上就是在表达这些内容。

## 6. 当前工程里最需要的 GMR 能力

对于当前 `beyondmimic_ws` 的 L1 迁移来说，GMR 最关键的是以下几点：

1. GMR 环境能正常安装
2. SMPL-X body model 路径正确
3. `scripts/gvhmr_to_robot.py` 能运行
4. 能把 `hmr4d_results.pt` 转成 `pkl`
5. 能进一步把 `pkl` 转成 `csv`

只要这些能力具备，当前 L1 训练主链路就能继续推进。

## 7. 当前 L1 流程里 GMR 怎么用

在当前工程中，GVHMR 跑完后，会得到：

- `hmr4d_results.pt`

然后进入 GMR 执行：

```bash
cd /Users/hanah/Desktop/Code/beyondmimic_ws/GMR
python scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file /path/to/hmr4d_results.pt \
  --robot l1 \
  --record_video \
  --save_path motions/L1/example.pkl
```

接着再执行：

```bash
python3 scripts/batch_gmr_pkl_to_csv.py --folder motions/L1
```

这两步完成后，会得到：

- `example.pkl`
- `motions/L1/csv/example.csv`

这就是后续 BeyondMimic 处理的输入。

## 8. 最小可执行安装与验证清单

### 8.1 安装

```bash
conda create -n gmr python=3.10 -y
conda activate gmr

cd ~/beyondmimic_ws/GMR
python -m pip install --upgrade pip setuptools wheel
python -m pip install -e .

conda install -c conda-forge libstdcxx-ng -y
```

### 8.2 准备 body model

确保目录满足：

```text
assets/body_models/smplx/
├── SMPLX_NEUTRAL.pkl
├── SMPLX_FEMALE.pkl
└── SMPLX_MALE.pkl
```

### 8.3 接入 GVHMR 输出做验证

```bash
python scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file /path/to/hmr4d_results.pt \
  --robot l1 \
  --record_video \
  --save_path motions/L1/example.pkl
```

### 8.4 导出 CSV

```bash
python3 scripts/batch_gmr_pkl_to_csv.py --folder motions/L1
```

验证通过的标准：

- 能成功生成 `example.pkl`
- 能成功生成 `csv/example.csv`
- 重定向回放中机器人姿态整体合理

如果在安装阶段遇到：

```text
does not appear to be a Python project
```

优先检查：

- 当前目录是否为 `~/beyondmimic_ws/GMR`
- 是否误在 `~/beyondmimic_ws` 顶层执行了 `pip install -e .`

## 9. PICO Streaming to Robot（以后备用）

这一节是备用方案，不是当前 L1 训练主链路必需。

它对应的是：

- `[NEW] PICO Streaming to Robot (TWIST2)`

可以把它理解成：

- 使用 PICO 设备做流式输入
- 在 PC 侧接收数据
- 再把动作重定向到机器人

如果以后需要做：

- 遥操作
- 在线动作流输入
- XR 设备驱动的人形机器人控制

这一节就会很有用。

## 10. PICO 方案安装步骤

### 10.1 在 PICO 上安装 PICO SDK

官方说明：

1. 在 PICO 设备上安装 PICO SDK  
   参考这里：
   - [PICO SDK Release](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/)

### 10.2 在 PC 上安装 XRoboToolkit PC Service

在本地 PC 上：

- 下载 Ubuntu 22.04 的 deb 安装包：
  - [XRoboToolkit PC Service deb](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb)
- 或者从源码构建：
  - [XRoboToolkit-PC-Service repo](https://github.com/XR-Robotics/XRoboToolkit-PC-Service)

安装命令：

```bash
sudo dpkg -i XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb
```

安装完成后，应能在应用列表中看到：

- `xrobotoolkit-pc-service`

注意：

- 在开始 teleoperation 之前，记得先启动这个应用

### 10.3 构建 PICO PC Service SDK 和 Python SDK

```bash
conda activate gmr

git clone https://github.com/YanjieZe/XRoboToolkit-PC-Service-Pybind.git
cd XRoboToolkit-PC-Service-Pybind

mkdir -p tmp
cd tmp
git clone https://github.com/XR-Robotics/XRoboToolkit-PC-Service.git
cd XRoboToolkit-PC-Service/RoboticsService/PXREARobotSDK
bash build.sh
cd ../../../..

mkdir -p lib
mkdir -p include
cp tmp/XRoboToolkit-PC-Service/RoboticsService/PXREARobotSDK/PXREARobotSDK.h include/
cp -r tmp/XRoboToolkit-PC-Service/RoboticsService/PXREARobotSDK/nlohmann include/nlohmann/
cp tmp/XRoboToolkit-PC-Service/RoboticsService/PXREARobotSDK/build/libPXREARobotSDK.so lib/
# rm -rf tmp

# Build the project
conda install -c conda-forge pybind11
pip uninstall -y xrobotoolkit_sdk
python setup.py install
```

做完这一步后，按照原文意思就是：

- 此时 PICO streaming 相关 SDK 应已准备完成

## 11. PICO 方案如何尝试

可以参考 TWIST2 提供的脚本：

- [TWIST2 teleop.sh](https://github.com/amazon-far/TWIST2/blob/master/teleop.sh)

执行：

```bash
bash teleop.sh
```

按原文描述，正常情况下应能够：

- 在 MuJoCo 窗口中看到重定向后的机器人动作

## 12. 这部分为什么要保留

虽然当前 L1 迁移主链路并不依赖 PICO，但把这部分方法保留下来很有价值，因为以后可能会需要：

- 在线 teleop
- XR 输入设备驱动
- 实时动作流输入到 GMR
- 对接 TWIST2 一类的人机交互方案

所以这部分建议理解为：

- 当前不用
- 但后面很可能会派上用场

## 13. 总结

这份文档分成两部分：

- 前半部分：当前 `beyondmimic_ws` 必需的 GMR 安装与数据准备
- 后半部分：PICO/TWIST2 的备用方案

如果当前目标是先跑通 L1 训练链路，优先关注：

1. `conda create -n gmr python=3.10`
2. `pip install -e .`
3. `assets/body_models/smplx/` 准备好
4. `gvhmr_to_robot.py` 能跑
5. `batch_gmr_pkl_to_csv.py` 能导出 CSV

如果以后需要做在线遥操作或 XR 输入，再回来看 PICO 这一节即可。
