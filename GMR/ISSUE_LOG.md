# GMR Issue Log

记录规则（从现在开始执行）：
- 出现问题时：先新增一条 `OPEN` 记录。
- 问题解决后：把同一条记录更新为 `RESOLVED`，补充根因、修改文件、验证命令。
- 每条记录都包含日期、现象、根因、修复、验证，便于回溯。

---

## 2026-04-05 | XSENS-BVH-L1-001 | RESOLVED

- 现象:
  `python scripts/bvh_to_robot.py --format lafan1 --bvh_file ...3DsMax.bvh --robot l1` 报错  
  `KeyError: 'LeftFoot'`
- 根因:
  该 BVH 是 Xsens 命名（`LeftHip/LeftKnee/LeftAnkle`），不符合 lafan1 命名（`LeftFoot/LeftToe`）。
- 修复:
  1. 新增 Xsens 到 L1 的 IK 配置 `bvh_xsens_to_l1.json`。  
  2. 在 `params.py` 注册 `bvh_xsens -> l1` 映射。  
  3. 在 `xsens_bvh_to_robot.py` 增加 `--robot l1`。  
  4. 在 `lafan1.py` 增加骨骼名校验，报错时明确提示改用 `xsens_bvh_to_robot.py`。
- 修改文件:
  `general_motion_retargeting/ik_configs/bvh_xsens_to_l1.json`  
  `general_motion_retargeting/params.py`  
  `scripts/xsens_bvh_to_robot.py`  
  `general_motion_retargeting/utils/lafan1.py`
- 验证:
  `python -m json.tool general_motion_retargeting/ik_configs/bvh_xsens_to_l1.json`  
  `python -m py_compile scripts/xsens_bvh_to_robot.py general_motion_retargeting/params.py general_motion_retargeting/utils/lafan1.py`

---

## 2026-04-05 | MAC-SETUP-001 | RESOLVED

- 现象:
  Mac 新环境安装 GMR 时，`conda run -n gmr` 一度出现环境路径冲突；`xsens_bvh_to_robot.py --help` 报缺失模块。
- 根因:
  1. 机器同时存在 Anaconda 与 Miniforge，首次命令存在环境定位混淆。  
  2. Xsens 工具链依赖 `PyQt6` 与 `matplotlib`，原始 `setup.py` 未显式安装这两项。
- 修复:
  1. 安装系统依赖：`glfw ffmpeg cmake pkg-config`。  
  2. 创建环境：`conda create -n gmr python=3.10 -y`。  
  3. 安装工程：`pip install -e .`。  
  4. 补装 Xsens 依赖：`pip install PyQt6 matplotlib`。
- 验证:
  `python -c "import mujoco,glfw,mink"`  
  `python scripts/xsens_bvh_to_robot.py --help`
