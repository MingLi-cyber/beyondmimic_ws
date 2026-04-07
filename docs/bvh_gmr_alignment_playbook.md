# L1 重定向操作流程（当前主线：GVHMR，附 BVH 历史流程）

## 当前主线：GVHMR -> GMR -> L1

当前主线已经从 BVH 切换为：

`GVHMR demo -> hmr4d_results.pt -> GMR(gvhmr_to_robot.py) -> L1 -> CSV`

这意味着：

- 当前 L1 主入口脚本是 `GMR/scripts/gvhmr_to_robot.py`
- 当前 L1 主 IK 配置是 `GMR/general_motion_retargeting/ik_configs/smplx_to_l1.json`
- `GMR/general_motion_retargeting/ik_configs/bvh_lafan1_to_l1.json` 进入冻结状态，不再作为当前主线调参入口

### GVHMR 示例工程产物

先按 GVHMR 官方示例工程跑 demo，得到：

- `GVHMR/outputs/demo/<video_name>/hmr4d_results.pt`

官方 demo 示例：

```bash
cd <path_to_GVHMR>
python tools/demo/demo.py --video=docs/example_video/tennis.mp4 -s
```

### macOS 上跑 GMR（L1）

注意：macOS 下带 MuJoCo viewer 的脚本固定使用 `mjpython`。

```bash
cd /Users/hanah/Desktop/Code/beyondmimic_ws/GMR
/opt/anaconda3/bin/conda run -n gmr mjpython scripts/gvhmr_to_robot.py \
  --gvhmr_pred_file <path_to_GVHMR>/outputs/demo/tennis/hmr4d_results.pt \
  --robot l1 \
  --rate_limit \
  --record_video \
  --save_path motions/L1/tennis_gvhmr.pkl
```

路径约定：

- 输入：`GVHMR/outputs/demo/<video_name>/hmr4d_results.pt`
- 视频输出：`GMR/videos/l1_hmr4d_results.mp4`
- 机器人动作输出：`GMR/motions/L1/<name>.pkl`

### 当前调参入口

GVHMR 链路在 GMR 中实际使用的是 `src_human="smplx"`，所以运行时读取的是：

- `GMR/general_motion_retargeting/ik_configs/smplx_to_l1.json`

后续如果出现：

- 站不直
- 腰部偏斜
- 双臂镜像反转
- 双腿交叉或屈膝

都优先修改 `smplx_to_l1.json`，不再回到 BVH 配置继续主线调参。

### 训练前导出 CSV

GVHMR 重定向得到 `pkl` 后，训练侧格式不变，继续走现有导出链路：

```bash
cd /Users/hanah/Desktop/Code/beyondmimic_ws/GMR
/opt/anaconda3/bin/conda run -n gmr python scripts/batch_gmr_pkl_to_csv.py \
  --folder motions/L1
```

### 这份文档下面的内容

下面保留的是你之前整理好的 BVH 对齐流程，作为历史经验和附录使用。当前主线推进时，请优先参考上面的 GVHMR 流程。

# BVH 到 GMR（L1）对齐操作流程（按 ik_config 教程落地版）

这份文档把《GMR 重定向配置文件(ik_config)生成步骤》的方法，映射到你当前工程主线：

`LAFAN1 BVH -> GMR(bvh_to_robot.py) -> L1 -> CSV`

适用范围：

- 当前只做已有 `l1` 的对齐调参
- 不包含“新增机器人到 `params.py`”开发步骤
- 使用已可运行环境 `/opt/anaconda3/envs/gmr`

## 1. 环境与路径确认

```bash
cd /Users/hanah/Desktop/Code/beyondmimic_ws/GMR
```

MuJoCo 基础验证：

```bash
/opt/anaconda3/bin/conda run -n gmr python -c "import mujoco as mj; print(mj.__version__)"
/opt/anaconda3/bin/conda run -n gmr python -c "import mujoco as mj; m=mj.MjModel.from_xml_path('assets/l1/xml/serial_dex_l1.xml'); d=mj.MjData(m); mj.mj_step(m,d); print(m.nq,m.nv,m.nu)"
```

期望输出：`3.6.0`，以及 `37 36 30`。

## 2. 基线备份与配置入口

本次核心配置文件：

- `general_motion_retargeting/ik_configs/bvh_lafan1_to_l1.json`

先做备份：

```bash
cp general_motion_retargeting/ik_configs/bvh_lafan1_to_l1.json \
  general_motion_retargeting/ik_configs/bvh_lafan1_to_l1.json.bak.$(date +%Y%m%d_%H%M%S)
```

## 3. 初始化旋转（rot_offset）

按照教程思路，先把 `ik_match_table1` 和 `ik_match_table2` 的所有 `rot_offset` 统一成单位四元数：

- `rot_offset = [1, 0, 0, 0]`（`wxyz`）
- 两张表必须同步修改

一键初始化命令：

```bash
/opt/anaconda3/bin/conda run -n gmr python - <<'PY'
import json
from pathlib import Path

p = Path("general_motion_retargeting/ik_configs/bvh_lafan1_to_l1.json")
cfg = json.loads(p.read_text())
for table in ("ik_match_table1", "ik_match_table2"):
    for _, row in cfg[table].items():
        row[4] = [1.0, 0.0, 0.0, 0.0]  # rot_offset (wxyz)
p.write_text(json.dumps(cfg, indent=4, ensure_ascii=False))
print("reset rot_offset done:", p)
PY
```

修改后做快速合法性检查：

```bash
/opt/anaconda3/bin/conda run -n gmr python -m json.tool \
  general_motion_retargeting/ik_configs/bvh_lafan1_to_l1.json >/dev/null && echo "ik_config json ok"
```

同步性检查（确认 table1/table2 对同名 frame 的 rot_offset 一致）：

```bash
/opt/anaconda3/bin/conda run -n gmr python - <<'PY'
import json
from pathlib import Path

p = Path("general_motion_retargeting/ik_configs/bvh_lafan1_to_l1.json")
cfg = json.loads(p.read_text())
t1 = cfg["ik_match_table1"]
t2 = cfg["ik_match_table2"]
common = sorted(set(t1.keys()) & set(t2.keys()))
mismatch = [k for k in common if t1[k][4] != t2[k][4]]
print("common keys:", len(common))
print("rot_offset mismatch keys:", len(mismatch))
if mismatch:
    print("sample:", mismatch[:10])
PY
```

## 4. MuJoCo 查看原始机器人坐标系（纯模型）

```bash
/opt/anaconda3/bin/conda run -n gmr python -m mujoco.viewer \
  --mjcf assets/l1/xml/serial_dex_l1.xml
```

界面操作（按教程）：

1. 左侧 `Physics -> Physical Parameters -> Gravity` 从 `[0 0 -9.81]` 改为 `[0 0 0]`
2. 按空格暂停（或左侧 `Simulation -> Pause`）
3. 点击 `Simulation -> Reset`
4. 左侧 `Rendering -> Frame` 选择 `Body`，显示关节坐标系
5. 右侧 `Joint` 面板可手动改关节角，用于观察“目标姿态”

## 5. GMR 重定向可视化（LAFAN1 -> L1）

注意：macOS 下带 viewer 的脚本必须用 `mjpython`。

```bash
/opt/anaconda3/bin/conda run -n gmr mjpython scripts/bvh_to_robot.py \
  --bvh_file assets/lafan1/aiming1_subject1.bvh \
  --format lafan1 \
  --robot l1 \
  --record_video \
  --video_path videos/l1_aiming1_subject1_round1.mp4 \
  --save_path motions/L1/aiming1_subject1_round1.pkl
```

如果只想快速看不录屏，可去掉 `--record_video --video_path`。

## 6. 参数迭代顺序（每轮只改 2~3 个参数）

严格按这个顺序：

1. 旋转变换：`rot_offset`
2. 缩放比例：`human_scale_table`
3. 位置变换：`pos_offset`
4. 权重：`pos_weight / rot_weight`

推荐调整次序（先腿后躯干）：

1. `hip_*`
2. `knee_*`
3. `ankle_*`
4. `torso/waist`

每改一轮，都重新执行第 5 节命令，保留新 `pkl/mp4` 便于对比。

单关节快速修改模板（同时改 table1/table2）：

```bash
/opt/anaconda3/bin/conda run -n gmr python - <<'PY'
import json
from pathlib import Path

p = Path("general_motion_retargeting/ik_configs/bvh_lafan1_to_l1.json")
cfg = json.loads(p.read_text())

frame = "ankle_roll_l_j6_link"     # 要修改的机器人 body/frame 名
new_pos_weight = 100
new_rot_weight = 50
new_pos_offset = [0.0, 0.0, 0.0]
new_rot_offset = [1.0, 0.0, 0.0, 0.0]  # wxyz

for table in ("ik_match_table1", "ik_match_table2"):
    if frame in cfg[table]:
        row = cfg[table][frame]
        row[1] = new_pos_weight
        row[2] = new_rot_weight
        row[3] = new_pos_offset
        row[4] = new_rot_offset
        print(f"updated {table}:{frame}")
    else:
        print(f"skip {table}:{frame} (not found)")

p.write_text(json.dumps(cfg, indent=4, ensure_ascii=False))
print("saved:", p)
PY
```

## 7. 四元数辅助命令（欧拉角 xyz -> wxyz）

```bash
/opt/anaconda3/bin/conda run -n gmr python - <<'PY'
from scipy.spatial.transform import Rotation as R

# 示例：x=90, y=0, z=0（单位：度）
euler_deg = [90, 0, 0]
r = R.from_euler("xyz", euler_deg, degrees=True)
x, y, z, w = r.as_quat()   # scipy 默认 xyzw
print("wxyz =", [w, x, y, z])
PY
```

把打印出来的 `wxyz` 写回 `rot_offset`。

## 7.1 真正调参阶段（双窗口法）

现在进入“真正调参”阶段，按下面步骤执行：

1. 明确两个窗口分工  
  窗口 A（`bvh_to_robot.py`）：看重定向结果 + 人体目标坐标系箭头。  
  窗口 B（`mujoco.viewer --mjcf`）：看机器人原始 body 坐标系（`Frame=Body`）。
2. 断点至少放行 1 帧  
  在断点处按 `F5` 继续，让 `while` 至少跑一帧；然后两个窗口都按空格暂停。
3. 只改一个关节（不要全身一起）  
  建议顺序：`hip -> knee -> ankle`，先从左腿开始。  
  例如先看 `ankle_roll_l_j6_link` 的方向差。
4. 同步改 `rot_offset` 两处  
  在 `bvh_lafan1_to_l1.json` 同时改：
- `ik_match_table1[frame][4]`
- `ik_match_table2[frame][4]`
四元数顺序是 `wxyz`。

5. 每轮重跑同一命令  
  每轮只改 1~2 个关节，重跑同一条 `bvh_to_robot.py` 命令观察变化。  
  变好就保留，变差就回退。

6. 最后再调权重  
  `rot_offset` 基本正确后，再微调 `pos_weight / rot_weight`，不要反过来。

- 红轴 = X
- 绿轴 = Y
- 蓝轴 = Z
- 在 MuJoCo 窗口里按 Tab（左面板）和 Shift+Tab（右面板）。

第一轮最小关节清单（建议）：
- `hip_yaw_l_j3_link`
- `ankle_roll_l_j6_link`
- `hip_yaw_r_j3_link`
- `ankle_roll_r_j6_link`

## 7.2 手动调整：怎么改、怎么比对

### A. 手动调整（单关节）

1. 选中一个关节（例如 `ankle_roll_l_j6_link`）。  
2. 在窗口 A 和窗口 B 都观察该 link 的红绿蓝三轴方向。  
3. 估算“从人体目标轴系转到机器人轴系”需要的欧拉角（先用 90 度整数角粗调）。  
4. 用第 7 节命令把欧拉角转换为 `wxyz`。  
5. 写回 `table1/table2` 的 `rot_offset`。  
6. 重跑回放验证，再决定保留/回退。

### B. 怎么比对（每轮验收）

每轮命名新文件，避免覆盖：

```bash
# round1
/opt/anaconda3/bin/conda run -n gmr mjpython scripts/bvh_to_robot.py \
  --bvh_file assets/lafan1/aiming1_subject1.bvh \
  --format lafan1 \
  --robot l1 \
  --record_video \
  --video_path videos/l1_aiming1_subject1_round1.mp4 \
  --save_path motions/L1/aiming1_subject1_round1.pkl

# round2（改完参数后）
/opt/anaconda3/bin/conda run -n gmr mjpython scripts/bvh_to_robot.py \
  --bvh_file assets/lafan1/aiming1_subject1.bvh \
  --format lafan1 \
  --robot l1 \
  --record_video \
  --video_path videos/l1_aiming1_subject1_round2.mp4 \
  --save_path motions/L1/aiming1_subject1_round2.pkl
```

比对规则（至少看这 4 点）：
- 同一时刻，目标箭头与机器人 link 轴向更一致。
- 脚底更平，脚尖异常上翘减少。
- 双腿交叉减少，膝/踝动作更连续。
- 上身不出现明显反向扭转或抖动增大。

满足“整体更好”才保留本轮参数，否则回退。

## 8. 导出训练输入 CSV

```bash
/opt/anaconda3/bin/conda run -n gmr python scripts/batch_gmr_pkl_to_csv.py --folder motions/L1
```

产物：

- `motions/L1/*.pkl`
- `motions/L1/csv/*.csv`（每帧 37 列 = `3(root_pos)+4(root_quat)+30(joint)`）

## 9. 每轮验收（固定动作回归）

建议至少用三段动作回归：`静站`、`直行`、`转身`。

通过标准：

- 静站：脚底平、脚尖不过度上翘
- 直行：腿不过度交叉、步态连续
- 转身：不过度外甩，躯干不过分前倾

任一动作明显退化则回退当前参数。

## 10. 常见问题

### Q1. macOS 报 `launch_passive requires mjpython`

带窗口的 GMR 脚本用：

```bash
/opt/anaconda3/bin/conda run -n gmr mjpython scripts/bvh_to_robot.py ...
```

不要用普通 `python`。

### Q2. 调了很久还是不对

先回到基线（备份文件），重新从 `[1,0,0,0]` 开始，避免“错误旋转叠加错误旋转”。

### Q3. 教程里有“新增机器人到 params.py”

这是新增机器人接入流程。你当前是已有 `l1` 调参，可以跳过，不需要改 `params.py`。
