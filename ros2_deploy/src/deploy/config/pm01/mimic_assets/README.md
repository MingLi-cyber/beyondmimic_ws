# PM01 Mimic Assets

专门存放 PM01 的 mimic 动作资产（策略 PT + 轨迹）。

目录约定：

- `motions/<motion_name>/pt/`：该动作对应的 TorchScript `.pt` 文件
- `motions/<motion_name>/trajectory/`：该动作对应的轨迹文件（如 `.npz/.csv`）

当前预置动作目录：

- `motions/wander/`
- `motions/fight/`
- `motions/_template/`（新动作模板）

示例：

- `motions/wander/pt/policy.pt`
- `motions/wander/trajectory/wander_pm01.npz`
- `motions/fight/pt/policy.pt`
- `motions/fight/trajectory/fight_pm01.npz`

说明：

- `ros2_deploy.py` 当前仍默认读取 `src/deploy/config/pm01/policy/pt/{motion}.pt`。
- 如要直接使用本目录中的 PT，请在 launch 时显式传入：

```bash
ros2 launch robo_deploy sim_deploy.launch.py \
  controller_backend:=mimic_policy \
  motion:=wander \
  policy_path:=src/deploy/config/pm01/mimic_assets/motions/wander/pt/policy.pt
```
