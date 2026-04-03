# GVHMR + GMR + beyondmimic_ws 全流程

更完整的中文迁移说明和操作手册见：

- [docs/l1_migration_and_workflow_zh.md](/Users/hanah/Desktop/Code/beyondmimic_ws/docs/l1_migration_and_workflow_zh.md)

## 一、GVHMR

安装及环境配置参照https://github.com/zju3dv/GVHMR/

**视频转换数据**

```shell
python tools/demo/demo.py --video=docs/example_video/tennis.mp4 -s
```

 其中，--video=/path/to/video，为输入（即需要处理）的视频路径

![1](assets/1.png)

## 二、GMR

安装和环境配置参照https://github.com/YanjieZe/GMR

**将数据转换重定向，并转换成csv格式**

```shell
python scripts/gvhmr_to_robot.py --gvhmr_pred_file <path_to_hmr4d_results.pt> --robot l1 --record_video --save_path motions/L1/L1.pkl
```

其中，--gvhmr_pred_file就是上面GVHMR生成的pt文件的路径，--save_path为转化出来的pkl的保存路径。

转换成功之后，会进行数据重定向视频播放，注意观察重定向效果。

```shell
python3 scripts/batch_gmr_pkl_to_csv.py --folder motions/L1/
```

其中，--folder为pkl保存的文件夹路径。

## 三、beyondmimic_ws

安装和环境配置参照https://github.com/HybridRobotics/whole_body_tracking

**首先需要注册wandb**：https://wandb.ai/home，这里有点麻烦，多问ai。

**将数据转成npz格式**

```shell
python scripts/csv_to_npz.py --robot l1 --input_file {motion_name}.csv --input_fps 30 --output_name {motion_name} --headless
```

其中，--input_file为本地保存的csv文件路径，--output_name为wandb保存的run名称（注意只有名字不要后缀和路径）。

**如果保存至 tmp，下游也可以直接用 `--motion_file /tmp/{motion_name}.npz`**

```shell
mv /tmp/kunkun.npz /path/to/beyondmimic_ws/whole_body_tracking/motions/
```

如果脚本未自动上传，手动上传，脚本见manual_upload.py，运行python manual_upload.py即可

```python
# 配置信息
PROJECT_NAME = "my-g1-motions"  # 修改项目名，避开保留前缀
ARTIFACT_NAME = "kunkun" 
FILE_PATH = "motions/kunkun.npz"
```

现在仓库已经内建两种来源：

- 用 `--registry_name` 从 WandB 拉取动作
- 用 `--motion_file` 直接指定本地 `.npz`

先检查动作是否正确：

```shell
python scripts/replay_npz.py --robot l1 --registry_name=yiqiupeter-nwpu/my-l1-motions/kunkun:latest
```

其中，--registry_name={your-organization}-org/wandb-registry-motions/{motion_name}

![2](assets/3.png)

确认无误后，开始训练

```shell
python scripts/rsl_rl/train.py --task=Tracking-Flat-L1-v0 \
--registry_name=yiqiupeter-nwpu/my-l1-motions/kunkun:latest \
--headless --logger wandb \
--log_project_name L1_Kunkun_Auto \
--run_name kunkun_v1
```

当参数

![3](assets/2.png)

训练完成后，查看效果，不需要再手改 `play.py`：

运行

```shell
python scripts/rsl_rl/play.py \
--task=Tracking-Flat-L1-v0 \
--num_envs=1 \
--load_run {你的时间戳文件夹名} \
--checkpoint 5000 \#第多少次迭代文件
--motion_file /path/to/beyondmimic_ws/whole_body_tracking/motions/kunkun.npz
```

展现出如下效果即可

![4](assets/4.png)

## 四、Sim2real
