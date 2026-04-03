# 本机代码同步与大文件管理

## 1. 目标

这份文档用于固定一套协作方式：

- 本机负责修改代码、配置和 Markdown 文档
- 仿真机负责拉取最新代码并运行
- 大文件保留在仿真机本地，不进入 Git 仓库，不上传到 GitLab

统一原则：

- 代码进仓库
- 数据和权重留本地

## 2. 推荐同步方式

主流程采用 Git：

1. 本机修改代码和文档
2. 本机提交到 `bm/main`
3. 仿真机执行 `git pull bm main`

不推荐把权重、训练输出、实验数据直接提交到仓库。

## 3. 仓库级忽略规则

当前仓库的 `.gitignore` 已用于拦截常见大文件和实验产物，包括：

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

这些规则适合所有机器共享使用。

## 4. 仿真机本地专用忽略

如果仿真机上还有机器专用的大目录，不希望写进仓库统一规则，建议写入：

```text
.git/info/exclude
```

示例：

```bash
cd ~/beyondmimic_ws
printf "\nGVHMR/inputs/checkpoints/\n" >> .git/info/exclude
printf "GVHMR/train_test_dataset/\n" >> .git/info/exclude
```

适用场景：

- 仅仿真机存在的目录
- 本地临时数据
- 本地下载的超大实验文件
- 不希望影响其他机器的专用目录

## 5. 已经被跟踪的大文件如何处理

`.gitignore` 只对未跟踪文件生效。

如果某个大文件或大目录已经进入 Git 跟踪，需要先取消跟踪，再提交一次清理提交。

示例：

```bash
git rm -r --cached GVHMR/inputs/checkpoints
git rm -r --cached GVHMR/train_test_dataset
git commit -m "Stop tracking local large files"
```

说明：

- `--cached` 只取消 Git 跟踪
- 磁盘上的实际文件仍然保留

## 6. 日常操作流程

### 6.1 本机开发

开发前先检查状态：

```bash
cd /Users/hanah/Desktop/Code/beyondmimic_ws
git status --short
```

确认没有大文件进入暂存区后，再提交代码和文档：

```bash
git add README.md docs .gitignore
git commit -m "Update code or docs"
git push bm main
```

### 6.2 仿真机同步

```bash
cd ~/beyondmimic_ws
git pull bm main
```

这一步只同步代码和文档，不应删除仿真机本地已有的大文件目录。

## 7. 推荐保留在本地的目录

建议以下内容只保留在仿真机本地，不参与提交：

- `GVHMR/inputs/checkpoints/`
- `GVHMR/train_test_dataset/`
- `outputs/`
- `videos/`
- `wandb/`
- 各类 `*.pkl`、`*.pt`、`*.npz`

## 8. 自检方法

本机提交前：

```bash
git status --short
git diff --cached --stat
```

检查目标：

- 不出现 `*.pkl`
- 不出现 `*.pt`
- 不出现 `*.npz`
- 不出现 `GVHMR/inputs/checkpoints/*`
- 提交内容只包含代码、配置、文档

仿真机更新后：

- `git pull bm main` 成功
- `GVHMR/inputs/checkpoints/` 仍然存在
- `GVHMR/train_test_dataset/` 仍然存在
- GVHMR、GMR、训练脚本仍可读取本地权重和数据
