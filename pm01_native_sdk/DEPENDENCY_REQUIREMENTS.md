# PM01 Native SDK 依赖安装需求表（跨机器部署）

适用范围：

- 新机器首次部署 `pm01_native_sdk`
- 目标：可在 MuJoCo 仿真运行 `pm01_edu` 的 `ready + wander` 链路

## 1. 依赖总表

| 类别 | 要求版本/条件 | 必选 | 作用 | 验收命令 |
|---|---|---|---|---|
| 操作系统 | Ubuntu 22.04（推荐） | 是 | 与 ROS2 Humble / SDK 容器匹配 | `lsb_release -a` |
| Docker Engine | `26.1.1`（README 推荐） | 是 | 容器运行环境 | `docker --version` |
| Docker Compose | `v2.27.0`（README 推荐） | 是 | 容器编排 | `docker compose version` |
| Docker 用户组 | 当前用户在 `docker` 组 | 是 | 免 `sudo` 运行容器 | `groups $USER | grep docker` |
| Git | 任意稳定版 | 是 | 拉取与更新代码 | `git --version` |
| NVIDIA Driver | 主机已正确安装 | 否（仅 GPU 仿真） | MuJoCo GPU 渲染 | `nvidia-smi` |
| NVIDIA Container Toolkit | 已安装并配置 docker runtime | 否（仅 GPU 仿真） | 容器透传 GPU | `docker info | grep -i runtime` |
| X11 图形环境 | 主机可用 `DISPLAY` | 是（GUI仿真） | MuJoCo 窗口显示 | `echo $DISPLAY` |

## 2. 主机侧安装命令（推荐按 README）

```bash
# Docker（中国大陆镜像源示例）
export DOWNLOAD_URL="https://mirrors.tuna.tsinghua.edu.cn/docker-ce"
curl -fsSL https://get.docker.com -o get-docker.sh
sudo sh get-docker.sh

# 允许当前用户免 sudo 运行 docker
sudo usermod -aG docker $USER
# 重新登录会话后生效
```

```bash
# 验收版本（README 推荐值）
docker --version
docker compose version
```

## 3. GPU 仿真附加依赖（可选）

```bash
# NVIDIA Container Toolkit
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg \
  && curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

## 4. SDK 容器生成与验收

```bash
cd /home/dex/beyondmimic_ws/pm01_native_sdk
./docker/generate.sh
engineai_robotics_env
```

容器内关键路径必须存在：

- `/opt/engineai_robotics_third_party`
- `/opt/engineai_robotics_hardware/lib/libmotor.so`

验收命令：

```bash
ls -la /opt/engineai_robotics_third_party
ls -la /opt/engineai_robotics_hardware/lib/libmotor.so
```

## 5. 运行前动态库兼容（按需，一般新容器做一次）

当出现 `libglog.so.2` / `libfmt.so.12` 报错时执行：

```bash
sudo ln -sf /opt/engineai_robotics_third_party/lib/libglog.so.3 /opt/engineai_robotics_third_party/lib/libglog.so.2
sudo ln -sf /opt/engineai_robotics_third_party/lib/libfmt.so.11 /opt/engineai_robotics_third_party/lib/libfmt.so.12
```

验收命令：

```bash
cd /home/dex/beyondmimic_ws/pm01_native_sdk
source ./env.sh
ldd build/_install/bin/src_executor | egrep "glog|fmt|motor|not found"
```

期望：不出现 `not found`。

## 6. 新机器最小验收清单

1. `engineai_robotics_env` 能进入容器。  
2. `./build.sh` 与 `./scripts/build_mujoco.sh` 成功。  
3. `./run.sh pm01_edu` 与 `./scripts/run_mujoco.sh pm01_edu` 可同时运行。  
4. 状态机可完成 `idle -> passive -> pd_stand -> ready -> wander`。  
5. `LB + RB` 任意时刻可回 `passive`。  
