# ROS 2 Humble 跨平台 Docker 开发与部署环境

用于巡检机器人的统一开发环境：**Windows 开发、Docker 统一环境、Git 代码同步、树莓派 ARM64 部署运行**。

- 目标系统：Ubuntu 22.04
- ROS 版本：ROS 2 Humble
- 支持架构：`linux/amd64`（Windows + Docker Desktop）与 `linux/arm64`（树莓派 5 / Jetson Orin NX）
- 图形界面：**不需要**。树莓派无桌面，所有操作通过命令行完成

---

## 1. 总体架构

```
┌────────────────────────── Windows 11 ──────────────────────────┐
│  VS Code / Cursor ── Dev Containers ──┐                        │
│                                       ▼                        │
│                       Docker Desktop（WSL2 backend）            │
│                       容器：Ubuntu 22.04 + ROS 2 Humble         │
│                       源码 Volume 挂载 → 容器内 colcon 编译     │
└───────────────────────────────┬────────────────────────────────┘
                                │ git push / git pull
                     ┌──────────▼──────────┐
                     │   远程 Git 仓库      │
                     └──────────┬──────────┘
                                │
┌───────────────────────────────▼────────────────────────────────┐
│ 树莓派 5（8GB，64-bit Linux，无桌面）                            │
│   Docker Engine → 同源镜像（arm64 本地构建）                     │
│   docker compose 管理运行容器 → colcon build → 启动 ROS 2 节点   │
│   SSH 远程管理 / 日志 / 启停 / 故障排查                          │
└────────────────────────────────────────────────────────────────┘
```

关键约束（已落实到脚本与文档）：

| 约束 | 落地方式 |
|---|---|
| 两个平台各自编译 | `ros2_ws/.build-arch` 架构标记，跨架构复用产物直接报错 |
| 源码挂载、改代码不重建镜像 | `docker/docker-compose*.yml` 挂载仓库根到 `/workspace` |
| 运行中的机器人不被静默覆盖 | `start.sh` 拒绝重复启动；`deploy.sh` 编译失败不触碰运行版本 |
| 无桌面运行 | 树莓派不装桌面；RViz 用容器内 Xvfb + noVNC，浏览器观看 |
| 不提前实现自动化 | 第一阶段仅手动 `deploy.sh`，无 CI/CD、无跨主机 DDS 配置 |

---

## 2. 目录结构

```
xzl/
├── docker/                      # 镜像与编排
│   ├── Dockerfile               # 多阶段：base → dev → runtime → robot → robot-gui
│   ├── Dockerfile.sim           # 基于 robot-gui 追加 Gazebo（仿真）
│   ├── ros_entrypoint.sh        # 容器入口：加载 ROS 与 overlay
│   ├── healthcheck.sh           # 健康检查（兼容两种 DDS 分组）
│   ├── viz_entrypoint.sh        # Xvfb + x11vnc + noVNC 入口
│   ├── docker-compose.yml       # 运行模式（树莓派，无 GUI）
│   ├── docker-compose.dev.yml   # 开发模式（Dev Containers）
│   ├── docker-compose.viz.yml   # 可视化模式（浏览器看 RViz2/HMI）
│   ├── docker-compose.sim.yml   # 仿真模式（Gazebo + RViz2）
│   └── .env.example             # 环境变量模板
├── .devcontainer/
│   └── devcontainer.json        # VS Code / Cursor 一键进入容器
├── ros2_ws/
│   └── src/
│       └── YLR1D_ROS2/          # 真机控制包（双机械臂 + 全向底盘 + 升降躯干）
│           ├── src/bringup/     # 真机启动入口（real_robot_*.launch.py、viz_only）
│           ├── src/drivers/     # robot_driver / robot_sensors / robot_package(SDK)
│           ├── src/interfaces/  # robot_interfaces
│           ├── src/ThirdParty/  # 厂商框架（description/plan/hmi/decision/plant…）
│           └── External_lib/    # RobotConSys SDK（x64 + aarch64）
├── scripts/                     # 统一运维脚本（bash，Linux 宿主执行）
│   ├── lib/common.sh            # 公共库
│   ├── lib/build_in_container.sh
│   ├── build-image.sh  build.sh  start.sh  stop.sh
│   ├── status.sh  logs.sh  smoke-test.sh  deploy.sh
│   ├── env-check.sh  dev-container-setup.sh
├── docs/                        # 中文技术文档（见第 6 节）
├── logs/                        # 运行日志（不入库）
└── README.md
```

---

## 3. 快速开始

### 3.1 Windows 开发端

前置：Windows 11 + WSL2 + Docker Desktop（WSL2 backend）+ VS Code/Cursor + Dev Containers 扩展。

```powershell
# 1) 打开仓库并用 Dev Containers 进入容器
#    命令面板：Dev Containers: Reopen in Container
# 2) 容器内（终端已位于 /workspace）
bash scripts/build.sh          # 编译工作空间
bash scripts/smoke-test.sh --start   # 启动并自检
```

### 3.2 WSL2 Ubuntu 22.04 中执行脚本（推荐用于启停/状态）

```bash
cd /mnt/d/ZILIAO/毕业设计/xzl
bash scripts/env-check.sh      # 阶段一：环境体检
bash scripts/build-image.sh    # 构建镜像（首次）
bash scripts/build.sh          # 编译工作空间
bash scripts/start.sh --smoke  # 启动 + 链路自检
bash scripts/status.sh         # 查看状态
bash scripts/logs.sh           # 跟踪日志（Ctrl-C 退出）
bash scripts/stop.sh           # 优雅停止
```

### 3.3 树莓派部署端

```bash
git clone <仓库地址> ~/xzl && cd ~/xzl
bash scripts/env-check.sh      # 确认 arm64 + Docker Engine
bash scripts/build-image.sh    # 本地构建 arm64 镜像（不做交叉编译）
bash scripts/build.sh          # 首次编译
bash scripts/start.sh
# 之后每次更新：
bash scripts/deploy.sh         # 拉取 → 编译 → 切换 → 重启 → 自检（失败自动回滚）
```

---

## 4. 常用命令

| 目的 | 命令 |
|---|---|
| 环境体检 | `scripts/env-check.sh` |
| 构建镜像 | `scripts/build-image.sh [--dev|--runtime|--all]` |
| 编译工作空间 | `scripts/build.sh [--clean] [--packages-select 包名]` |
| 启动系统 | `scripts/start.sh [--force] [--smoke]` |
| 停止系统 | `scripts/stop.sh [--force]` |
| 查看状态 | `scripts/status.sh` |
| 查看日志 | `scripts/logs.sh [--tail N] [--deploy]` |
| 链路自检 | `scripts/smoke-test.sh` |
| 部署更新 | `scripts/deploy.sh [--yes] [--rollback]` |

所有脚本均支持 `--help`；危险操作（重启运行中的机器人、清理产物）默认需要人工确认，`--yes` 可跳过。

---

## 5. 与现有 ROS 1 代码的关系

本仓库是**新建**的 ROS 2 Humble 环境工程，不与既有代码混放：

- 现有机器人的业务代码是 `原始资料/TR-RD28&&YL-R1D/...` 下的两个 **ROS 1 Melodic catkin** 工作空间
  （`ros_r1d_device` / `ros_r1d_nav`），目标平台 aarch64；
- ROS 1 与 ROS 2 的构建系统（catkin/catkin_make vs ament/colcon）与中间件（TCPROS vs DDS）**不兼容**，
  不能直接放进本工作空间编译；
- 因此第一阶段只搭"环境骨架 + 最小可验证链路"，**未改动任何现有业务代码**；
- 后续如需迁移，建议按模块逐个移植（接口先行为主），不在本阶段进行。

---

## 6. 文档索引

| 文档 | 内容 |
|---|---|
| **[docs/开发手册.md](docs/开发手册.md)** | **必读**：日常开发/启动文件/RViz 显示/Gazebo 仿真/树莓派联动全流程 |
| [docs/00_实施进度.md](docs/00_实施进度.md) | 四阶段进度与验收证据 |
| [docs/01_环境检查报告.md](docs/01_环境检查报告.md) | 实测环境数据与结论 |
| [docs/02_架构设计.md](docs/02_架构设计.md) | 分层架构、目录规约、模块规划 |
| [docs/03_跨平台构建指南.md](docs/03_跨平台构建指南.md) | amd64/arm64 构建差异与操作步骤 |
| [docs/04_网络与DDS设计.md](docs/04_网络与DDS设计.md) | ROS 2 通信配置与跨主机扩展预案 |
| [docs/05_Windows开发流程.md](docs/05_Windows开发流程.md) | Dev Containers 使用与日常开发流程 |
| [docs/06_树莓派部署指南.md](docs/06_树莓派部署指南.md) | 从零配置树莓派部署端 |
| [docs/07_脚本使用说明.md](docs/07_脚本使用说明.md) | 各脚本参数、退出码与安全约束 |
| [docs/08_技术决策记录.md](docs/08_技术决策记录.md) | 关键架构决策与取舍 |
| [docs/09_未验证项与已知问题.md](docs/09_未验证项与已知问题.md) | 未验证功能与待办（诚实清单） |
| [docs/10_路径与依赖审计.md](docs/10_路径与依赖审计.md) | YLR1D_ROS2 的硬编码/架构/依赖问题与修复 |
| [CLAUDE.md](CLAUDE.md) | 项目工作手册与逐轮日志（给后续会话/协作者） |

---

## 7. 真机控制包 YLR1D_ROS2

`ros2_ws/src/YLR1D_ROS2` 是真实机器人控制包（双机械臂 + 全向底盘 + 升降躯干），
自带厂商框架 `src/ThirdParty/YLR1D_Controller` 与 RobotConSys SDK。

### 7.1 编译（需要 `robot` 镜像）

```bash
# 构建真机栈镜像（国内建议用镜像源，实测快 6 倍）
docker build -f docker/Dockerfile --target robot \
  --build-arg APT_MIRROR=mirrors.aliyun.com \
  --build-arg ROS_MIRROR=mirrors.aliyun.com \
  -t robot-ros2:humble-robot .

# 编译（Windows 侧 9p 限制，脚本会自动以 root 在容器内构建）
bash scripts/build.sh --image robot-ros2:humble-robot
```

### 7.2 RViz2 可视化（Windows 浏览器查看）

容器内没有 X 显示，因此用"虚拟显示 + 浏览器 VNC"：

```bash
docker build -f docker/Dockerfile --target robot-gui \
  --build-arg APT_MIRROR=mirrors.aliyun.com \
  --build-arg ROS_MIRROR=mirrors.aliyun.com \
  -t robot-ros2:humble-robot-gui .

docker compose -f docker/docker-compose.viz.yml up -d --no-build
# 浏览器打开：http://localhost:6080/vnc.html?autoconnect=1&resize=scale
```

默认启动 `bringup/viz_only.launch.py`（rsp + joint_state_publisher_gui + RViz2），
不依赖 SDK / Gazebo，用于查看模型、TF 与关节滑杆。

![RViz2 容器内渲染验证](docs/assets/rviz_viz.png)

> 截图由容器内 `import -window root` 捕获（1600×900），用于在无物理显示器的
> 环境下证明"模型 + TF + 面板确实渲染成功"。

### 7.3 与框架（Gazebo 仿真）的关系

真机栈不构建 `ylr1d_plant` / `ylr1d_bringup` / `ylr1d_test`（它们依赖 Gazebo），
已加 `COLCON_IGNORE`；真机启动入口是 `bringup` 包下的 `real_robot_*.launch.py`。

---

## 8. 状态声明

- **开发机（Windows/WSL2，amd64）实测**：镜像构建、`colcon build`、话题/服务通信、在线自检、
  脚本启停与状态、热修改、单元测试。
- **树莓派 5（Raspberry Pi OS 64-bit / Debian 13，arm64）真机实测**：
  环境检查、arm64 镜像导入、**本地编译 3 包**、启动与链路自检、
  `deploy.sh` 真实部署（GitHub 拉取 → 编译 → 切换 → 重启 → 自检）、
  以及"故意失败 → 自动回滚 → 复核旧版本可用"的完整闭环。
- **未验证**：Dev Containers 编辑器集成（本机无 VS Code）、串口/相机/GPIO 设备直通、
  长时间运行稳定性、开机自启。详见 [docs/09_未验证项与已知问题.md](docs/09_未验证项与已知问题.md)。
- 远程仓库：`https://github.com/wook-WYL/XZL.git`（公开）。
- 注意：树莓派访问 GitHub 存在**间歇性超时**，`deploy.sh` 已内置 `--retries` 重试，
  现场无网络时可用 `--no-pull`。
