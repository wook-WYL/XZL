# CLAUDE.md — 项目工作手册与轮次日志

> 本文件是**跨轮次的记忆载体**：每轮工作的目标、动作、验证结果与遗留问题都追加到
> 文末「轮次日志」。新会话接手时先读本文件 + `docs/00_实施进度.md`。
>
> 适用范围：本仓库根 `xzl/`。子目录 `ros2_ws/src/YLR1D_ROS2/` 另有一份厂商 CLAUDE.md
> （Gazebo 仿真框架的备忘录），两者不冲突：**本文件管环境与流程，厂商文件管框架内部约定**。

---

## 一、项目目标

在 Windows 上开发、Docker 统一环境、Git 同步、树莓派 ARM64 部署运行的 ROS 2 Humble 工程，
当前已接入真实机器人控制包 `YLR1D_ROS2`（双机械臂 + 全向底盘 + 升降躯干）。

| 端 | 环境 | 角色 |
|---|---|---|
| Windows 11 + WSL2 Ubuntu 22.04 | Docker Desktop（WSL2 backend） | 开发、编译、RViz2 可视化 |
| 树莓派 5（8GB，Raspberry Pi OS 64-bit / Debian 13） | Docker Engine 29.10.1 | 部署运行（无桌面） |
| 远程仓库 | <https://github.com/wook-WYL/XZL.git> | 代码同步（公开） |

---

## 二、目录与关键路径

```
xzl/
├── docker/                        # 镜像与编排
│   ├── Dockerfile                 # base → dev → runtime → robot → robot-gui
│   ├── docker-compose.yml         # 运行模式（树莓派，headless）
│   ├── docker-compose.dev.yml     # 开发模式（Dev Containers）
│   └── docker-compose.viz.yml     # 可视化模式（Xvfb+noVNC，Windows 浏览器看 RViz2）
├── ros2_ws/src/
│   └── YLR1D_ROS2/                # 真机控制包（厂商快照 + 本地适配）
│       ├── src/bringup/           # 真机启动（real_robot_*.launch.py + viz_only.launch.py）
│       ├── src/drivers/           # robot_driver / robot_sensors / robot_package(SDK)
│       ├── src/interfaces/        # robot_interfaces（msg/srv/action）
│       ├── src/ThirdParty/        # YLR1D_Controller 框架（description/plan/hmi/decision…）
│       └── External_lib/          # RobotConSys SDK（x64 + aarch64 分目录）
├── scripts/                       # 构建/启停/部署/镜像传输/静态检查
├── docs/                          # 中文技术文档
└── CLAUDE.md                      # 本文件
```

---

## 三、命令速查

```bash
# ---- 环境 ----
scripts/env-check.sh                       # 环境体检
scripts/lint.sh                            # 脚本语法 + shellcheck（提交前必跑）

# ---- 镜像 ----
scripts/build-image.sh --all               # dev + runtime（amd64）
docker build -f docker/Dockerfile --target robot \
  --build-arg APT_MIRROR=mirrors.aliyun.com \
  --build-arg ROS_MIRROR=mirrors.aliyun.com -t robot-ros2:humble-robot .
docker build -f docker/Dockerfile --target robot-gui \
  --build-arg APT_MIRROR=mirrors.aliyun.com \
  --build-arg ROS_MIRROR=mirrors.aliyun.com -t robot-ros2:humble-robot-gui .

# ---- 编译（Windows 侧必须 root，9p 限制）----
docker run --rm -v "$PWD:/workspace" --user 0:0 -w /workspace/ros2_ws \
  --entrypoint bash robot-ros2:humble-robot -lc \
  'source /opt/ros/humble/setup.bash && colcon build --symlink-install'

# ---- 可视化（Windows 浏览器看 RViz2）----
docker compose -f docker/docker-compose.viz.yml up -d --build
# 浏览器打开 http://localhost:6080/vnc.html?autoconnect=1&resize=scale

# ---- 树莓派 ----
scp ... wook@192.168.137.191:~/xzl/...     # 或 git bundle / sftp
bash scripts/build.sh && bash scripts/start.sh --smoke
bash scripts/deploy.sh --yes --retries 3
```

---

## 四、必须遵守的约束（踩过坑）

| # | 约束 | 原因 |
|---|---|---|
| 1 | 两个平台各自编译，禁止复用 `build/install/log` | 架构不同；`ros2_ws/.build-arch` 标记 + 脚本强校验 |
| 2 | Windows 侧编译必须 `--user 0:0` | Docker Desktop 9p 挂载下普通用户 `chmod` 被拒，CMake `configure_file` 必失败 |
| 3 | 部署用 `--copy-install`，开发用 `--symlink-install` | symlink 时"回滚 install"回不回滚代码/配置 |
| 4 | 脚本里 source ROS 环境时不要 `set -u` | ROS `setup.bash` 引用未定义变量，会静默退出 |
| 5 | `docker exec` 不继承入口脚本的 PATH | 用 `runtime_exec_ros()` / 显式 source |
| 6 | 树莓派 GitHub 链路不稳定 | `deploy.sh --retries` 重试；`--bundle` 走局域网；`--no-pull` 兜底 |
| 7 | 树莓派 `docker build` 直连 Docker Hub 约 0.3MB/s | 用国内镜像源或 `scripts/image-transfer.sh` 离线分发 |
| 8 | `logs/` 可能被 Docker 建为 root 属主 | `ensure_log_dir()` 回退 `~/.robot-logs`，或 `sudo chown` |
| 9 | RViz2 需要 X 显示 | 容器内 Xvfb + noVNC（`docker-compose.viz.yml`），Windows 浏览器访问 |
| 10 | RViz Fixed Frame 为 `map` 时必须有人发 `map→odom→Link_Base` | 否则整屏空白（`viz_only.launch.py` 默认补静态 TF） |

---

## 五、当前架构要点

- **镜像分层**：`base`（ROS 运行时）→ `dev`（编译工具）→ `runtime`（瘦身，树莓派）→
  `robot`（真机栈：RViz2/MoveIt2/Nav2/Qt5）→ `robot-gui`（Xvfb+noVNC 可视化）。
- **Gazebo 三包按需构建**：`ylr1d_plant` / `ylr1d_bringup` / `ylr1d_test`
  默认由 `--packages-skip` 排除（真机栈）；仿真用 `--with-gazebo` + `robot-ros2:humble-sim` 镜像。
- **SDK 架构选择**：`robot_package` / `robot_driver` 的 CMake 按 `CMAKE_SYSTEM_PROCESSOR`
  选 `External_lib/RobotConSys_SDK/lib/{linux_x64|linux_aarch64}`，避免树莓派链接到 x64 库。
- **可视化**：`bringup/viz_only.launch.py`（rsp + jsp_gui + rviz2 + 可选假 TF），
  不依赖 SDK / Gazebo，专用于"看模型与 TF"。

---

## 六、轮次日志

### R1 · 2026-12-03 · 阶段一/二：环境与开发环境

- **目标**：检查 Windows/WSL2/Docker，搭 Docker 化 ROS 2 开发环境。
- **动作**：新建 `xzl/` 仓库；写多阶段 Dockerfile、dev/runtime 两套 compose、Dev Containers；
  建 3 个演示包（robot_interfaces / robot_bringup / robot_demo）；写 8 个运维脚本。
- **结果**：amd64 镜像构建成功；colcon 3 包通过；话题 2Hz、服务、自检全部通过；
  热修改（改 `.py` 仅 restart）验证通过；`colcon test` 15 项通过。
- **问题**：①9p 挂载禁止 `chmod` → Windows 侧构建改 root；②健康检查 `set -u` source ROS 失败；
  ③`docker exec` 不继承 PATH；④只切 `--install-base` 导致产物空壳；⑤symlink 安装让回滚失效。
- **遗留**：树莓派不在线。

### R2 · 2026-12-04 · 阶段三/四：真实远端 + 树莓派真机部署

- **目标**：删除模拟远端，接真实 GitHub 仓库，在树莓派上部署并测试。
- **动作**：远端替换为 `https://github.com/wook-WYL/XZL.git`；树莓派（Debian 13 aarch64）
  装好 Docker；因拉取慢改用 `image-transfer.sh` 离线分发 arm64 镜像；本地编译 + 启动 + 自检；
  `deploy.sh` 成功路径与失败回滚双验证。
- **结果**：树莓派本地 `colcon build` 3 包 11s 通过；`/robot/status` 2.00Hz；自检退出码 0；
  部署（拉取→staging 编译→切换→重启→自检）成功；故意注入 4Hz 失败版本后**自动回滚**成功。
- **问题**：①`logs/` 被 Docker 建为 root；②`common.sh` 少一个换行导致语法错误被推到远端；
  ③GitHub 从树莓派间歇超时；④`docker stats` 返回 `0B/0B`。
- **修复**：`ensure_log_dir()`、`scripts/lint.sh`、`--retries`/`--bundle`、资源显示降级。
- **遗留**：串口/相机直通、VS Code Dev Containers 编辑器集成未验证。

### R3 · 2026-12-05 · 接入真机包 YLR1D_ROS2 + RViz2 显示 + 路径审计

- **目标**：编译真实包并删除演示包；解决 RViz2 显示；排查路径依赖；同步到树莓派（先本机后树莓派）。
- **动作**：
  1. 删除 `robot_bringup/robot_demo/robot_interfaces`（避免与厂商 `robot_interfaces` 同名冲突）；
  2. 新增镜像阶段 `robot`（RViz2/MoveIt2/Nav2/ros2_control/Qt5/cv_bridge）与 `robot-gui`
     （Xvfb + x11vnc + noVNC），支持阿里云镜像源构建；
  3. 新增 `bringup/viz_only.launch.py`（纯可视化，补 `map→odom→Link_Base` 静态 TF）；
  4. 修复 SDK 架构选择：`robot_package` / `robot_driver` 按 CPU 架构选 `External_lib` 对应目录；
  5. 清理：移除 ThirdParty 嵌套 `.git`（厂商快照）、删除 `External_lib/.../example/build`
     陈旧 CMake 缓存（内含 `/mnt/ros_ws` 绝对路径）；`colcon_build.sh` 改为路径无关；
  6. 取消忽略 `External_lib`（树莓派需要 aarch64 SDK）；给 Gazebo 三包加 `COLCON_IGNORE`。
- **结果**：
  - **本机 amd64**：`robot` 镜像 4.11GB、`robot-gui` 4.2GB 构建成功；
    工作空间 **15 个包全部编译通过**（`Summary: 15 packages finished [21min 54s]`）；
  - **RViz2 显示**：容器内 Xvfb + noVNC 方案验证成功，机器人模型、TF、三个业务面板
    （Nav/Moveit/DecisionStatusPanel）全部正常渲染，截图存于 `docs/assets/rviz_viz.png`；
  - **路径审计**：确认并修复 5 类问题（SDK 架构、find_library、hmi 依赖、构建脚本硬编码、
    陈旧 CMake 缓存），详见 `docs/10_路径与依赖审计.md`；
  - **同步**：GitHub 推送成功（`1f84a88`，68MB SDK 库仅体积告警）；
    树莓派经 `git bundle`（63.6MB）快进合并到同一提交，并成功拉取 arm64 基础镜像。
- **问题**：
  1. Docker Desktop 32 CPU/8GB 下 colcon 默认并发导致 OOM、引擎返回 500 → 限制并发（3×2）；
  2. `-DTARGET_PLATFORM` 误放到 `--cmake-args` 之外 → 参数成组传入；
  3. `robot_package` 的 `find_library` 仍指 `SDK_ROOT/lib` → 改 `SDK_LIB_DIR`；
  4. `ylr1d_hmi` 漏声明 `ylr1d_decision` → 并发顺序错、配置失败 → 补依赖；
  5. 旧演示包残留 CMake 缓存与新同名包冲突 → `--clean`；
  6. 树莓派 `apt` 源域名是 `ports.ubuntu.com`，镜像替换只覆盖了 `archive.ubuntu.com`
     （已补规则，但 `dev` 阶段在 `robot` 阶段之前，仍走默认源，属已知取舍）；
  7. `viz_only.launch.py` 初版让 GUI/非 GUI 两个 joint_state_publisher 同时启动 →
     用 `UnlessCondition` 修正。
- **结果（树莓派 arm64，真机实测）**：
  - `robot` 镜像**原生构建成功**（3.89GB，约 25 分钟，阿里云源；基础镜像单独 `docker pull` 后可用）；
  - 工作空间**本地编译 15 个包全部通过**（约 45 分钟，`--parallel-workers 2` + `-j2`）；
  - 二进制与 SDK 库均为 **AArch64**，链接到 `External_lib/linux_aarch64`（架构修复生效）；
  - `scripts/start.sh` 启动运行容器 → **healthy**，`real_robot_decision.launch.py` 拉起
    move_group、nav2、驱动、传感器等节点；
  - `scripts/smoke-test.sh` 走"真机栈通用自检"分支：12 个关键包齐全 + viz launch 可解析 → **退出码 0**。
- **树莓派侧暴露并修复的问题**：
  1. 旧运行容器占用名称 → `start.sh --force`（按设计需显式确认）；
  2. 健康检查看不到节点（launch 内注入 `ROS_LOCALHOST_ONLY=1`，检查进程在另一 DDS 组）→
     healthcheck 同时按两种分组统计取最大值；
  3. `ROBOT_EXPECT_NODES` 默认 2 与真机栈不符 → 默认改 0（只校验 ROS 可用）；
  4. `symlink-install` 使 `/proc/self/exe` 解析到 `build/`，SDK `dlopen` 失败 →
     新增 `ROBOT_SDK_LIB_DIR` 环境变量覆盖（`robot_driver.cpp`），并在 compose 中设置；
  5. `build.sh` 新增 `--copy-install`（真机栈部署推荐复制式安装）。
- **未验证（受硬件限制）**：
  - RobotConSys 控制器 `172.22.224.1:8109` 不在当前网络，节点会持续重连，
    因此决策/MoveIt/Nav2 的**端到端动作**无法验证；TF 中 `map` 与 `Link_Base` 不连通属预期；
  - Pi 上未跑 GUI（无桌面），RViz 验证在 Windows 容器内完成。

- **补充（同日收尾）**：
  - 本机复制式全量重编完成：`734s`，15 包；`--copy-install` 原本无效（CMakeCache 里
    `AMENT_CMAKE_SYMLINK_INSTALL` 仍为 ON），已在 `build_in_container.sh` 显式传
    `-DAMENT_CMAKE_SYMLINK_INSTALL=OFF`，并单包验证：安装件由符号链接变为**普通文件**；
  - 复制式安装下 `ros2 run robot_driver robot_driver` 日志只剩
    `RobotConSys connect failed (172.22.224.1:8109)`，**不再出现 `openLib failed`**，
    说明 SDK 库加载链路正常，剩余失败纯粹是控制器不在线。
  - 因此两种模式都可用：开发用 symlink（改代码即生效）+ 部署用 copy（可回滚、SDK 直连）；
    切换模式时若 build/ 是另一模式配置的，需删除对应包的 build/install 后再编。

### R4 · 2026-12-05 · 开发手册 + 仿真镜像 + 文档时效性整理

- **目标**：输出详细《开发手册》；说明容器内 RViz 显示原理与 Gazebo 仿真开发；说明树莓派联动；更新旧文档并注释过时内容。
- **动作**：
  1. 新增 `docs/开发手册.md`（9 章：环境/镜像体系/launch 详解/日常开发/RViz 原理/仿真/树莓派/FAQ/速查卡）；
  2. 新增 `docker/Dockerfile.sim`（基于 `robot-gui` 追加 Gazebo Classic 11 + gazebo_ros/ros2_control），
     避免主 Dockerfile 缓存失效时重扫 base/dev/robot 层；
  3. 新增 `docker/docker-compose.sim.yml`（Gazebo + RViz 同时可见，`shm_size: 1gb`）；
  4. `build.sh` 新增 `--with-gazebo`；`build_in_container.sh` 支持 `COLCON_SKIP`；
     移除三个 Gazebo 包的 `COLCON_IGNORE`，改由构建参数控制；
  5. 旧文档（00~08）加"文档时效性 2026-12-05"横幅，并用 HTML 注释包裹过时段落
     （02 的 3 包表、05 的演示开发流程、07 的 robot_demo 自检说明、04 的演示验证命令）。
- **问题**：`gazebo11`/`libgazebo11-dev` 是 OSRF 源命名，Ubuntu jammy 是 `gazebo`/`libgazebo-dev`；
  BuildKit 缓存被清理后主 Dockerfile 的 sim 阶段会重扫前序层 → 改为独立 `Dockerfile.sim`。
- **结果（仿真）**：
  - `robot-ros2:humble-sim` 构建成功 **4.91 GB**；`gzserver --version` → 11.10.2；
  - `ylr1d_plant` 编译 4min17s、`ylr1d_bringup` 2min2s（必须先编 plant）；
  - 无界面启动 `gazebo_position.launch.py`：gzserver 起、**`Successfully spawned entity [ylr1d]`**；
  - `gazebo_ros2_control` 控制器**未通**：`Couldn't parse parameter override rule: '--param robot_description:=<xml'`
    （rcl 参数解析不处理含空格的大 XML；需改 `--params-file`，本轮未做）；
  - 内置模型路径已补 `/usr/share/gazebo-11/models`（需重建镜像验证）。
- **遗留**：
  - Gazebo 的 ros2_control 闭环待修（改 `--params-file` 传 robot_description）；
  - `ylr1d_test` 包因 vendor `.gitignore` 排除数据文件，编译失败（仿真闭环不依赖）；
  - 真机端到端动作仍受控制器离线限制。
