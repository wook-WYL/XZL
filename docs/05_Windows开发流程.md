# Windows 开发流程

> 本文只讲 Windows 侧怎么用。命令都在 **WSL2 Ubuntu 22.04** 或 **Dev Containers 终端**中执行。

---

> [!warning] 文档时效性（2026-12-05）
> 本文写于「演示包」时期（`robot_interfaces` / `robot_bringup` / `robot_demo`）。
> 这三个包已在接入真机包 `YLR1D_ROS2` 时删除，文中相关命令与接口**已失效**；
> 过时段落已用 HTML 注释包裹（渲染时隐藏）。
> 最新开发流程见 **[开发手册](开发手册.md)**。
## 一、一次性准备

| 组件 | 要求 | 检查命令 |
|---|---|---|
| Windows | 11（本项目实测 10.0.26200） | `winver` |
| WSL2 | 已启用，已安装 Ubuntu 22.04 | `wsl -l -v` |
| Docker Desktop | WSL2 backend，可正常 `docker run` | `docker info` |
| VS Code（或 Cursor） | 安装 **Dev Containers** 扩展 | 扩展面板搜索 `Dev Containers` |
| Git | 任意较新版本 | `git --version` |

首次配置 Docker 的 WSL 集成（重要）：

```
Docker Desktop → Settings → Resources → WSL Integration
  ☑ Enable integration with my default WSL distro
  ☑ Ubuntu-22.04
→ Apply & Restart
```

验证：

```bash
wsl -d Ubuntu-22.04 -- docker version --format '{{.Server.Version}}'
```

> 若暂未开启集成，`scripts/lib/common.sh` 会自动回退到 Docker Desktop 的
> cli-tools 与共享 socket；但建议按标准方式开启，避免升级后失效（详见环境检查报告）。

---

## 二、仓库与工作目录

```bash
wsl -d Ubuntu-22.04
cd /mnt/d/ZILIAO/毕业设计/xzl
bash scripts/env-check.sh     # 首次必做：确认 docker/git/磁盘正常
bash scripts/build-image.sh   # 首次构建镜像（约 3~8 分钟，取决于网络）
```

建议在 VS Code/Cursor 中**打开仓库根目录**（`D:\ZILIAO\毕业设计\xzl`），
这样 `.devcontainer/` 会被自动识别。

---

## 三、两种进入开发环境的方式

### 方式 A：Dev Containers（推荐，编辑器与终端都在容器内）

1. 命令面板：`Dev Containers: Reopen in Container`
2. 首次会构建 `dev` 镜像并启动容器（容器内工作目录 `/workspace`）
3. 打开终端，执行：

```bash
bash scripts/build.sh          # 编译
bash scripts/smoke-test.sh --start   # 启动并自检
ros2 topic list
```

容器内已自动 `source` ROS 环境与 `install/setup.bash`（由入口脚本与 `~/.bashrc` 保证）。

### 方式 B：WSL 终端 + 临时容器（不依赖编辑器集成）

```bash
cd /mnt/d/ZILIAO/毕业设计/xzl
bash scripts/build.sh          # 在临时 builder 容器内编译
bash scripts/start.sh --smoke  # 启动运行容器 + 自检
bash scripts/logs.sh           # 看日志
```

两种方式共用同一份源码与同一份 `ros2_ws/install`，可混用。

---

<!-- 已过时（R3 起演示包已删除，以下流程以 robot_demo 为例）：
## 四、日常开发循环

```
改代码（Windows 侧编辑器，实时写入 D:\...\ros2_ws\src）
   │
   ├─ Python 包（robot_demo）：
   │     symlink-install → 改完直接 `docker restart robot-ros2-runtime`
   │     或在 dev 容器里 `ros2 run robot_demo status_node` 验证
   │
   ├─ C++/接口包（robot_interfaces、robot_bringup）：
   │     必须 `scripts/build.sh`（或 dev 容器内 `colcon build`）
   │
   └─ 验证：
         `ros2 topic echo /robot/status`
         `ros2 service call /robot/set_mode ...`
         `scripts/smoke-test.sh`（退出码即结论）
```

> 热修改已实测：修改 `status_listener.py` 的日志文案后，仅 `docker restart`
> 即生效，无需 `colcon build`（原理：`symlink-install` 让 install 内的 `.py` 指向源码）。

### 单元测试

```bash
# dev 容器内
cd /workspace/ros2_ws
colcon test --packages-select robot_demo
colcon test-result --verbose
```

实测：15 项用例通过。

### 调试

```bash
# 1) 看节点图
ros2 node list && ros2 topic list

# 2) 看频率
ros2 topic hz /robot/status

# 3) 调服务（模式切换）
ros2 service call /robot/set_mode robot_interfaces/srv/SetWorkMode \
  "{mode: 1, reason: '手动验证'}"

# 4) gdb（C++ 节点，dev 镜像已装）
gdb --args /workspace/ros2_ws/install/robot_interfaces/lib/robot_interfaces/<可执行文件>
```

---

已过时内容结束 -->
## 五、Windows 侧常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `docker: command not found` 或 `The command 'docker' could not be found in this WSL 2 distro` | Docker Desktop 未启用该发行版 WSL 集成 | 按第一节开启集成；脚本已有 cli-tools 兜底 |
| `chmod: Operation not permitted` / CMake `configure_file: Operation not permitted` | 9p 挂载限制，普通用户不能改权限 | **不要手工 `colcon build`**，统一用 `scripts/build.sh`（内部以 root 构建）；详见 [03_跨平台构建指南.md](03_跨平台构建指南.md) |
| 脚本报 `bad interpreter: /usr/bin/env bash^M` | 文件被 CRLF 化 | 仓库已配 `.gitattributes` 强制 LF；本地若被改坏执行 `git checkout -- <file>` |
| 容器启动后 `ros2 node list` 为空 | 域 ID 不一致 / 节点未起 | 确认 `docker/.env` 的 `ROS_DOMAIN_ID` 一致；`scripts/logs.sh` 看 launch 输出 |
| 健康检查一直 `starting/unhealthy` | 期望节点数配错，或节点崩溃 | `docker inspect --format '{{json .State.Health}}' robot-ros2-runtime` 查看判定输出 |
| 编译极慢 | 9p 挂载下小文件 I/O 慢 | 属正常现象（本项目约 50 s）；不要把 `build/` 放到 Windows 盘之外再手动同步 |
| 端口/网络异常 | 运行容器用 host 网络 | 树莓派侧设计如此；Windows 本地验证用 dev 容器 |

---

## 六、提交前检查清单

```bash
bash scripts/status.sh        # 应无告警（除"未运行"外）
bash scripts/build.sh --clean --yes
bash scripts/smoke-test.sh --start
colcon test --packages-select robot_demo   # 在 dev 容器内
git status                    # 确认 build/install/log 未被加入
```

注意事项：

- **不要**把 `ros2_ws/install`、`build`、`log` 提交到 Git（已在 `.gitignore`）；
- **不要**把树莓派上编译的 `install` 拷回 Windows（架构不同，脚本会拒绝启动）；
- 修改 `.env` 属于本机配置，不入库；需要共享的默认值改 `.env.example`。

---

<!-- 已过时（演示包已删除）：
## 七、与演示/答辩相关的建议

- 演示"热修改"：改 `status_listener.py` 的日志 → `docker restart` → 日志立刻变化；
- 演示"安全部署"：在树莓派侧把 `publish_rate` 改成 4.0 提交 → `deploy.sh` 自检失败 →
  自动回滚 → `smoke-test.sh` 仍显示 2.00 Hz（这一条已实测，见进度文档）；
- 演示"跨架构限制"：故意把另一架构的 `install` 拷入 → `scripts/start.sh` 直接拒绝。
已过时内容结束 -->
