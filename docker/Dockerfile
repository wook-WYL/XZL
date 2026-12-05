# =============================================================================
# ROS 2 Humble 跨平台（AMD64 / ARM64）开发与运行镜像
# 说明：本文件刻意不写 "# syntax=docker/dockerfile:1.7"，
#       因为该指令会在构建前额外拉取 dockerfile 前端镜像；
#       在国内网络/离线环境下容易失败，而本文件未使用 1.7 的新语法。
# -----------------------------------------------------------------------------
# 设计要点：
#   1. 基础镜像使用 ROS 官方镜像 ros:<distro>-<tag>，官方同时提供 amd64 与 arm64，
#      因此本文件不需要任何架构分支；两个平台各自在本地构建（禁止交叉复用产物）。
#   2. 分三个阶段：
#        base    —— 公共运行时基础（ROS 环境、入口脚本、非 root 用户）
#        dev     —— 开发镜像（编译工具链、colcon、调试工具、sudo）
#        runtime —— 运行镜像（瘦身，仅保留运行期依赖；树莓派部署用）
#   3. 源代码不 COPY 进镜像，而是通过 Volume 挂载到 /workspace，
#      修改代码后只需在容器内重新 colcon build，不需要重建镜像。
#   4. 镜像本身不含任何 build/install/log，天然避免跨架构复用构建产物。
#
# 构建示例（在仓库根目录执行）：
#   docker build -f docker/Dockerfile --target dev     -t robot-ros2:humble-dev .
#   docker build -f docker/Dockerfile --target runtime -t robot-ros2:humble-runtime .
#   # 需要 RViz2 等图形工具时（仅开发端，树莓派不要用）：
#   docker build -f docker/Dockerfile --target dev --build-arg ROS_IMAGE_TAG=desktop \
#       -t robot-ros2:humble-dev .
# =============================================================================

# 允许通过 build-arg 切换 ROS 发行版与官方镜像变体（ros-base / desktop / perception…）
ARG ROS_DISTRO=humble
ARG ROS_IMAGE_TAG=ros-base

# -----------------------------------------------------------------------------
# 阶段一：base —— 两个平台共用的运行时基础
# -----------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-${ROS_IMAGE_TAG} AS base

# 基础镜像默认是 root；后续阶段会切换到非 root 用户
USER root

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000

# 中文环境 + 时区 + 常用基础工具
# 说明：不安装图形界面相关包；树莓派侧无桌面运行
ENV LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    TZ=Asia/Shanghai

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        tini \
        ca-certificates \
        curl \
        tzdata \
        procps \
        iproute2 \
        iputils-ping \
    && ln -snf /usr/share/zoneinfo/${TZ} /etc/localtime \
    && echo "${TZ}" > /etc/timezone \
    && rm -rf /var/lib/apt/lists/*

# 创建固定 UID/GID 的非 root 用户：
#   - 与 Linux 宿主常见 uid=1000 对齐，Volume 挂载后本地文件权限不会变成 root
#   - 加入串口/摄像头/GPIO 等设备组，供后续硬件驱动访问 /dev/ttyUSB*、/dev/video*
#     （组不存在时自动跳过，不影响 amd64 开发机）
RUN set -eux; \
    if ! getent group "${USER_GID}" >/dev/null 2>&1; then \
        groupadd --gid "${USER_GID}" "${USERNAME}"; \
    fi; \
    if ! getent passwd "${USERNAME}" >/dev/null 2>&1; then \
        useradd --uid "${USER_UID}" --gid "${USER_GID}" --create-home \
                --shell /bin/bash "${USERNAME}"; \
    fi; \
    for g in dialout video plugdev i2c gpio spi render audio; do \
        if getent group "${g}" >/dev/null 2>&1; then \
            usermod -aG "${g}" "${USERNAME}"; \
        fi; \
    done

# 容器入口：source ROS 环境与工作空间 overlay，然后执行传入命令
COPY docker/ros_entrypoint.sh /usr/local/bin/ros_entrypoint.sh
COPY docker/healthcheck.sh /usr/local/bin/healthcheck.sh
RUN chmod 0755 /usr/local/bin/ros_entrypoint.sh /usr/local/bin/healthcheck.sh

# ROS 2 运行期公共环境变量：
#   ROS_DOMAIN_ID        —— 同一网络内不同域互不干扰，避免与实验室其他 ROS 2 机器串台
#   RMW_IMPLEMENTATION   —— 显式指定默认 DDS 实现，便于后续替换为 CycloneDDS 对比
#   ROS_LOCALHOST_ONLY   —— 0：预留跨主机通信能力；单机调试时可置 1 彻底隔离
#   ROS2_WS              —— 工作空间挂载点，供入口脚本查找 install/setup.bash
ENV ROS_DOMAIN_ID=30 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ROS_LOCALHOST_ONLY=0 \
    ROS2_WS=/workspace/ros2_ws \
    COLCON_HOME=/home/${USERNAME}/.colcon

# 工作空间目录（Volume 挂载点，镜像内先建好并交给非 root 用户）
RUN mkdir -p "${ROS2_WS}" /var/log/robot "${COLCON_HOME}" \
    && chown -R "${USERNAME}:${USER_GID}" "${ROS2_WS}" /var/log/robot "${COLCON_HOME}"

WORKDIR /workspace

ENTRYPOINT ["/usr/local/bin/ros_entrypoint.sh"]
CMD ["bash"]

# -----------------------------------------------------------------------------
# 阶段二：dev —— 开发镜像（Windows/amd64 与树莓派 arm64 通用）
# -----------------------------------------------------------------------------
FROM base AS dev

ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=ros

# 开发工具链：构建、调试、静态检查、版本控制与常用诊断工具
#   - build-essential/cmake：编译 C++ 节点
#   - python3-colcon-common-extensions：colcon build/test（ROS 2 标准构建工具）
#   - python3-rosdep / python3-vcstool：依赖解析与多仓库管理
#   - gdb/clang-format/shellcheck：调试与代码规范
#   - ssh/rsync：树莓派侧远程运维
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        pkg-config \
        gdb \
        git \
        openssh-client \
        rsync \
        sudo \
        vim \
        less \
        tmux \
        htop \
        jq \
        bash-completion \
        shellcheck \
        clang-format \
        python3-pip \
        python3-setuptools \
        python3-venv \
        python3-argcomplete \
        python3-pytest \
        python3-flake8 \
        python3-colcon-common-extensions \
        python3-rosdep \
        python3-vcstool \
        usbutils \
        udev \
    && rm -rf /var/lib/apt/lists/*

# 开发用户免密 sudo（仅容器内生效，不对外暴露）
RUN echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}" \
    && chmod 0440 "/etc/sudoers.d/${USERNAME}"

# 交互式 shell 自动加载环境：ROS 基础环境 + 已编译的工作空间 overlay
# 注意：overlay 不存在时静默跳过，避免新容器里出现 source 报错
RUN printf '%s\n' \
    '# ---- ROS 2 环境自动加载（由镜像写入）----' \
    'source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"' \
    'if [ -f "${ROS2_WS:-/workspace/ros2_ws}/install/setup.bash" ]; then' \
    '  source "${ROS2_WS:-/workspace/ros2_ws}/install/setup.bash"' \
    'fi' \
    'export PATH="${PATH}"' \
    >> "/home/${USERNAME}/.bashrc" \
    && chown "${USERNAME}:${USERNAME}" "/home/${USERNAME}/.bashrc"

# colcon 配置目录：只创建目录，**不写 defaults.yaml**。
# 教训：曾在此写入 `build.symlink-install: true` 作为开发默认值，
#       结果部署构建显式关闭 symlink-install 也无效（defaults 优先级高于命令行缺省值），
#       导致 install/ 内仍是符号链接，回滚只能回滚"编译产物"而回不回滚代码与配置。
#       现在统一由脚本显式传参（开发用 symlink，部署用 copy），不走隐式默认。
RUN mkdir -p "${COLCON_HOME}" \
    && chown -R "${USERNAME}:${USERNAME}" "${COLCON_HOME}"

ARG USER_UID=1000
ARG USER_GID=1000
RUN groupmod -g "${USER_GID}" "${USERNAME}" 2>/dev/null || true \
    && usermod -u "${USER_UID}" -g "${USER_GID}" "${USERNAME}" 2>/dev/null || true \
    && chown -R "${USERNAME}:${USER_GID}" "/home/${USERNAME}" 2>/dev/null || true

USER ${USERNAME}

# 健康检查脚本在运行期使用；此处仅声明，具体参数由 compose 控制
HEALTHCHECK --interval=15s --timeout=10s --start-period=20s --retries=3 \
    CMD ["/usr/local/bin/healthcheck.sh"]

CMD ["bash"]

# -----------------------------------------------------------------------------
# 阶段三：runtime —— 运行镜像（树莓派部署用，不含编译器）
# -----------------------------------------------------------------------------
FROM base AS runtime

ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=ros

# 运行期最小依赖：无需 gcc/cmake/colcon；ROS 2 运行库由 ros-base 提供。
# rsync 在 deploy.sh 的产物备份/回滚中可能用到，体积很小。
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        rsync \
        vim-tiny \
        less \
    && rm -rf /var/lib/apt/lists/*

USER ${USERNAME}

HEALTHCHECK --interval=15s --timeout=10s --start-period=30s --retries=3 \
    CMD ["/usr/local/bin/healthcheck.sh"]

CMD ["bash"]

# -----------------------------------------------------------------------------
# 阶段四：robot —— 真机控制系统（YLR1D_ROS2）编译/运行镜像
# -----------------------------------------------------------------------------
# 需求来源：YLR1D_ROS2 各 package.xml 的依赖并集（rviz2 / moveit / nav2 /
#           ros2_control / Qt5 / cv_bridge / xacro ...）。
# 不包含 Gazebo：按 YLR1D_ROS2/README 约定，真机栈不构建 ylr1d_plant /
# ylr1d_bringup / ylr1d_test（那三个依赖 Gazebo 仿真层）。
#
# 国内网络建议用镜像源构建（实测：阿里云 4.6MB/s vs 官方 0.7MB/s）：
#   docker build -f docker/Dockerfile --target robot \
#     --build-arg APT_MIRROR=mirrors.aliyun.com \
#     --build-arg ROS_MIRROR=mirrors.aliyun.com -t robot-ros2:humble-robot .
# -----------------------------------------------------------------------------
FROM dev AS robot

ARG DEBIAN_FRONTEND=noninteractive
ARG APT_MIRROR=""
ARG ROS_MIRROR=""
ARG USERNAME=ros

USER root

# 可选镜像源：仅在显式传入时替换，默认保持官方源（保证可复现与安全）
RUN set -eux; \
    if [ -n "${APT_MIRROR}" ]; then \
        for f in /etc/apt/sources.list /etc/apt/sources.list.d/*.list /etc/apt/sources.list.d/*.sources; do \
            [ -f "$f" ] || continue; \
            sed -i "s|http://archive.ubuntu.com/ubuntu|http://${APT_MIRROR}/ubuntu|g; \
                    s|http://security.ubuntu.com/ubuntu|http://${APT_MIRROR}/ubuntu|g; \
                    s|http://ports.ubuntu.com/ubuntu-ports|http://${APT_MIRROR}/ubuntu-ports|g; \
                    s|http://ports.ubuntu.com|http://${APT_MIRROR}/ubuntu-ports|g" "$f"; \
        done; \
    fi; \
    if [ -n "${ROS_MIRROR}" ]; then \
        for f in /etc/apt/sources.list.d/*.list /etc/apt/sources.list.d/*.sources; do \
            [ -f "$f" ] || continue; \
            sed -i "s|packages.ros.org|${ROS_MIRROR}|g" "$f"; \
        done; \
    fi

# 真机栈依赖（对应 YLR1D_ROS2 package.xml 并集）
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-humble-rviz2 \
        ros-humble-rviz-common \
        ros-humble-robot-state-publisher \
        ros-humble-joint-state-publisher \
        ros-humble-joint-state-publisher-gui \
        ros-humble-xacro \
        ros-humble-tf2-geometry-msgs \
        ros-humble-message-filters \
        ros-humble-cv-bridge \
        ros-humble-image-transport \
        ros-humble-moveit \
        ros-humble-moveit-configs-utils \
        ros-humble-moveit-msgs \
        ros-humble-moveit-ros-move-group \
        ros-humble-moveit-ros-planning-interface \
        ros-humble-moveit-kinematics \
        ros-humble-kinematics-interface-kdl \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        ros-humble-behaviortree-cpp-v3 \
        ros-humble-ros2-control \
        ros-humble-ros2-controllers \
        ros-humble-controller-manager \
        ros-humble-joint-state-broadcaster \
        ros-humble-forward-command-controller \
        ros-humble-ament-index-cpp \
        ros-humble-rclcpp-components \
        ros-humble-pluginlib \
        ros-humble-class-loader \
        qtbase5-dev \
        libopencv-dev \
        libcurl4-openssl-dev \
        mesa-utils \
        libgl1-mesa-dri \
        libglu1-mesa \
    && rm -rf /var/lib/apt/lists/*

USER ${USERNAME}

HEALTHCHECK --interval=20s --timeout=10s --start-period=30s --retries=3 \
    CMD ["/usr/local/bin/healthcheck.sh"]

CMD ["bash"]

# -----------------------------------------------------------------------------
# 阶段五：robot-gui —— 带虚拟显示 + 浏览器 VNC 的可视化镜像（RViz2 / HMI）
# -----------------------------------------------------------------------------
# 背景：RViz2 / Qt5 HMI 需要 X 显示。Windows 上容器无法直接用 WSLg，
#       因此在容器内跑 Xvfb + x11vnc + noVNC，Windows 浏览器打开
#       http://localhost:6080/vnc.html 即可看到 RViz2 画面。
#       树莓派无桌面，不构建本阶段。
FROM robot AS robot-gui

ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=ros

USER root

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        xvfb \
        x11vnc \
        fluxbox \
        novnc \
        websockify \
        x11-utils \
        x11-apps \
        imagemagick \
        fonts-wqy-zenhei \
        fonts-dejavu-core \
    && rm -rf /var/lib/apt/lists/*

COPY docker/viz_entrypoint.sh /usr/local/bin/viz_entrypoint.sh
RUN chmod 0755 /usr/local/bin/viz_entrypoint.sh

ENV DISPLAY=:1 \
    LIBGL_ALWAYS_SOFTWARE=1 \
    QT_X11_NO_MITSHM=1

EXPOSE 6080

ENTRYPOINT ["/usr/local/bin/viz_entrypoint.sh"]
CMD ["bash"]

USER ${USERNAME}
