import os
import re as _re
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.event_handlers import OnShutdown
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

# 公共 xacro → URDF 导入逻辑（随 ylr1d_description 安装）
sys.path.insert(0, os.path.join(get_package_share_directory("ylr1d_description"), "launch", "python_utils"))
from xacro_utils import process_xacro_to_urdf


def generate_launch_description():
    package_name = "ylr1d_plant"
    robot_name = "ylr1d"

    env = os.environ.copy()
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env["GAZEBO_MODEL_DATABASE_URI"] = ""
    # A5（P1-1）：gzserver/spawn_entity/rviz2 显式传 env= 字典（launch 库语义：env= 给定
    # 即纯字典，不合并 SetEnvironmentVariable 的 context.environment），故直接写进字典，
    # 保证单独启动本 launch 时 gzserver 与 plant_container/spawner 同处 loopback DDS 组。
    env["ROS_LOCALHOST_ONLY"] = "1"

    # Gazebo Classic needs /opt/ros/humble/lib in LD_LIBRARY_PATH to find
    # gazebo_ros plugin libraries (libgazebo_ros2_control.so, etc.)
    lib_paths = [p for p in ["/opt/ros/humble/lib"] if os.path.isdir(p)]
    existing_ld = env.get("LD_LIBRARY_PATH", "")
    if lib_paths:
        env["LD_LIBRARY_PATH"] = ":".join(lib_paths) + ":" + existing_ld if existing_ld else ":".join(lib_paths)

    pkg_share = get_package_share_directory(package_name)
    pkg_desc = get_package_share_directory("ylr1d_description")

    model_path = os.path.join(pkg_desc, "meshes")
    # Gazebo rewrites package://ylr1d_description URIs into model://ylr1d_description.
    # For that URI to resolve, GAZEBO_MODEL_PATH must contain a directory whose
    # child is ylr1d_description (here: the share dir holding the package).
    share_path = os.path.dirname(pkg_desc)
    env["GAZEBO_MODEL_PATH"] = (model_path + ":" + share_path + ":"
                                + env.get("GAZEBO_MODEL_PATH", ""))
    declare_world = DeclareLaunchArgument(
        "world", default_value="empty.world",
        description="World file name under ylr1d_description/worlds/")
    world_arg = LaunchConfiguration("world")
    world_path = PathJoinSubstitution([pkg_desc, "worlds", world_arg])

    # rviz2 可选启动（P5）：默认 true 保持一键启动行为；置 false 可关掉 3D 视图，
    # 避免 WSL 下 rviz2 慢启动导致其插件/订阅在数据发出后才就绪、丢失早期日志与首帧。
    declare_rviz = DeclareLaunchArgument(
        "plant_rviz", default_value="true",
        description="Whether to launch plant own rviz2 (default true; set false to skip 3D view). "
                    "Named plant_rviz to avoid clashing with plan-layer rviz in include (launch include shares context).")
    rviz_arg = LaunchConfiguration("plant_rviz")

    # 阶段1：control_mode 二选一（两类控制器占用同一批 position 命令接口，
    # 不能同时 active）：forward=plant_sim 命令路径（默认，行为不变）；
    # trajectory=MoveIt FollowJointTrajectory 直连（电梯按压等规划执行）。
    declare_control_mode = DeclareLaunchArgument(
        "control_mode", default_value="forward",
        description="forward (ForwardCommandController, default) or "
                    "trajectory (JointTrajectoryController for MoveIt).")
    control_mode = LaunchConfiguration("control_mode")
    is_trajectory = IfCondition(PythonExpression(
        ["'", control_mode, "' == 'trajectory'"]))
    is_forward = IfCondition(PythonExpression(
        ["'", control_mode, "' != 'trajectory'"]))

    # ── Process xacro：模型资产来自 ylr1d_description，公共逻辑在
    #    ylr1d_description/launch/python_utils/xacro_utils.py ──
    # YLR1D_DISABLE_CAMERAS=1（bringup_plan_nav / bringup_plan_moveit 注入）：把相机类 sensor 的 update_rate 置 0，
    # 禁用 Gazebo 相机渲染（nav 测试不需要相机，软渲染 9 相机 + 3 点云占 ~12 核 CPU）。
    def _disable_cameras(content: str) -> str:
        def _repl(m):
            block = m.group(0)
            return _re.sub(r"<update_rate>\d+</update_rate>",
                           "<update_rate>0</update_rate>", block, count=1)
        # 注意：xacro 展开（lxml toxml）后属性按字母序序列化，sensor 标签实际形如
        # <sensor name="rgb_camera" type="camera">（name 在前）——旧正则是
        # <sensor type=... name=...>，**永远匹配不到 → 相机禁用从未生效**
        # （gzserver 一直软渲染 9 相机，2026-08-18 实测定位）。改为只按 name 属性匹配，
        # 兼容任意属性顺序。
        return _re.sub(r'<sensor [^>]*name="[^"]*camera[^"]*"[^>]*>.*?</sensor>',
                       _repl, content, flags=_re.S)
    _transforms = tuple([_disable_cameras]) if os.environ.get("YLR1D_DISABLE_CAMERAS") == "1" else ()
    robot_desc, urdf_tmp_path = process_xacro_to_urdf(
        os.path.join(pkg_desc, "urdf", "ylr1d.xacro"),
        os.path.join(pkg_desc, "config"),
        os.path.join(pkg_share, "config", "controllers.yaml"),
        transforms=_transforms,
    )

    # ── 物理层 composition 容器：rsp + plant_sim 共享进程 ──
    # robot_state_publisher 订阅感知层清洗后的 /perception/sensors/joint_states（棱柱关节
    # NaN → 0.0，避免 TF_NAN 刷屏；清洗在感知层 joint_state_receiver 完成）。
    # plant_sim：把控制层加速度 /plant/<组>/cmd 积分成位置 → *_controller/commands → Gazebo
    #   （初始化源 = /perception/sensors/joint_states 的 Gazebo 真实位置，断流即 E_STOP）。
    # component_container_mt 多线程 executor：仿真积分与 TF 发布并行，规避单线程阻塞。
    # B3（2026-08-14）：容器级 respawn 看门狗——plant_sim 崩溃后自动重启并重载
    # rsp + plant_sim（respawn_delay 2s 防崩溃风暴）。注：重启后 plant_sim 会以
    # 最新 /perception/sensors/joint_states 重新初始化（Gazebo 当前真实位置），
    # 控制层断流期间健康状态短暂 AWAITING_FEEDBACK 后自动恢复。
    plant_container = ComposableNodeContainer(
        name="plant_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        respawn=True,
        respawn_delay=2.0,
        composable_node_descriptions=[
            ComposableNode(
                package="robot_state_publisher",
                plugin="robot_state_publisher::RobotStatePublisher",
                name="robot_state_publisher",
                parameters=[{"robot_description": robot_desc}],
                remappings=[("joint_states", "/perception/sensors/joint_states")],
            ),
            ComposableNode(
                package="ylr1d_plant",
                plugin="ylr1d_plant::PlantSim",
                name="plant_sim",
            ),
        ],
        output="screen",
    )

    # Gazebo server — no --ros-args. gazebo_ros2_control reads
    # controllers.yaml via its <parameters> tag and robot_description
    # from robot_state_publisher (<robot_param_node> in the xacro).
    # 阶段0：插件内部以 --param robot_description:=<URDF> 注入描述，
    # URDF 注释中的 ": " 会让 rcl 的 YAML 解析失败，故描述字符串已在
    # xacro_utils.sanitize_robot_description 中净化（去注释/压空白）。
    # P2：启动前预清理残留 gzserver/gzclient（launch 退出后 gzserver 驻留会导致
    # 重复启动报 Entity already exists）。清理**内联进 gzserver 启动命令**：
    # 顶层 ExecuteProcess 是并发的，若 pkill 与 gzserver 分离会存在竞态（pkill
    # 可能晚于 gzserver 执行而误杀刚启动的进程）；内联到同一 bash 保证清理先于启动。
    # 用 pkill -x（精确匹配进程名 comm）而非 -f（匹配完整命令行）：-f 会匹配到本
    # bash 脚本自身命令行里 exec gzserver 的字面量 "gzserver"，把自己 SIGTERM 掉
    # （exit -15，gzserver 根本没启动）；bash 的 comm 是 "bash"，-x 不会自匹配。
    start_gazebo = ExecuteProcess(
        cmd=[
            "bash", "-c",
            "pkill -x gzserver || true; pkill -x gzclient || true; "
            "exec gzserver --verbose \"$1\" -s libgazebo_ros_init.so -s libgazebo_ros_factory.so",
            "gzserver_launcher",
            world_path,
        ],
        output="screen",
        env=env,
    )

    # Spawn robot into Gazebo (this activates gazebo_ros2_control plugin)。
    # 时序（A 档修复）：WSL 下 gzserver 加载 world 需数秒~数十秒，单次 spawn 常因
    # /spawn_entity 服务未就绪立即失败退出（机器人未生成 → gazebo_ros2_control /
    # controller_manager 不加载，下游全断）。改为 bash 重试循环：每轮等待服务
    # （-timeout 30s），失败 sleep 3 重试，最多 30 轮（约 4 分钟，覆盖慢启动）。
    # spawn 初始高度 0.3 m：抬高避免载入时与地面穿插。
    spawn_entity = ExecuteProcess(
        cmd=["bash", "-c",
             "ok=0; for i in $(seq 1 30); do "
             "if ros2 run gazebo_ros spawn_entity.py -entity \"$2\" -file \"$1\" "
             "-x 0 -y 0 -z 0.3 -timeout 10; then ok=1; break; fi; "
             "echo \"[spawn] gzserver not ready, retry $i\"; sleep 3; done; "
             "if [ $ok -ne 1 ]; then echo \"[spawn] FAILED after 30 retries; "
             "check GAZEBO_MODEL_PATH / gzserver log\"; exit 1; fi",
             "spawn_launcher", urdf_tmp_path, robot_name],
        output="screen",
        env=env,
    )

    # ── Spawn controllers (after Gazebo is ready) ─────────────
    # P1：spawner 自带"等待 controller manager 服务"语义（默认无限等待），
    # 但无限等待在启动失败时无告警；加 --controller-manager-timeout 90 覆盖
    # WSL 下 Gazebo 30-60s 的慢加载，超时即失败留错而非永久挂起。
    spawn_controllers = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster", "--controller-manager-timeout", "90"],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["chassis_steering_controller", "--controller-manager-timeout", "90"],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["chassis_wheels_controller", "--controller-manager-timeout", "90"],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["torso_controller", "--controller-manager-timeout", "90"],
                output="screen",
                condition=is_forward,
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["left_arm_controller", "--controller-manager-timeout", "90"],
                output="screen",
                condition=is_forward,
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["right_arm_controller", "--controller-manager-timeout", "90"],
                output="screen",
                condition=is_forward,
            ),
            # trajectory 模式：躯干/双臂轨迹控制器 + 夹指 forward 控制器
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["torso_trajectory_controller", "--controller-manager-timeout", "90"],
                output="screen",
                condition=is_trajectory,
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["left_arm_trajectory_controller", "--controller-manager-timeout", "90"],
                output="screen",
                condition=is_trajectory,
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["right_arm_trajectory_controller", "--controller-manager-timeout", "90"],
                output="screen",
                condition=is_trajectory,
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["left_gripper_controller", "--controller-manager-timeout", "90"],
                output="screen",
                condition=is_trajectory,
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["right_gripper_controller", "--controller-manager-timeout", "90"],
                output="screen",
                condition=is_trajectory,
            ),
        ],
    )

    # RViz (config from ylr1d_description)。P5：0s 启动（日志优先）+ plant_rviz:=false 可关。
    # 日志不可回放、节点可恢复：/rosout 是瞬时订阅，rviz 越早启动捕获越完整；
    # monitor 面板的节点状态是 2s 动态轮询（get_node_names），物理层未就绪时
    # gazebo_ros2_control / controller_manager 显示 missing 是暂时性的，就绪后
    # 自动恢复——故 rviz 与 gzserver 并发启动，实时展示 Gazebo 加载进度。
    rviz_path = os.path.join(pkg_desc, "rviz", "display.rviz")
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_path],
        env=env,
        condition=IfCondition(rviz_arg),
    )

    # ── Assemble ──────────────────────────────────────────────
    # A5：ROS_LOCALHOST_ONLY 统一注入。SetEnvironmentVariable 只对未显式传 env= 的子进程
    # 生效（容器 / spawner / Node 继承 context.environment）；gzserver / spawn_entity / rviz2
    # 显式传 env= 字典，已在字典中直接加入 ROS_LOCALHOST_ONLY=1（见上）。两层覆盖全部子进程，
    # 避免"物理层走 loopback、其它层走 multicast"导致的 DDS 发现隔离（CLAUDE.md 陷阱 22）。
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")

    ld = LaunchDescription()
    ld.add_action(set_loopback)
    ld.add_action(declare_world)
    ld.add_action(declare_rviz)
    ld.add_action(declare_control_mode)
    ld.add_action(plant_container)
    ld.add_action(start_gazebo)
    # 延迟 5s spawn 实体：等 gzserver 服务就绪（过早 spawn 会连不上服务）
    ld.add_action(TimerAction(period=5.0, actions=[spawn_entity]))
    ld.add_action(spawn_controllers)
    ld.add_action(rviz2)
    # ── 退出清理（A 档）：launch 收到 Shutdown（Ctrl-C）时杀掉驻留的 gzserver/gzclient
    # （Gazebo 捕获 SIGINT 后不退出），并删除 xacro 临时 URDF（防 /tmp 泄漏）。 ──
    on_shutdown = RegisterEventHandler(OnShutdown(on_shutdown=[
        ExecuteProcess(cmd=["pkill", "-x", "gzserver"]),
        ExecuteProcess(cmd=["pkill", "-x", "gzclient"]),
        ExecuteProcess(cmd=["rm", "-f", urdf_tmp_path]),
    ]))
    ld.add_action(on_shutdown)
    return ld
