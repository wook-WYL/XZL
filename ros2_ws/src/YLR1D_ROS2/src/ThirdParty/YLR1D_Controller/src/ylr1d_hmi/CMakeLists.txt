cmake_minimum_required(VERSION 3.8)
project(ylr1d_hmi)

set(CMAKE_AUTOMOC ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rcl_action REQUIRED)   # monitor 节点详情 Actions 页（rcl_action_get_action_names_and_types）
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav2_msgs REQUIRED)     # 规划 HMI（NavigateToPose action）
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ylr1d_translate REQUIRED)
find_package(ylr1d_algorithm REQUIRED)
find_package(ylr1d_perception REQUIRED)
find_package(ylr1d_description REQUIRED)
find_package(ylr1d_plan_moveit REQUIRED)   # 规划层机械臂（MoveItGoal/GripperGoal，P4）
find_package(ylr1d_decision REQUIRED)      # 决策层（Mission action，2026-08-21）
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(class_loader REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets Core)

set(HMI_INCLUDES
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# ── 控制层 HMI（面向 ylr1d_control，发 /desired_joint_states）──
add_executable(ylr1d_hmi_control
  src/main_control.cpp
  src/panels/hmi_window.cpp
  include/ylr1d_hmi/panels/hmi_window.hpp
  include/ylr1d_hmi/config/joint_defs.hpp
)
target_include_directories(ylr1d_hmi_control PUBLIC ${HMI_INCLUDES})
target_compile_features(ylr1d_hmi_control PUBLIC c_std_99 cxx_std_17)
target_link_libraries(ylr1d_hmi_control Qt5::Widgets Qt5::Core)
ament_target_dependencies(ylr1d_hmi_control "rclcpp" "sensor_msgs" "std_msgs")

# ── 算法层 HMI（监视 5 控制器 /ctrl/<组>/* 5 接口）────────────
add_executable(ylr1d_hmi_algorithm
  src/main_algorithm.cpp
  src/panels/algorithm_panel.cpp
  include/ylr1d_hmi/panels/algorithm_panel.hpp
  include/ylr1d_hmi/panels/algorithm_group_tab.hpp
  include/ylr1d_hmi/common/topic_status.hpp
)
target_include_directories(ylr1d_hmi_algorithm PUBLIC ${HMI_INCLUDES})
target_compile_features(ylr1d_hmi_algorithm PUBLIC c_std_99 cxx_std_17)
target_link_libraries(ylr1d_hmi_algorithm Qt5::Widgets Qt5::Core)
ament_target_dependencies(ylr1d_hmi_algorithm
  "rclcpp" "std_msgs" "ylr1d_algorithm" "ylr1d_perception" "ylr1d_description")
# ylr1d_algorithm / ylr1d_perception 是接口包，ament_target_dependencies 只传 msg 库、
# 不带自定义头（陷阱 21 变体），显式补 include（消息头 + joint_config.hpp）。
target_include_directories(ylr1d_hmi_algorithm SYSTEM PUBLIC
  ${ylr1d_algorithm_INCLUDE_DIRS} ${ylr1d_perception_INCLUDE_DIRS})

# ── 传感器 HMI 直连版（直接订阅 Gazebo 原始话题）────────────
add_executable(ylr1d_hmi_sensor_direct
  src/main_sensor.cpp
  src/panels/sensor_panel.cpp
  include/ylr1d_hmi/panels/sensor_panel.hpp
  include/ylr1d_hmi/config/sensor_topics.hpp
  include/ylr1d_hmi/common/topic_status.hpp
)
target_include_directories(ylr1d_hmi_sensor_direct PUBLIC ${HMI_INCLUDES})
target_compile_features(ylr1d_hmi_sensor_direct PUBLIC c_std_99 cxx_std_17)
target_link_libraries(ylr1d_hmi_sensor_direct Qt5::Widgets Qt5::Core)
ament_target_dependencies(ylr1d_hmi_sensor_direct
  "rclcpp" "sensor_msgs" "std_msgs" "ylr1d_perception" "ylr1d_description")
# ylr1d_perception 是接口包（导出 rosidl _TARGETS），ament_target_dependencies 只传
# msg 库、不带 config/sensor_topics.hpp 所在 include（陷阱 14 变体），显式补上。
target_include_directories(ylr1d_hmi_sensor_direct SYSTEM PUBLIC ${ylr1d_perception_INCLUDE_DIRS})

# ── 传感器 HMI 感知层版（订阅 /perception/sensors/* + /perception/hmi/joints/<组>）──
add_executable(ylr1d_hmi_sensor
  src/main_sensor_perception.cpp
  src/panels/sensor_panel.cpp
  include/ylr1d_hmi/panels/sensor_panel.hpp
  include/ylr1d_hmi/config/sensor_topics.hpp
  include/ylr1d_hmi/common/topic_status.hpp
)
target_include_directories(ylr1d_hmi_sensor PUBLIC ${HMI_INCLUDES})
target_compile_features(ylr1d_hmi_sensor PUBLIC c_std_99 cxx_std_17)
target_link_libraries(ylr1d_hmi_sensor Qt5::Widgets Qt5::Core)
ament_target_dependencies(ylr1d_hmi_sensor
  "rclcpp" "sensor_msgs" "std_msgs" "ylr1d_perception" "ylr1d_description")
target_include_directories(ylr1d_hmi_sensor SYSTEM PUBLIC ${ylr1d_perception_INCLUDE_DIRS})

# ── 转译层 HMI（面向 ylr1d_translate，发 action goal）────────────
add_executable(ylr1d_hmi_translate
  src/main_translate.cpp
  src/panels/translate_panel.cpp
  src/panels/chassis_direction_widget.cpp
  include/ylr1d_hmi/panels/translate_panel.hpp
  include/ylr1d_hmi/config/joint_defs.hpp
  include/ylr1d_hmi/common/action_sender.hpp
)
target_include_directories(ylr1d_hmi_translate PUBLIC ${HMI_INCLUDES})
target_compile_features(ylr1d_hmi_translate PUBLIC c_std_99 cxx_std_17)
target_link_libraries(ylr1d_hmi_translate Qt5::Widgets Qt5::Core)
ament_target_dependencies(ylr1d_hmi_translate
  "rclcpp" "rclcpp_action" "sensor_msgs" "std_msgs" "ylr1d_translate")

# ── 监视 HMI（rviz2 插件，宿主 rviz2 窗口）──────────────
add_library(ylr1d_hmi_monitor_panel SHARED
  src/panels/monitor_panel.cpp
  src/panels/monitor_rviz_panel.cpp
  src/panels/nav_status_widget.cpp
  src/panels/nav_status_panel.cpp
  src/panels/moveit_status_widget.cpp
  src/panels/moveit_status_panel.cpp
  src/panels/decision_status_widget.cpp
  src/panels/decision_status_panel.cpp
  src/common/sim_control.cpp
  include/ylr1d_hmi/panels/monitor_panel.hpp
  include/ylr1d_hmi/panels/monitor_rviz_panel.hpp
  include/ylr1d_hmi/panels/nav_status_widget.hpp
  include/ylr1d_hmi/panels/nav_status_panel.hpp
  include/ylr1d_hmi/panels/moveit_status_widget.hpp
  include/ylr1d_hmi/panels/moveit_status_panel.hpp
  include/ylr1d_hmi/panels/decision_status_widget.hpp
  include/ylr1d_hmi/panels/decision_status_panel.hpp
  include/ylr1d_hmi/monitor/layer_registry.hpp
  include/ylr1d_hmi/monitor/node_inspector.hpp
  include/ylr1d_hmi/common/sim_control.hpp
  include/ylr1d_hmi/common/topic_status.hpp
  include/ylr1d_hmi/config/joint_defs.hpp
  include/ylr1d_hmi/config/sensor_topics.hpp
)
target_include_directories(ylr1d_hmi_monitor_panel PUBLIC ${HMI_INCLUDES})
target_compile_features(ylr1d_hmi_monitor_panel PUBLIC c_std_99 cxx_std_17)
target_link_libraries(ylr1d_hmi_monitor_panel Qt5::Widgets Qt5::Core)
# monitor 层页用 generic subscription 订阅任意话题（含 ylr1d_perception 自定义 msg，
# 如 /ctrl/<组>/feedback 是 JointGroupEstimate）——运行期按类型名解析 typesupport，
# 必须链接对应接口包，否则订阅静默收不到消息（rate/age 恒 -）。
ament_target_dependencies(ylr1d_hmi_monitor_panel
  "rclcpp" "rcl_action" "rviz_common" "pluginlib" "sensor_msgs" "std_msgs"
  "rosgraph_msgs" "rcl_interfaces" "controller_manager_msgs" "std_srvs"
  "ylr1d_description" "ylr1d_perception" "ylr1d_algorithm" "geometry_msgs" "nav_msgs"
  "ylr1d_plan_moveit")
# rpath：rviz 动态加载本插件库时，依赖的 workspace 包 msg typesupport 库
# （libylr1d_plan_moveit__rosidl_typesupport_cpp.so 等）在 install/<pkg>/lib，
# 不在系统 LD_LIBRARY_PATH 默认覆盖内——必须写进插件库的 INSTALL_RPATH，
# 否则 dlopen 报 cannot open shared object file（实测 MoveitStatusPanel 加载失败）。
set_target_properties(ylr1d_hmi_monitor_panel PROPERTIES
  INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME};${CMAKE_INSTALL_PREFIX}/../ylr1d_plan_moveit/lib;${CMAKE_INSTALL_PREFIX}/../ylr1d_perception/lib;${CMAKE_INSTALL_PREFIX}/../ylr1d_algorithm/lib;${CMAKE_INSTALL_PREFIX}/../ylr1d_description/lib;${CMAKE_INSTALL_PREFIX}/../ylr1d_translate/lib;${CMAKE_INSTALL_PREFIX}/../ylr1d_control/lib")
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

# ── 监视 HMI（独立窗口，无 3D 视图，便于无头验证）────────
add_executable(ylr1d_hmi_monitor
  src/main_monitor.cpp
  src/panels/monitor_panel.cpp
  src/common/sim_control.cpp
  include/ylr1d_hmi/panels/monitor_panel.hpp
  include/ylr1d_hmi/monitor/layer_registry.hpp
  include/ylr1d_hmi/monitor/node_inspector.hpp
  include/ylr1d_hmi/common/sim_control.hpp
  include/ylr1d_hmi/common/topic_status.hpp
  include/ylr1d_hmi/config/joint_defs.hpp
  include/ylr1d_hmi/config/sensor_topics.hpp
)
target_include_directories(ylr1d_hmi_monitor PUBLIC ${HMI_INCLUDES})
target_compile_features(ylr1d_hmi_monitor PUBLIC c_std_99 cxx_std_17)
target_link_libraries(ylr1d_hmi_monitor Qt5::Widgets Qt5::Core)
ament_target_dependencies(ylr1d_hmi_monitor
  "rclcpp" "rcl_action" "sensor_msgs" "std_msgs" "rosgraph_msgs" "rcl_interfaces"
  "controller_manager_msgs" "std_srvs" "ylr1d_description" "ylr1d_perception" "ylr1d_algorithm")

# ── Install all ──────────────────────────────────────────
# ── 规划层 HMI（模拟决策层下发 NavigateToPose + 状态显示）──
add_executable(ylr1d_hmi_plan
  src/main_plan.cpp
  src/panels/plan_panel.cpp
  src/panels/chassis_direction_widget.cpp
  src/panels/nav_status_widget.cpp
  include/ylr1d_hmi/panels/plan_panel.hpp
  include/ylr1d_hmi/panels/chassis_direction_widget.hpp
  include/ylr1d_hmi/panels/nav_status_widget.hpp
)
target_include_directories(ylr1d_hmi_plan PUBLIC ${HMI_INCLUDES})
target_compile_features(ylr1d_hmi_plan PUBLIC c_std_99 cxx_std_17)
target_link_libraries(ylr1d_hmi_plan Qt5::Widgets Qt5::Core)
ament_target_dependencies(ylr1d_hmi_plan
  "rclcpp" "rclcpp_action" "nav2_msgs" "nav_msgs" "geometry_msgs" "std_msgs")

# ── 规划层机械臂 HMI（模拟决策层下发 MoveIt 指令：臂位姿/躯干/夹爪/抓取序列）──
add_executable(ylr1d_hmi_moveit
  src/main_moveit.cpp
  src/panels/moveit_panel.cpp
  include/ylr1d_hmi/panels/moveit_panel.hpp
)
target_include_directories(ylr1d_hmi_moveit PUBLIC ${HMI_INCLUDES})
target_compile_features(ylr1d_hmi_moveit PUBLIC c_std_99 cxx_std_17)
target_link_libraries(ylr1d_hmi_moveit Qt5::Widgets Qt5::Core)
# ylr1d_plan_moveit 是接口包：ament_target_dependencies 传 rosidl msg 库（含 msg 头），
# 无自定义头需求（陷阱 21 变体无需显式补 include）。
ament_target_dependencies(ylr1d_hmi_moveit
  "rclcpp" "rclcpp_action" "geometry_msgs" "std_msgs" "tf2" "tf2_ros" "ylr1d_plan_moveit")

# ── 决策层 HMI（任务下拉框 + 手填参数 -> /decision/mission，2026-08-21）──
add_executable(ylr1d_hmi_decision
  src/main_decision.cpp
  src/panels/decision_panel.cpp
  include/ylr1d_hmi/panels/decision_panel.hpp
)
target_include_directories(ylr1d_hmi_decision PUBLIC ${HMI_INCLUDES})
target_compile_features(ylr1d_hmi_decision PUBLIC c_std_99 cxx_std_17)
target_link_libraries(ylr1d_hmi_decision Qt5::Widgets Qt5::Core)
# ylr1d_decision 是接口包：ament_target_dependencies 传 rosidl msg/action 库（含 Mission 头）
ament_target_dependencies(ylr1d_hmi_decision
  "rclcpp" "rclcpp_action" "std_msgs" "ylr1d_decision")

install(TARGETS ylr1d_hmi_control ylr1d_hmi_sensor ylr1d_hmi_sensor_direct
        ylr1d_hmi_translate ylr1d_hmi_monitor_panel ylr1d_hmi_monitor
        ylr1d_hmi_algorithm ylr1d_hmi_plan ylr1d_hmi_moveit ylr1d_hmi_decision
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/ PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
