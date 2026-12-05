cmake_minimum_required(VERSION 3.8)
project(ylr1d_algorithm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 定位工作空间 ThirdParty（Eigen vendored，仅构建期使用，不导出）
# 头文件在 <WS>/ThirdParty/Eigen/Eigen/Dense（从 /usr/include/eigen3 整体复制）
set(YLR1D_THIRD_PARTY "${CMAKE_CURRENT_SOURCE_DIR}/../../ThirdParty/Eigen")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(ylr1d_description REQUIRED)
find_package(ylr1d_perception REQUIRED)

# ── 自建消息/服务（接口包） ──
# 消息按部位分型（Steering/Wheel/Torso/Arm 各 Params/State）+ 单位控制器
# PidParam/PidState + 指令分派 srv/ControllerCommand。接口 target 名 = 包名
# ${PROJECT_NAME}：rosidl 生成库名与消息包名一致（libylr1d_algorithm__*），
# 运行期类型支持分发按包名查找才找得到；核心共享库改名 ylr1d_algorithm_core
# 规避同名 target 冲突（陷阱 20/21：member_of_group 放 package.xml 根节点；
# 同包消费用 rosidl_get_typesupport_target 链接）。
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PidParam.msg"
  "msg/PidState.msg"
  "msg/SteeringParams.msg"
  "msg/SteeringState.msg"
  "msg/WheelParams.msg"
  "msg/WheelState.msg"
  "msg/TorsoParams.msg"
  "msg/TorsoState.msg"
  "msg/ArmParams.msg"
  "msg/ArmState.msg"
  "srv/ControllerCommand.srv"
)

# ── 算法层核心共享库（纯 C++ + Eigen，零 rclcpp 依赖） ──
# 目录约定（ROS2 规范）：include/ylr1d_algorithm/ 头文件 + src/ 实现。
# 架构：统一接口 interface/controller.hpp（Controller 统一方法集）
# + 控制器侧 controller/（ControllerT 单元模板 + control_law 控制算法，如 PID）；
# 组合控制器 + 节点实现一体在各 {组}_node.hpp（纯控制器，只算加速度，不持有被控对象）。
add_library(ylr1d_algorithm_core SHARED
  src/controller/control_law/pid.cpp
  src/controller/composite_controller.cpp
)
target_include_directories(ylr1d_algorithm_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${YLR1D_THIRD_PARTY}>
  $<INSTALL_INTERFACE:include>)
target_compile_features(ylr1d_algorithm_core PUBLIC cxx_std_17)

install(TARGETS ylr1d_algorithm_core
  EXPORT ylr1d_algorithm_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(ylr1d_algorithm_core)
ament_export_targets(ylr1d_algorithm_core HAS_LIBRARY_TARGET)
ament_export_dependencies(rosidl_default_runtime)

# ── 二阶段：5 组纯控制器普通节点（独立可执行，含 main，目录 src/nodes/） ──
# 每组：nodes/{组}_node.cpp（节点实现+main）+ controller/{组}_controller.cpp。
# 组合控制器 + 节点实现一体（头文件 {组}_node.hpp）；plant 已迁移至 ylr1d_plant。
# 独立节点与 composition 组件分离管理：nodes/ = 独立可执行，components/ = 组件注册。
function(ylr1d_add_sim_node target group)
  set(extra_sources ${ARGN})
  add_executable(${target}
    src/nodes/${group}_node.cpp
    src/controller/${group}_controller.cpp
    ${extra_sources}
  )
  target_include_directories(${target} PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${YLR1D_THIRD_PARTY}>)
  # 自建接口（${PROJECT_NAME}）经 rosidl_get_typesupport_target 链接
  # （陷阱 21：不能直接 link ${PROJECT_NAME} UTILITY target）；
  # 感知层 msg（feedback JointGroupEstimate）经 ament_target_dependencies 传递。
  rosidl_get_typesupport_target(alg_ts_${target} ${PROJECT_NAME} "rosidl_typesupport_cpp")
  target_link_libraries(${target} ylr1d_algorithm_core ${alg_ts_${target}})
  ament_target_dependencies(${target}
    "rclcpp" "std_msgs" "ylr1d_description" "ylr1d_perception")
  target_compile_features(${target} PUBLIC cxx_std_17)
  install(TARGETS ${target} DESTINATION lib/${PROJECT_NAME})
endfunction()

# 5 个纯控制器节点统一基于 SimNodeBase（ROS 绑定壳公共实现），各自携带独立 main。
ylr1d_add_sim_node(steering_sim_node steering src/sim_node_base.cpp)
ylr1d_add_sim_node(wheel_sim_node wheel src/sim_node_base.cpp)
ylr1d_add_sim_node(torso_sim_node torso src/sim_node_base.cpp)
ylr1d_add_sim_node(left_arm_sim_node left_arm src/sim_node_base.cpp)
ylr1d_add_sim_node(right_arm_sim_node right_arm src/sim_node_base.cpp)

# ── 组件库（composition 捆绑用）：每组一个 SHARED 库 ──
# 源文件 = components/{组}_node_component.cpp（注册宏）+ nodes/{组}_node.cpp（实现，main
# 符号无害——容器加载不调用）。每组独立一个库：{组}_node.cpp 各含一个 main()，合库会
# 重复定义，故按组分库；main 不拆，独立可执行完整保留。组件节点名取自构造函数
# （SimNodeBase 硬编码 {组}_sim），与独立可执行一致，无需 launch 指定 name。
function(ylr1d_add_sim_component target group)
  add_library(${target} SHARED
    src/components/${group}_node_component.cpp
    src/nodes/${group}_node.cpp
    src/controller/${group}_controller.cpp
    src/sim_node_base.cpp
  )
  target_include_directories(${target} PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${YLR1D_THIRD_PARTY}>)
  rosidl_get_typesupport_target(alg_ts_${target} ${PROJECT_NAME} "rosidl_typesupport_cpp")
  target_link_libraries(${target} ylr1d_algorithm_core ${alg_ts_${target}})
  ament_target_dependencies(${target}
    "rclcpp" "rclcpp_components" "std_msgs"
    "ylr1d_description" "ylr1d_perception")
  target_compile_features(${target} PUBLIC cxx_std_17)
  install(TARGETS ${target}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)
endfunction()

ylr1d_add_sim_component(steering_sim_component steering)
ylr1d_add_sim_component(wheel_sim_component wheel)
ylr1d_add_sim_component(torso_sim_component torso)
ylr1d_add_sim_component(left_arm_sim_component left_arm)
ylr1d_add_sim_component(right_arm_sim_component right_arm)

# 组件注册：手写 ament index（rclcpp_components 资源），等价于 rclcpp_components_register_node
# 但不生成单节点容器 EXECUTABLE（独立节点可执行已在 nodes/ 保留，避免重复）。
# index 内容 = "<Class>;<library_path>" 行，container 按 plugin 名查库再 class_loader 加载。
set(ALG_COMPONENTS_INDEX
"ylr1d_algorithm::SteeringSimNode;lib/libsteering_sim_component.so
ylr1d_algorithm::WheelSimNode;lib/libwheel_sim_component.so
ylr1d_algorithm::TorsoSimNode;lib/libtorso_sim_component.so
ylr1d_algorithm::LeftArmSimNode;lib/libleft_arm_sim_component.so
ylr1d_algorithm::RightArmSimNode;lib/libright_arm_sim_component.so")
ament_index_register_resource("rclcpp_components" CONTENT "${ALG_COMPONENTS_INDEX}")

# ── 纯算法单元测试可执行（零 ROS，脱离 ROS2 直接可跑） ──
# 由 ylr1d_test 的 algorithm 测试调度（ros2 run ylr1d_algorithm
# algorithm_unit_test，检查退出码）。覆盖 5 组 compute / 路由 / 异常。
# 组级 controller 不在核心库，故按需带上源码；头文件含节点类声明（rclcpp），
# 头文件含节点类声明（rclcpp），经 ament_target_dependencies 传递链接；plant 限幅测试已随 plant 迁至 ylr1d_plant。
add_executable(algorithm_unit_test
  test/algorithm_unit_test.cpp
  src/controller/steering_controller.cpp
  src/controller/wheel_controller.cpp
  src/controller/torso_controller.cpp
  src/controller/left_arm_controller.cpp
  src/controller/right_arm_controller.cpp
)
target_include_directories(algorithm_unit_test PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${YLR1D_THIRD_PARTY}>)
rosidl_get_typesupport_target(alg_ts_test ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(algorithm_unit_test ylr1d_algorithm_core ${alg_ts_test})
ament_target_dependencies(algorithm_unit_test
  "rclcpp" "std_msgs" "ylr1d_description" "ylr1d_perception")
target_compile_features(algorithm_unit_test PUBLIC cxx_std_17)
install(TARGETS algorithm_unit_test DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/ PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)

# 算法层单测已迁至 ylr1d_test（只测算法层）；本包不再带 BUILD_TESTING。

ament_package()
