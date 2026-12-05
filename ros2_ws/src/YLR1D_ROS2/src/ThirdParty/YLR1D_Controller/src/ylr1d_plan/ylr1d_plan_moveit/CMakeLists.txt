cmake_minimum_required(VERSION 3.8)
project(ylr1d_plan_moveit)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ylr1d_translate REQUIRED)
find_package(ylr1d_description REQUIRED)

# ThirdParty Eigen（头文件在 <WS>/ThirdParty/Eigen/Eigen/Dense，从 /usr/include/eigen3 复制）
set(YLR1D_THIRD_PARTY "${CMAKE_CURRENT_SOURCE_DIR}/../../../ThirdParty/Eigen")

# 接口包：MoveItGoal/GripperGoal（P4 带 part 路由；grasp_goal 已删除）
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MoveItGoal.msg"
  "msg/GripperGoal.msg"
  "msg/MoveItControl.msg"
  "msg/PlanMoveResult.msg"
  "action/MoveItMove.action"

  DEPENDENCIES geometry_msgs
)

add_executable(moveit_bridge src/moveit_bridge.cpp)
target_include_directories(moveit_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(moveit_bridge PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(moveit_bridge
  "rclcpp" "rclcpp_action" "geometry_msgs" "std_msgs" "moveit_msgs"
  "moveit_ros_planning_interface" "ylr1d_translate" "tf2_ros" "tf2_geometry_msgs" "ament_index_cpp")
# 自建 msg 链接（陷阱 21：rosidl target 是 UTILITY，须取 typesupport 库）
rosidl_get_typesupport_target(moveit_bridge_msg_ts ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(moveit_bridge ${moveit_bridge_msg_ts})
# 注：tf2_geometry_msgs 是 header-only（无 libtf2_geometry_msgs.so），PoseStamped 的
# tf2::getTimestamp/getFrameId/doTransform 特化由 include <tf2_geometry_msgs/...> 提供，
# 见 moveit_bridge.cpp。ament_target_dependencies 只传 include 路径即可。
add_executable(moveit_goal_server src/moveit_goal_server.cpp)
target_include_directories(moveit_goal_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(moveit_goal_server SYSTEM PUBLIC ${YLR1D_THIRD_PARTY})
target_compile_features(moveit_goal_server PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(moveit_goal_server
  "rclcpp" "rclcpp_action" "geometry_msgs" "moveit_msgs" "sensor_msgs" "ylr1d_description")
# 自建 msg/action 链接（陷阱 21：rosidl target 是 UTILITY，须取 typesupport 库）
rosidl_get_typesupport_target(moveit_goal_server_msg_ts ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(moveit_goal_server ${moveit_goal_server_msg_ts})

install(TARGETS moveit_bridge moveit_goal_server DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}/ PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
install(PROGRAMS scripts/gen_moveit_config.py DESTINATION lib/${PROJECT_NAME}/)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
