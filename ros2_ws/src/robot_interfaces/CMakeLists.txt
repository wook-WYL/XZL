# =============================================================================
# robot_interfaces —— 自定义接口包
# 说明：
#   * 只有接口定义，不包含节点实现；
#   * 修改 .msg/.srv 后必须重新 colcon build 该包，并重新编译依赖它的包；
#   * 依赖 std_msgs（Header 等标准消息）。
# =============================================================================
cmake_minimum_required(VERSION 3.8)
project(robot_interfaces)

if(CMAKE_VERSION VERSION_LESS "3.8")
  message(FATAL_ERROR "需要 CMake >= 3.8")
endif()

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotStatus.msg"
  "srv/SetWorkMode.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # 接口包不需要代码风格检查，仅做基础 lint
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
