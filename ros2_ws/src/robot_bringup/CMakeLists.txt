# =============================================================================
# robot_bringup —— 启动与配置包（纯安装型 CMake 包，无编译产物）
# 只做两件事：把 launch/ 与 config/ 安装到 share/robot_bringup，供 ros2 launch 使用。
# 后续新增模块时，在本包内新增启动文件即可，不改变目录结构。
# =============================================================================
cmake_minimum_required(VERSION 3.8)
project(robot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
