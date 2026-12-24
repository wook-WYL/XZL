cmake_minimum_required(VERSION 3.8)
project(elevator_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds models
  DESTINATION share/${PROJECT_NAME}/
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)

install(PROGRAMS
  scripts/panel_layout.py
  scripts/pressed_logic.py
  scripts/generate_textures.py
  scripts/generate_panel_sdf.py
  scripts/button_monitor.py
  DESTINATION lib/${PROJECT_NAME}/)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
