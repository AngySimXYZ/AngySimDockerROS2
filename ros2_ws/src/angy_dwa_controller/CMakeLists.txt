cmake_minimum_required(VERSION 3.8)
project(angy_dwa_controller)

# C++17 keeps us aligned with the rclcpp ABI shipped in Humble, matching
# the convention used elsewhere in this workspace.
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Public headers live under include/angy_dwa_controller/.
include_directories(include)

# The DWA controller is split into a pure-logic translation unit and a
# ROS-aware node so the math stays unit-testable without rclcpp once a
# C++ test pattern is added to the workspace.
add_executable(dwa_node
  src/dwa_node.cpp
  src/dwa_controller.cpp
)
ament_target_dependencies(dwa_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
)

install(TARGETS
  dwa_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Skip copyright/cpplint until proper headers are added — same
  # convention used by `angy_sim_topics` in this workspace.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
