cmake_minimum_required(VERSION 3.8)
project(angy_docking)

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
find_package(rosgraph_msgs REQUIRED)

include_directories(include)

add_executable(noisy_pose_node
  src/noisy_pose_listener.cpp
  src/noisy_pose_node.cpp
)
ament_target_dependencies(noisy_pose_node
  rclcpp
  geometry_msgs
)

add_executable(candidate_trajectory_node
  src/candidate_trajectory_generator.cpp
  src/candidate_trajectory_node.cpp
)
ament_target_dependencies(candidate_trajectory_node
  rclcpp
  geometry_msgs
  nav_msgs
  rosgraph_msgs
)

install(TARGETS
  noisy_pose_node
  candidate_trajectory_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES resource/angy_docking
  DESTINATION share/ament_index/resource_index/packages
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
