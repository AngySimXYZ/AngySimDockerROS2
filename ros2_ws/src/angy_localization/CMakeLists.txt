cmake_minimum_required(VERSION 3.8)
project(angy_localization)

# C++17, as the rest of this workspace on Humble.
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
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

# The encoder, driver and odometry arithmetic, ROS-free, so it is tested
# without rclcpp and the nodes only convert messages.
add_library(wheel_odometry src/wheel_odometry.cpp)

add_executable(encoder_node src/encoder_node.cpp)
target_link_libraries(encoder_node wheel_odometry)
ament_target_dependencies(encoder_node rclcpp geometry_msgs sensor_msgs)

add_executable(odometry_node src/odometry_node.cpp)
target_link_libraries(odometry_node wheel_odometry)
ament_target_dependencies(odometry_node
  rclcpp geometry_msgs nav_msgs sensor_msgs std_srvs tf2 tf2_ros)

add_executable(pose_node src/pose_node.cpp)
target_link_libraries(pose_node wheel_odometry)
ament_target_dependencies(pose_node
  rclcpp geometry_msgs nav_msgs nav2_msgs tf2 tf2_ros)

install(TARGETS encoder_node odometry_node pose_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/scenario_to_map.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch maps params
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_wheel_odometry test/test_wheel_odometry.cpp)
  target_link_libraries(test_wheel_odometry wheel_odometry)
endif()

ament_package()
