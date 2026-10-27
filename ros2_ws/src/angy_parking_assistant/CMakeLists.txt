cmake_minimum_required(VERSION 3.8)
project(angy_parking_assistant)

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
find_package(sensor_msgs REQUIRED)

include_directories(include)

# The assistant is a pure library, ROS-free, so it is tested without rclcpp
# and the node only converts messages.
add_library(parking_assistant
  src/navigation_field.cpp
  src/parking_assistant.cpp
)

add_executable(parking_node src/parking_node.cpp)
target_link_libraries(parking_node parking_assistant)
ament_target_dependencies(parking_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
)

install(TARGETS parking_node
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
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_parking_assistant test/test_parking_assistant.cpp)
  target_link_libraries(test_parking_assistant parking_assistant)
endif()

ament_package()
