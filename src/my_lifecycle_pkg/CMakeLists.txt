cmake_minimum_required(VERSION 3.8)
project(my_lifecycle_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)

add_executable(lifecycle_counter src/lifecycle_counter.cpp)
target_link_libraries(lifecycle_counter
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${std_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
)

add_executable(state_monitor src/state_monitor.cpp)
target_link_libraries(state_monitor
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
)

install(TARGETS
  lifecycle_counter
  state_monitor
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
