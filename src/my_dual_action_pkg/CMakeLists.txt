cmake_minimum_required(VERSION 3.8)
project(my_dual_action_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(my_interfaces REQUIRED)

add_executable(dual_action_server src/dual_action_server.cpp)
target_link_libraries(dual_action_server PUBLIC
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${my_interfaces_TARGETS}
)

add_executable(dual_action_client src/dual_action_client.cpp)
target_link_libraries(dual_action_client PUBLIC
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${my_interfaces_TARGETS}
)

install(TARGETS
  dual_action_server
  dual_action_client
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
