cmake_minimum_required(VERSION 3.8)
project(my_topic_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(my_interfaces REQUIRED)

add_executable(status_publisher src/status_publisher.cpp)
target_link_libraries(status_publisher PUBLIC
  rclcpp::rclcpp
  ${my_interfaces_TARGETS}
)

add_executable(status_subscriber src/status_subscriber.cpp)
target_link_libraries(status_subscriber PUBLIC
  rclcpp::rclcpp
  ${my_interfaces_TARGETS}
)

install(TARGETS
  status_publisher
  status_subscriber
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
