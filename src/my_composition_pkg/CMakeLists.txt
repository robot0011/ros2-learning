cmake_minimum_required(VERSION 3.8)
project(my_composition_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)

# Setiap node jadi SHARED library, bukan executable.
add_library(talker_component SHARED src/talker_component.cpp)
target_link_libraries(talker_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${std_msgs_TARGETS}
)
rclcpp_components_register_nodes(talker_component "my_composition_pkg::Talker")

add_library(listener_component SHARED src/listener_component.cpp)
target_link_libraries(listener_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${std_msgs_TARGETS}
)
rclcpp_components_register_nodes(listener_component "my_composition_pkg::Listener")

add_library(blocker_component SHARED src/blocker_component.cpp)
target_link_libraries(blocker_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
)
rclcpp_components_register_nodes(blocker_component "my_composition_pkg::Blocker")

add_library(heartbeat_component SHARED src/heartbeat_component.cpp)
target_link_libraries(heartbeat_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
)
rclcpp_components_register_nodes(heartbeat_component "my_composition_pkg::Heartbeat")

# Di Lyrical, macro register_nodes hanya mendaftarkan metadata plugin.
# Library-nya tetap harus di-install manual ke lib/.
install(TARGETS
  talker_component
  listener_component
  blocker_component
  heartbeat_component
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
