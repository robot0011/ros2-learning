cmake_minimum_required(VERSION 3.8)
project(my_lidar_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(PCL REQUIRED COMPONENTS
  common io filters segmentation sample_consensus search kdtree)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(pointcloud_publisher src/pointcloud_publisher.cpp)
target_link_libraries(pointcloud_publisher
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  pcl_conversions::pcl_conversions
  tf2_ros::tf2_ros
  tf2_sensor_msgs::tf2_sensor_msgs
  ${PCL_LIBRARIES}
)

add_executable(pointcloud_filter src/pointcloud_filter.cpp)
target_link_libraries(pointcloud_filter
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  pcl_conversions::pcl_conversions
  tf2_ros::tf2_ros
  tf2_sensor_msgs::tf2_sensor_msgs
  ${PCL_LIBRARIES}
)

install(TARGETS
  pointcloud_publisher
  pointcloud_filter
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
