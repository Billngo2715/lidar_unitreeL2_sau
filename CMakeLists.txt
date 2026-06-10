cmake_minimum_required(VERSION 3.8)
project(lidar_unitree_l2)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -O2)

find_package(ament_cmake REQUIRED)
find_package(rclcpp      REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(lidar_unitree_l2_node
  src/udp_socket.cpp
  src/lidar_driver.cpp
  src/lidar_ros_node.cpp
  src/main.cpp
)

target_include_directories(lidar_unitree_l2_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

ament_target_dependencies(lidar_unitree_l2_node
  rclcpp
  sensor_msgs
)

install(TARGETS lidar_unitree_l2_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()