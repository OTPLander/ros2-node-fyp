cmake_minimum_required(VERSION 3.8)
project(pi_serial_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(pi_sensors_publisher src/pi_sensors_publisher.cpp)

# This macro automatically binds headers and libraries from ROS 2 dependencies
ament_target_dependencies(pi_sensors_publisher
  rclcpp
  sensor_msgs
)

install(TARGETS pi_sensors_publisher
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
