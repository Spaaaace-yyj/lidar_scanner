cmake_minimum_required(VERSION 3.8)
project(mid360_agras_driver)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(MID360_COMMON_DIR "${CMAKE_CURRENT_SOURCE_DIR}/common")
if(NOT EXISTS "${MID360_COMMON_DIR}/src/protocol.cpp")
  message(FATAL_ERROR "找不到公共协议源码: ${MID360_COMMON_DIR}")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_executable(${PROJECT_NAME}_node
  src/driver_node.cpp
  ${MID360_COMMON_DIR}/src/protocol.cpp
  ${MID360_COMMON_DIR}/src/device.cpp
)

target_include_directories(${PROJECT_NAME}_node PRIVATE
  ${MID360_COMMON_DIR}/include
)

ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  sensor_msgs
  std_msgs
  livox_ros_driver2
)

target_compile_options(${PROJECT_NAME}_node PRIVATE -Wall -Wextra -Wno-unused-parameter)
target_link_libraries(${PROJECT_NAME}_node pthread)

install(TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
