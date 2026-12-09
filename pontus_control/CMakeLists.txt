cmake_minimum_required(VERSION 3.8)
project(pontus_control)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(pontus_interfaces REQUIRED)

add_executable(control_node
  src/main.cpp
  src/control_node.cpp
  src/async_logger.cpp
  src/mission_1_waypoint.cpp
  src/mission_2_corridor.cpp
  src/mission_3_kamikaze.cpp
)

target_include_directories(control_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(control_node
  rclcpp
  geometry_msgs
  mavros_msgs
  pontus_interfaces
)

install(TARGETS control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()