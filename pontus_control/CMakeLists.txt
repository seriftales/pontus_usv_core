cmake_minimum_required(VERSION 3.8)
project(pontus_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(pontus_interfaces REQUIRED)

add_executable(control_node src/control_node.cpp)
ament_target_dependencies(control_node
  rclcpp
  geometry_msgs
  mavros_msgs
  pontus_interfaces
)

install(TARGETS control_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()