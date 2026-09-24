cmake_minimum_required(VERSION 3.8)
project(unitree_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(unitree_sdk2 REQUIRED)

add_executable(unitree_vel_controller
  src/unitree_vel_controller.cpp
)

ament_target_dependencies(unitree_vel_controller
  rclcpp
  geometry_msgs
  std_srvs
)

target_link_libraries(unitree_vel_controller
  unitree_sdk2
  ddsc
  ddscxx
)

install(TARGETS
  unitree_vel_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
