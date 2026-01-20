cmake_minimum_required(VERSION 3.14)
project(manymove_minimal_hmi VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_executable(manymove_minimal_hmi
  src/manymove_minimal_hmi.cpp
)

target_link_libraries(manymove_minimal_hmi
  Qt5::Widgets
)

ament_target_dependencies(manymove_minimal_hmi
  rclcpp
  std_msgs
  std_srvs
  action_msgs
  control_msgs
  moveit_msgs
)

install(TARGETS manymove_minimal_hmi
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
