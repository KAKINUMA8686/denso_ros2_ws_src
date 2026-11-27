cmake_minimum_required(VERSION 3.8)
project(rs00_motor_control)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(yaml-cpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Cut.action"
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

# common-can_motor_driver (can-driver ターゲット) をサブディレクトリとして取り込む。
# ../common-can_motor_driver は common-can_motor_driver-main へのシンボリックリンク。
add_subdirectory(${CMAKE_SOURCE_DIR}/../common-can_motor_driver common-can_motor_driver)

# ROS非依存の制御ロジック (CLI と scissors ノードで共用)
add_library(rs00_controller STATIC src/rs00_controller.cpp src/rs00_calibration.cpp)
target_include_directories(rs00_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(rs00_controller PUBLIC can-driver yaml-cpp)

add_executable(rs00_node src/rs00_node.cpp)
ament_target_dependencies(rs00_node rclcpp std_msgs sensor_msgs)
target_link_libraries(rs00_node can-driver)

add_executable(rs00_angle_cli src/rs00_angle_cli.cpp)
ament_target_dependencies(rs00_angle_cli rclcpp sensor_msgs)
target_link_libraries(rs00_angle_cli rs00_controller)

add_executable(rs00_scissors_node src/rs00_scissors_node.cpp)
ament_target_dependencies(rs00_scissors_node rclcpp rclcpp_action std_msgs std_srvs sensor_msgs)
target_link_libraries(rs00_scissors_node rs00_controller "${cpp_typesupport_target}")

install(TARGETS
  rs00_node
  rs00_angle_cli
  rs00_scissors_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
