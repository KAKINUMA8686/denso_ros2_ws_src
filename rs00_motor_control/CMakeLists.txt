cmake_minimum_required(VERSION 3.8)
project(rs00_motor_control)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# common-can_motor_driver (can-driver ターゲット) をサブディレクトリとして取り込む。
# ../common-can_motor_driver は common-can_motor_driver-main へのシンボリックリンク。
add_subdirectory(${CMAKE_SOURCE_DIR}/../common-can_motor_driver common-can_motor_driver)

add_executable(rs00_node src/rs00_node.cpp)
ament_target_dependencies(rs00_node rclcpp std_msgs sensor_msgs)
target_link_libraries(rs00_node can-driver)

install(TARGETS
  rs00_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
