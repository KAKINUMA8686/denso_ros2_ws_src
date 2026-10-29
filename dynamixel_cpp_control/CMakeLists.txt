cmake_minimum_required(VERSION 3.8)
project(dynamixel_cpp_control)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(
  ${CMAKE_SOURCE_DIR}/../DynamixelSDK/c++/include
)

link_directories(
  ${CMAKE_SOURCE_DIR}/../DynamixelSDK/c++/build/linux_sbc
)

add_executable(dynamixel_cpp_node src/dynamixel_node.cpp)
add_executable(chain_node src/chain_node.cpp)
add_executable(read_topic_dynamixel src/read_topic_dynamixel.cpp)

ament_target_dependencies(dynamixel_cpp_node rclcpp)
ament_target_dependencies(chain_node rclcpp)
ament_target_dependencies(read_topic_dynamixel rclcpp std_msgs)

target_link_libraries(dynamixel_cpp_node dxl_sbc_cpp)
target_link_libraries(chain_node dxl_sbc_cpp)
target_link_libraries(read_topic_dynamixel dxl_sbc_cpp)

install(TARGETS
  dynamixel_cpp_node
  chain_node
  read_topic_dynamixel
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()