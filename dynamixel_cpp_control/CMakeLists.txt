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

find_package(yaml-cpp REQUIRED)

set(DXL_LIB_DIR ${CMAKE_SOURCE_DIR}/../DynamixelSDK/c++/build/linux_sbc)
# 実行時に libdxl_sbc_cpp.so を見つけられるようにする
set(CMAKE_INSTALL_RPATH ${DXL_LIB_DIR})
set(CMAKE_BUILD_RPATH ${DXL_LIB_DIR})

# グリッパ制御ライブラリ (bottom_insert / initialize_harvesting からも使う)
add_library(dxl_gripper SHARED src/gripper.cpp)
target_include_directories(dxl_gripper PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(dxl_gripper dxl_sbc_cpp yaml-cpp)

add_executable(dynamixel_cpp_node src/dynamixel_node.cpp)
add_executable(chain_node src/chain_node.cpp)
add_executable(read_topic_dynamixel src/read_topic_dynamixel.cpp)
add_executable(dynamixel_angle_cli src/dynamixel_angle_cli.cpp)
add_executable(dynamixel_position_cli src/dynamixel_position_cli.cpp)

ament_target_dependencies(dynamixel_cpp_node rclcpp)
ament_target_dependencies(chain_node rclcpp)
ament_target_dependencies(read_topic_dynamixel rclcpp std_msgs)
ament_target_dependencies(dynamixel_angle_cli rclcpp)
ament_target_dependencies(dynamixel_position_cli rclcpp)

target_link_libraries(dynamixel_cpp_node dxl_sbc_cpp)
target_link_libraries(chain_node dxl_sbc_cpp)
target_link_libraries(read_topic_dynamixel dxl_sbc_cpp)
target_link_libraries(dynamixel_angle_cli dxl_gripper dxl_sbc_cpp)
target_link_libraries(dynamixel_position_cli dxl_sbc_cpp)

install(TARGETS
  dynamixel_cpp_node
  chain_node
  read_topic_dynamixel
  dynamixel_angle_cli
  dynamixel_position_cli
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS dxl_gripper
  EXPORT export_dxl_gripper
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(dxl_gripper)
ament_export_dependencies(yaml-cpp)

ament_package()