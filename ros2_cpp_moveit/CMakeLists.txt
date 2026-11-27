cmake_minimum_required(VERSION 3.8)
project(ros2_cpp_moveit)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# =========================
# Dependencies
# =========================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_kinematics REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(dynamixel_cpp_control REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rs00_motor_control REQUIRED)

# =========================
# Dynamixel SDK
# =========================
set(DXL_SDK_DIR ${CMAKE_SOURCE_DIR}/../DynamixelSDK/c++)

set(DXL_LIB_DIR ${DXL_SDK_DIR}/build/linux_sbc)

include_directories(
  include
  ${DXL_SDK_DIR}/include
)

# =========================
# IMPORTED library（重要）
# =========================
add_library(dxl_sbc_cpp SHARED IMPORTED)
set_target_properties(dxl_sbc_cpp PROPERTIES
  IMPORTED_LOCATION ${DXL_LIB_DIR}/libdxl_sbc_cpp.so
)

# =========================
# RPATH設定（実行時対策）
# =========================
set(CMAKE_INSTALL_RPATH ${DXL_LIB_DIR})
set(CMAKE_BUILD_RPATH ${DXL_LIB_DIR})
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

# =========================
# Dependencies list
# =========================
set(MY_DEPENDENCIES
  rclcpp
  moveit_ros_planning_interface
  moveit_ros_planning
  moveit_msgs
  moveit_core
  moveit_kinematics
  geometry_msgs
  sensor_msgs
  visualization_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

# =========================
# Nodes
# =========================
add_executable(initialize_thinning src/initialize_thinning.cpp)
ament_target_dependencies(initialize_thinning ${MY_DEPENDENCIES})
target_link_libraries(initialize_thinning dxl_sbc_cpp Threads::Threads)

add_executable(initialize_harvesting src/initialize_harvesting.cpp)
ament_target_dependencies(initialize_harvesting ${MY_DEPENDENCIES} dynamixel_cpp_control std_srvs)
target_link_libraries(initialize_harvesting dxl_sbc_cpp Threads::Threads)

add_executable(zero_init src/zero_init.cpp)
ament_target_dependencies(zero_init ${MY_DEPENDENCIES})

add_executable(sub_and_execute_thinning src/sub_and_execute_thinning.cpp)
ament_target_dependencies(sub_and_execute_thinning ${MY_DEPENDENCIES})
target_link_libraries(sub_and_execute_thinning dxl_sbc_cpp Threads::Threads)

# 収穫ハンド (グリッパ + はさみの scissors/cut アクション) を使うノード
set(HARVEST_TOOL_DEPENDENCIES dynamixel_cpp_control rclcpp_action std_srvs rs00_motor_control)

add_executable(sub_and_execute_harvest src/sub_and_execute_harvest.cpp)
ament_target_dependencies(sub_and_execute_harvest ${MY_DEPENDENCIES} ${HARVEST_TOOL_DEPENDENCIES})
target_link_libraries(sub_and_execute_harvest dxl_sbc_cpp Threads::Threads)

add_executable(bottom_insert src/bottom_insert.cpp)
ament_target_dependencies(bottom_insert ${MY_DEPENDENCIES} dynamixel_cpp_control)
target_link_libraries(bottom_insert dxl_sbc_cpp Threads::Threads)

add_executable(bottom_insert_harvest src/bottom_insert_harvest.cpp)
ament_target_dependencies(bottom_insert_harvest ${MY_DEPENDENCIES} ${HARVEST_TOOL_DEPENDENCIES})
target_link_libraries(bottom_insert_harvest dxl_sbc_cpp Threads::Threads)

add_executable(thinning_node src/thinning.cpp)
ament_target_dependencies(thinning_node ${MY_DEPENDENCIES})

add_executable(get_twist_node src/get_twist.cpp)
ament_target_dependencies(get_twist_node ${MY_DEPENDENCIES})

add_executable(cartesian_path_node src/cartesian_path.cpp)
ament_target_dependencies(cartesian_path_node ${MY_DEPENDENCIES})
target_link_libraries(cartesian_path_node dxl_sbc_cpp Threads::Threads)

# =========================
# Install
# =========================
install(TARGETS
  initialize_thinning
  initialize_harvesting
  zero_init
  sub_and_execute_thinning
  sub_and_execute_harvest
  bottom_insert
  bottom_insert_harvest
  thinning_node
  get_twist_node
  cartesian_path_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()