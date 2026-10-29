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

# =========================
# Dynamixel SDK
# =========================
set(DXL_SDK_DIR ${CMAKE_SOURCE_DIR}/../DynamixelSDK/c++)

set(DXL_LIB_DIR ${DXL_SDK_DIR}/build/linux_sbc)

include_directories(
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
ament_target_dependencies(initialize_harvesting ${MY_DEPENDENCIES})
target_link_libraries(initialize_harvesting dxl_sbc_cpp Threads::Threads)

add_executable(sub_and_execute_thinning src/sub_and_execute_thinning.cpp)
ament_target_dependencies(sub_and_execute_thinning ${MY_DEPENDENCIES})
target_link_libraries(sub_and_execute_thinning dxl_sbc_cpp Threads::Threads)

add_executable(sub_and_execute_harvest src/sub_and_execute_harvest.cpp)
ament_target_dependencies(sub_and_execute_harvest ${MY_DEPENDENCIES})
target_link_libraries(sub_and_execute_harvest dxl_sbc_cpp Threads::Threads)

add_executable(bottom_insert src/bottom_insert.cpp)
ament_target_dependencies(bottom_insert ${MY_DEPENDENCIES})
target_link_libraries(bottom_insert dxl_sbc_cpp Threads::Threads)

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
  sub_and_execute_thinning
  sub_and_execute_harvest
  bottom_insert
  thinning_node
  get_twist_node
  cartesian_path_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()