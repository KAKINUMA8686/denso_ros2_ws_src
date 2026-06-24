cmake_minimum_required(VERSION 3.8)
project(ros2_cpp_moveit)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_kinematics REQUIRED)
find_package(Threads REQUIRED)

include_directories(
  ${CMAKE_SOURCE_DIR}/../DynamixelSDK/c++/include
)

link_directories(
  ${CMAKE_SOURCE_DIR}/../DynamixelSDK/c++/build/linux_sbc
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


set(MY_DEPENDENCIES
  rclcpp
  moveit_ros_planning_interface
  moveit_ros_planning
  moveit_msgs
  moveit_core
  moveit_kinematics
  geometry_msgs
  tf2
  tf2_geometry_msgs
  Threads
)

add_executable(initialize_node src/initialize.cpp)
ament_target_dependencies(initialize_node ${MY_DEPENDENCIES})
target_link_libraries(initialize_node dxl_sbc_cpp)

add_executable(sub_and_execute src/sub_and_execute.cpp)
ament_target_dependencies(sub_and_execute ${MY_DEPENDENCIES})
target_link_libraries(sub_and_execute dxl_sbc_cpp)

add_executable(get_twist_node src/get_twist.cpp)
ament_target_dependencies(get_twist_node ${MY_DEPENDENCIES})

add_executable(cartesian_path_node src/cartesian_path.cpp)
ament_target_dependencies(cartesian_path_node ${MY_DEPENDENCIES})
target_link_libraries(cartesian_path_node dxl_sbc_cpp)

install(TARGETS
  initialize_node
  sub_and_execute
  get_twist_node
  cartesian_path_node
  DESTINATION lib/${PROJECT_NAME}
)

# # --- Install launch files ---
# install(DIRECTORY launch
#   DESTINATION share/${PROJECT_NAME}/
# )

# --- Package export ---
ament_package()
