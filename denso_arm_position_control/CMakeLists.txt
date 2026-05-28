cmake_minimum_required(VERSION 3.8)
project(denso_arm_position_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(denso_robot_core_interfaces REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(arm_position_control_node src/arm_position_control_node.cpp)
ament_target_dependencies(arm_position_control_node rclcpp geometry_msgs moveit_core moveit_ros_planning_interface denso_robot_core_interfaces)

add_executable(initialize_arm src/initialize.cpp)
ament_target_dependencies(initialize_arm rclcpp geometry_msgs moveit_core moveit_ros_planning_interface denso_robot_core_interfaces tf2_geometry_msgs)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  arm_position_control_node
  initialize_arm
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
