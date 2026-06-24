#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <geometry_msgs/msg/pose.h>
#include <tf2/LinearMath/Quaternion.h>
#include <dynamixel_sdk/dynamixel_sdk.h>
#include <chrono>
#include <cmath>
#include <vector>

namespace
{
constexpr int ADDR_TORQUE_ENABLE = 64;
constexpr int ADDR_GOAL_POSITION = 116;
constexpr int ADDR_OPERATING_MODE = 11;

constexpr double PROTOCOL_VERSION = 2.0;
constexpr int BAUDRATE = 1000000;
constexpr const char * DEVICENAME = "/dev/ttyUSB0";

constexpr int DXL_ID_1 = 1;
constexpr int DXL_ID_10 = 10;

bool initDynamixels(
  const rclcpp::Logger & logger,
  dynamixel::PortHandler *& portHandler,
  dynamixel::PacketHandler *& packetHandler)
{
  portHandler = dynamixel::PortHandler::getPortHandler(DEVICENAME);
  packetHandler = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

  if (!portHandler->openPort()) {
    RCLCPP_ERROR(logger, "Failed to open Dynamixel port: %s", DEVICENAME);
    portHandler = nullptr;
    return false;
  }

  if (!portHandler->setBaudRate(BAUDRATE)) {
    RCLCPP_ERROR(logger, "Failed to set Dynamixel baudrate: %d", BAUDRATE);
    portHandler->closePort();
    portHandler = nullptr;
    return false;
  }

  for (const auto id : {DXL_ID_1, DXL_ID_10}) {
    packetHandler->write1ByteTxRx(portHandler, id, ADDR_OPERATING_MODE, 3);
    packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 1);
    RCLCPP_INFO(logger, "Initialized Dynamixel ID %d", id);
  }

  return true;
}

void writeGoalPosition(
  const rclcpp::Logger & logger,
  dynamixel::PortHandler * portHandler,
  dynamixel::PacketHandler * packetHandler,
  const int id,
  const int goal_position)
{
  packetHandler->write4ByteTxRx(
    portHandler,
    id,
    ADDR_GOAL_POSITION,
    goal_position);

  RCLCPP_INFO(logger, "Dynamixel ID %d -> Move to %d", id, goal_position);
}

void moveDynamixels(const rclcpp::Logger & logger)
{
  dynamixel::PortHandler * portHandler = nullptr;
  dynamixel::PacketHandler * packetHandler = nullptr;

  if (!initDynamixels(logger, portHandler, packetHandler)) {
    return;
  }

  writeGoalPosition(logger, portHandler, packetHandler, DXL_ID_10, 1750);
  rclcpp::sleep_for(std::chrono::seconds(1));
  writeGoalPosition(logger, portHandler, packetHandler, DXL_ID_1, 1810);

  portHandler->closePort();
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("cartesian_path_node");

  moveit::planning_interface::MoveGroupInterface move_group(node, "arm");
  move_group.setPlanningTime(10.0);
  move_group.setMaxVelocityScalingFactor(0.1);
  move_group.setMaxAccelerationScalingFactor(0.1);

  geometry_msgs::msg::Pose start_pose;
  start_pose.position.x = 0.30;
  start_pose.position.y = 0.0;
  start_pose.position.z = 0.65;

  tf2::Quaternion q;
  q.setRPY(0, M_PI_2, 0);
  start_pose.orientation.x = q.x();
  start_pose.orientation.y = q.y();
  start_pose.orientation.z = q.z();
  start_pose.orientation.w = q.w();

  RCLCPP_INFO(node->get_logger(), "Start pose: x=%.3f y=%.3f z=%.3f", start_pose.position.x, start_pose.position.y, start_pose.position.z);

  move_group.setPoseTarget(start_pose);
  moveit::planning_interface::MoveGroupInterface::Plan start_plan;
  if (move_group.plan(start_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_INFO(node->get_logger(), "Start pose plan succeeded, moving to start pose...");
    if (move_group.execute(start_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
      moveDynamixels(node->get_logger());
    } else {
      RCLCPP_WARN(node->get_logger(), "Failed to execute move to start pose. Aborting.");
      rclcpp::shutdown();
      return 1;
    }
  } else {
    RCLCPP_WARN(node->get_logger(), "Failed to plan move to start pose. Aborting.");
    rclcpp::shutdown();
    return 1;
  }

  move_group.setStartStateToCurrentState();
  std::vector<geometry_msgs::msg::Pose> waypoints;
  geometry_msgs::msg::Pose goal_pose = start_pose;
  goal_pose.position.x -= 0.15;
  waypoints.push_back(goal_pose);

  moveit_msgs::msg::RobotTrajectory trajectory;
  const double eef_step = 0.01;
  const double jump_threshold = 0.0;

  double fraction = move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
  RCLCPP_INFO(node->get_logger(), "Cartesian path computed: %.2f%%", fraction * 100.0);

  if (fraction > 0.99) {
    if (move_group.execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_INFO(node->get_logger(), "Cartesian path execution succeeded.");
    } else {
      RCLCPP_WARN(node->get_logger(), "Cartesian path execution failed.");
    }
  } else {
    RCLCPP_WARN(node->get_logger(), "Cartesian path incompletely computed; only %.2f%% achieved.", fraction * 100.0);
  }

  rclcpp::shutdown();
  return 0;
}
