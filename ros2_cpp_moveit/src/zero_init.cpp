#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

#include <string>
#include <vector>

// アームの全関節を 0 rad に動かす（位置確認用）。Dynamixel には一切指令を出さない
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("zero_init");

  moveit::planning_interface::MoveGroupInterface move_group(node, "arm");

  RCLCPP_INFO(node->get_logger(), "MoveIt2 Node started.");

  const std::vector<std::string> & joint_names = move_group.getJointNames();
  const std::vector<double> zero_joints(joint_names.size(), 0.0);
  for (const auto & name : joint_names) {
    RCLCPP_INFO(node->get_logger(), "  %s -> 0.0", name.c_str());
  }
  move_group.setJointValueTarget(zero_joints);

  // 計画
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

  if (success)
  {
    RCLCPP_INFO(node->get_logger(), "Planning successful, executing MoveIt plan...");
    const auto execute_result = move_group.execute(plan);
    if (execute_result != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_WARN(node->get_logger(), "Execution failed!");
    }
  }
  else
  {
    RCLCPP_WARN(node->get_logger(), "Planning failed!");
  }

  rclcpp::shutdown();
  return 0;
}
