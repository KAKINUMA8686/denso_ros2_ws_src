#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include <cmath>
#include <memory>
#include <string>

class ThinningApproach : public rclcpp::Node
{
public:
  ThinningApproach()
  : Node("thinning_node")
  {
    subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/hand_position", 10,
      std::bind(&ThinningApproach::targetCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Thinning node created. Waiting for /hand_position ...");
  }

  void initMoveGroup()
  {
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
      shared_from_this(), "arm");
    move_group_->setPlanningTime(10.0);
    move_group_->setMaxVelocityScalingFactor(0.1);
    move_group_->setMaxAccelerationScalingFactor(0.1);
  }

private:
  void targetCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (is_executing_) {
      RCLCPP_WARN(this->get_logger(), "Already executing. Ignoring this target.");
      return;
    }

    is_executing_ = true;

    geometry_msgs::msg::Pose approach_pose = msg->pose;
    approach_pose.position.x -= approach_offset_x_;
    setApproachOrientation(approach_pose);

    RCLCPP_INFO(
      this->get_logger(),
      "Target received: x=%.3f y=%.3f z=%.3f -> approach: x=%.3f y=%.3f z=%.3f",
      msg->pose.position.x, msg->pose.position.y, msg->pose.position.z,
      approach_pose.position.x, approach_pose.position.y, approach_pose.position.z);

    moveToApproachPose(approach_pose);
    is_executing_ = false;
  }

  void setApproachOrientation(geometry_msgs::msg::Pose & pose)
  {
    tf2::Quaternion q;
    q.setRPY(0, M_PI / 2, 0);
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
  }

  bool moveToApproachPose(const geometry_msgs::msg::Pose & approach_pose)
  {
    if (!move_group_) {
      RCLCPP_ERROR(this->get_logger(), "MoveGroupInterface is not initialized.");
      return false;
    }

    move_group_->setStartStateToCurrentState();
    move_group_->clearPoseTargets();
    move_group_->setPoseTarget(approach_pose);
    move_group_->setGoalPositionTolerance(0.001);
    move_group_->setGoalOrientationTolerance(0.001);

    RCLCPP_INFO(
      this->get_logger(),
      "Approach pose: x=%.3f y=%.3f z=%.3f, ox=%.6f oy=%.6f oz=%.6f ow=%.6f",
      approach_pose.position.x, approach_pose.position.y, approach_pose.position.z,
      approach_pose.orientation.x, approach_pose.orientation.y,
      approach_pose.orientation.z, approach_pose.orientation.w);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (move_group_->plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_WARN(this->get_logger(), "Planning to approach pose failed.");
      return false;
    }

    if (move_group_->execute(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_WARN(this->get_logger(), "Execution to approach pose failed.");
      return false;
    }

    RCLCPP_INFO(this->get_logger(), "Approach pose reached.");
    return true;
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  const double approach_offset_x_ = 0.07;
  bool is_executing_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ThinningApproach>();
  node->initMoveGroup();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
