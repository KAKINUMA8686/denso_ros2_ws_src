#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>

class InitializeArm : public rclcpp::Node
{
public:
  InitializeArm(const rclcpp::NodeOptions & options)
  : Node("initialize_arm", options)
  {
    RCLCPP_INFO(this->get_logger(), "Initializing arm to home position...");

    // Use a timer to initialize after node is fully constructed
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&InitializeArm::initialize_and_move, this));
  }

private:
  void initialize_and_move()
  {
    timer_->cancel();  // Cancel the timer after first execution

    // Initialize MoveGroupInterface
    move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(this->shared_from_this(), "arm");

    // Set target pose
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = 0.4;
    target_pose.position.y = 0.1;
    target_pose.position.z = 0.45;

    tf2::Quaternion q;
    q.setRPY(0, M_PI/2, 0);
    target_pose.orientation = tf2::toMsg(q);

    // Set pose target
    move_group_->setPoseTarget(target_pose);

    // Plan and execute
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    auto success = move_group_->plan(plan);

    if (success == moveit::core::MoveItErrorCode::SUCCESS) {
      move_group_->execute(plan);
      RCLCPP_INFO(this->get_logger(), "Arm initialized to home position successfully");
    } else {
      RCLCPP_ERROR(this->get_logger(), "Planning failed for home position");
    }

    // Shutdown after execution
    rclcpp::shutdown();
  }

  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<InitializeArm>(options);

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}