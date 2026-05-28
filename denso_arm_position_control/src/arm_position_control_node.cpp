#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <memory>

class ArmPositionControl
  : public rclcpp::Node
{
public:
  ArmPositionControl(const rclcpp::NodeOptions & options)
  : Node("arm_position_control", options),
    move_group_(nullptr),
    initialized_(false),
    init_attempted_(false)
  {
    RCLCPP_INFO(this->get_logger(), "Initializing arm position control node...");

    subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/position", 10,
      std::bind(&ArmPositionControl::position_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Subscription created.");
  }

private:
  bool initialize_move_group()
  {
    if (initialized_) return true;
    if (init_attempted_) return false;

    init_attempted_ = true;

    try {
      RCLCPP_INFO(this->get_logger(), "Initializing MoveGroupInterface...");

      move_group_ =
        std::make_unique<moveit::planning_interface::MoveGroupInterface>(
        this->shared_from_this(),
        "arm"
      );

      initialized_ = true;
      RCLCPP_INFO(this->get_logger(), "MoveGroup initialized successfully!");
      return true;

    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(),
        "Failed to initialize MoveGroup: %s", e.what());
      return false;
    }
  }

  void position_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (!initialized_) {
      if (!initialize_move_group()) {
        RCLCPP_ERROR(this->get_logger(),
          "MoveGroup initialization failed.");
        return;
      }
    }

    RCLCPP_INFO(this->get_logger(),
      "Received position: x=%.2f, y=%.2f, z=%.2f",
      msg->pose.position.x,
      msg->pose.position.y,
      msg->pose.position.z);

    try {
      move_group_->setPoseTarget(msg->pose);

      moveit::planning_interface::MoveGroupInterface::Plan plan;
      auto success = move_group_->plan(plan);

      if (success == moveit::core::MoveItErrorCode::SUCCESS) {
        move_group_->execute(plan);
        RCLCPP_INFO(this->get_logger(), "Execution successful");
      } else {
        RCLCPP_ERROR(this->get_logger(), "Planning failed");
      }

    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(),
        "Error during planning/execution: %s", e.what());
    }
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  bool initialized_;
  bool init_attempted_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<ArmPositionControl>(options);

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}