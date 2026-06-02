#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <dynamixel_sdk/dynamixel_sdk.h>

#include <chrono>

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
}  // namespace

class MoveItWithSubscriber : public rclcpp::Node
{
public:
  MoveItWithSubscriber()
  : Node("sub_and_execute")
  {
    target_x_ = 0.0;
    target_y_ = 0.0;
    target_z_ = 0.6;

    subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/hand_position", 10,
      std::bind(&MoveItWithSubscriber::pointCallback, this, std::placeholders::_1)
    );

    initDynamixels();

    RCLCPP_INFO(this->get_logger(), "MoveIt Node with subscriber created.");
  }

  ~MoveItWithSubscriber()
  {
    if (portHandler_ != nullptr) {
      portHandler_->closePort();
    }
  }

  void initMoveGroup()
  {
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), "arm");
  }

  void pointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    target_x_ = msg->pose.position.x;
    target_y_ = msg->pose.position.y;
    target_z_ = msg->pose.position.z;
    RCLCPP_INFO(this->get_logger(),
                "受信 -> x: %.3f, y: %.3f, z: %.3f",
                target_x_, target_y_, target_z_);
    planAndExecute();
  }

  void planAndExecute()
  {
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = target_x_;
    target_pose.position.y = target_y_;
    target_pose.position.z = target_z_;
    tf2::Quaternion q;
    q.setRPY(0, M_PI/2, 0);   // RPY → quaternion

    target_pose.orientation.x = q.x();
    target_pose.orientation.y = q.y();
    target_pose.orientation.z = q.z();
    target_pose.orientation.w = q.w();

    move_group_->setPoseTarget(target_pose);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool success = (move_group_->plan(plan) ==
                    moveit::core::MoveItErrorCode::SUCCESS);

    if (success)
    {
      RCLCPP_INFO(this->get_logger(), "Planning successful, executing...");
      const auto execute_result = move_group_->execute(plan);
      if (execute_result == moveit::core::MoveItErrorCode::SUCCESS) {
        moveDynamixelsAfterArmMotion();
      } else {
        RCLCPP_WARN(this->get_logger(), "Execution failed; Dynamixels will not move.");
      }
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Planning failed!");
    }
  }

private:
  void initDynamixels()
  {
    portHandler_ = dynamixel::PortHandler::getPortHandler(DEVICENAME);
    packetHandler_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    if (!portHandler_->openPort()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open Dynamixel port: %s", DEVICENAME);
      portHandler_ = nullptr;
      return;
    }

    if (!portHandler_->setBaudRate(BAUDRATE)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to set Dynamixel baudrate: %d", BAUDRATE);
      portHandler_->closePort();
      portHandler_ = nullptr;
      return;
    }

    for (const auto id : {DXL_ID_1, DXL_ID_10}) {
      packetHandler_->write1ByteTxRx(portHandler_, id, ADDR_OPERATING_MODE, 3);
      packetHandler_->write1ByteTxRx(portHandler_, id, ADDR_TORQUE_ENABLE, 1);
      RCLCPP_INFO(this->get_logger(), "Initialized Dynamixel ID %d", id);
    }
  }

  void moveDynamixelsAfterArmMotion()
  {
    if (portHandler_ == nullptr) {
      RCLCPP_WARN(this->get_logger(), "Dynamixel port is not ready.");
      return;
    }

    const int id10_goal_position = 1750;
    const int id1_goal_position = 4095;

    writeGoalPosition(DXL_ID_10, id10_goal_position);
    rclcpp::sleep_for(std::chrono::seconds(1));
    writeGoalPosition(DXL_ID_1, id1_goal_position);
  }

  void writeGoalPosition(const int id, const int goal_position)
  {
    packetHandler_->write4ByteTxRx(
      portHandler_,
      id,
      ADDR_GOAL_POSITION,
      goal_position);

    RCLCPP_INFO(this->get_logger(), "Dynamixel ID %d -> Move to %d", id, goal_position);
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  dynamixel::PortHandler * portHandler_ = nullptr;
  dynamixel::PacketHandler * packetHandler_ = nullptr;
  double target_x_, target_y_, target_z_;
};

// int main(int argc, char** argv)
// {
//   rclcpp::init(argc, argv);

//   auto node = std::make_shared<MoveItWithSubscriber>();

//   // shared_from_this() が使えるように、この時点で MoveGroupInterface を初期化
//   node->initMoveGroup();

//   rclcpp::Rate rate(10);
//   RCLCPP_INFO(node->get_logger(), "Waiting for /target_position ...");

//   for (int i = 0; i < 50; i++)
//   {
//     rclcpp::spin_some(node);
//     rate.sleep();
//   }

//   node->planAndExecute();
//   rclcpp::shutdown();
//   return 0;
// }
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<MoveItWithSubscriber>();
  node->initMoveGroup();

  RCLCPP_INFO(node->get_logger(), "Waiting for /hand_position ...");

  rclcpp::spin(node);  // ← 無限に待ち続ける

  rclcpp::shutdown();
  return 0;
}
