#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <dynamixel_sdk/dynamixel_sdk.h>

#include <chrono>
#include <string>
#include <vector>

namespace
{
constexpr int ADDR_OPERATING_MODE = 11;
constexpr int ADDR_TORQUE_ENABLE = 64;
constexpr int ADDR_GOAL_POSITION = 116;

constexpr double PROTOCOL_VERSION = 2.0;
constexpr int BAUDRATE = 1000000;

// 収穫用ハンドのモータ。差し込み前に OPEN、差し込み後に CLOSE へ動かす
constexpr int DXL_ID = 1;
constexpr int DXL_OPEN_POSITION = 1240;
constexpr int DXL_CLOSE_POSITION = 1840;

void parseCartesianOffsets(int argc, char ** argv, double & dx, double & dy, double & dz)
{
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    try {
      if (arg.rfind("--dx=", 0) == 0) {
        dx = std::stod(arg.substr(5));
      } else if (arg.rfind("--dy=", 0) == 0) {
        dy = std::stod(arg.substr(5));
      } else if (arg.rfind("--dz=", 0) == 0) {
        dz = std::stod(arg.substr(5));
      }
    } catch (const std::exception & e) {
      fprintf(stderr, "Invalid argument '%s': %s\n", arg.c_str(), e.what());
    }
  }
}
}  // namespace

// /hand_position を受け取り、sub_and_execute_thinning と同様に差し込む。
// 差し込み後にハンドのモータを閉じ、引き抜きは行わない
class HarvestNode : public rclcpp::Node
{
public:
  HarvestNode()
  : Node("sub_and_execute_harvest")
  {
    subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/hand_position", 10,
      std::bind(&HarvestNode::pointCallback, this, std::placeholders::_1)
    );

    initDynamixel();

    RCLCPP_INFO(this->get_logger(), "sub_and_execute_harvest node created.");
  }

  ~HarvestNode()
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

  void setCartesianOffsets(double dx, double dy, double dz)
  {
    cartesian_dx_ = dx;
    cartesian_dy_ = dy;
    cartesian_dz_ = dz;
  }

  void pointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(),
                "受信 -> x: %.3f, y: %.3f, z: %.3f",
                msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    planAndExecute(msg->pose);
  }

  void setFixedOrientation(geometry_msgs::msg::Pose & pose)
  {
    tf2::Quaternion q;
    q.setRPY(0, M_PI/2, 0);   // RPY → quaternion
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
  }

  void planAndExecute(const geometry_msgs::msg::Pose & target_pose)
  {
    geometry_msgs::msg::Pose fixed_target = target_pose;
    setFixedOrientation(fixed_target);

    geometry_msgs::msg::Pose approach_pose = fixed_target;
    approach_pose.position.x += cartesian_dx_;

    // 差し込む前にハンドを開いておく
    if (!writeGoalPosition(DXL_OPEN_POSITION)) {
      RCLCPP_WARN(this->get_logger(), "Failed to open the hand. Abort.");
      return;
    }

    const auto current_pose = move_group_->getCurrentPose().pose;
    RCLCPP_INFO(
      this->get_logger(),
      "Stage 1: approach from (%.3f, %.3f, %.3f) to (%.3f, %.3f, %.3f)",
      current_pose.position.x, current_pose.position.y, current_pose.position.z,
      approach_pose.position.x, approach_pose.position.y, approach_pose.position.z);
    if (!moveToPose(approach_pose, "approach position")) {
      return;
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Stage 2: insert from (%.3f, %.3f, %.3f) to (%.3f, %.3f, %.3f)",
      approach_pose.position.x, approach_pose.position.y, approach_pose.position.z,
      fixed_target.position.x, fixed_target.position.y, fixed_target.position.z);
    if (!executeCartesianPath(fixed_target, "insert to target")) {
      return;
    }

    // 差し込んだらハンドを閉じる。引き抜きはしない
    RCLCPP_INFO(this->get_logger(), "Stage 3: close the hand (%d -> %d)",
                DXL_OPEN_POSITION, DXL_CLOSE_POSITION);
    writeGoalPosition(DXL_CLOSE_POSITION);
  }

  bool moveToPose(const geometry_msgs::msg::Pose & pose, const std::string & action)
  {
    move_group_->setStartStateToCurrentState();
    move_group_->clearPoseTargets();
    move_group_->setPoseTarget(pose);
    move_group_->setGoalPositionTolerance(0.003);
    move_group_->setGoalOrientationTolerance(0.003);

    RCLCPP_INFO(this->get_logger(), "%s target pose = x: %.3f y: %.3f z: %.3f, ox: %.6f oy: %.6f oz: %.6f ow: %.6f",
                action.c_str(),
                pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
      if (move_group_->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(this->get_logger(), "%s succeeded.", action.c_str());
        return true;
      }
      RCLCPP_WARN(this->get_logger(), "%s execution failed.", action.c_str());
      return false;
    }
    RCLCPP_WARN(this->get_logger(), "%s planning failed.", action.c_str());
    return false;
  }

  bool executeCartesianPath(const geometry_msgs::msg::Pose & goal_pose, const std::string & action)
  {
    move_group_->setStartStateToCurrentState();
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(goal_pose);

    moveit_msgs::msg::RobotTrajectory trajectory;
    const double eef_step = 0.01;
    const double jump_threshold = 0.0;

    double fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
    RCLCPP_INFO(this->get_logger(), "Cartesian path computed for %s: %.2f%% (dx=%.3f dy=%.3f dz=%.3f)", action.c_str(), fraction * 100.0, cartesian_dx_, cartesian_dy_, cartesian_dz_);

    if (fraction > 0.85) {
      if (move_group_->execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(this->get_logger(), "%s execution succeeded.", action.c_str());
        return true;
      }
      RCLCPP_WARN(this->get_logger(), "%s execution failed.", action.c_str());
      return false;
    }

    RCLCPP_WARN(this->get_logger(), "%s was only computed to %.2f%%.", action.c_str(), fraction * 100.0);
    return false;
  }

private:
  void initDynamixel()
  {
    const std::vector<std::string> candidate_ports = {
      "/dev/ttyUSB1",
      "/dev/ttyUSB0"
    };

    packetHandler_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    bool connected = false;

    for (const auto & port_name : candidate_ports)
    {
      portHandler_ = dynamixel::PortHandler::getPortHandler(port_name.c_str());

      if (!portHandler_->openPort()) {
        RCLCPP_WARN(this->get_logger(),
                    "Failed to open %s",
                    port_name.c_str());
        continue;
      }

      if (!portHandler_->setBaudRate(BAUDRATE)) {
        RCLCPP_WARN(this->get_logger(),
                    "Failed to set baudrate on %s",
                    port_name.c_str());
        portHandler_->closePort();
        continue;
      }

      RCLCPP_INFO(this->get_logger(),
                  "Connected to Dynamixel on %s",
                  port_name.c_str());

      connected = true;
      break;
    }

    if (!connected) {
      RCLCPP_ERROR(this->get_logger(),
                  "Could not open either /dev/ttyUSB0 or /dev/ttyUSB1");
      portHandler_ = nullptr;
      return;
    }

    // 位置制御モードに切り替えてトルクON（モード変更はトルクOFF中のみ有効）
    if (!write1Byte(ADDR_TORQUE_ENABLE, 0) ||
        !write1Byte(ADDR_OPERATING_MODE, 3) ||
        !write1Byte(ADDR_TORQUE_ENABLE, 1))
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize Dynamixel ID %d", DXL_ID);
      portHandler_->closePort();
      portHandler_ = nullptr;
      return;
    }
    RCLCPP_INFO(this->get_logger(), "Initialized Dynamixel ID %d", DXL_ID);
  }

  bool write1Byte(uint16_t addr, uint8_t value)
  {
    uint8_t dxl_error = 0;
    const int result = packetHandler_->write1ByteTxRx(portHandler_, DXL_ID, addr, value, &dxl_error);
    return checkResult(result, dxl_error, addr);
  }

  bool writeGoalPosition(int goal_position)
  {
    if (portHandler_ == nullptr) {
      RCLCPP_WARN(this->get_logger(), "Dynamixel port is not ready.");
      return false;
    }

    uint8_t dxl_error = 0;
    const int result = packetHandler_->write4ByteTxRx(
      portHandler_, DXL_ID, ADDR_GOAL_POSITION, goal_position, &dxl_error);
    if (!checkResult(result, dxl_error, ADDR_GOAL_POSITION)) {
      return false;
    }
    RCLCPP_INFO(this->get_logger(), "Dynamixel ID %d -> Move to %d", DXL_ID, goal_position);
    return true;
  }

  bool checkResult(int result, uint8_t dxl_error, uint16_t addr)
  {
    if (result != COMM_SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "Dynamixel ID %d addr %d: %s",
                   DXL_ID, addr, packetHandler_->getTxRxResult(result));
      return false;
    }
    if (dxl_error != 0) {
      RCLCPP_ERROR(this->get_logger(), "Dynamixel ID %d addr %d: %s",
                   DXL_ID, addr, packetHandler_->getRxPacketError(dxl_error));
      return false;
    }
    return true;
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  dynamixel::PortHandler * portHandler_ = nullptr;
  dynamixel::PacketHandler * packetHandler_ = nullptr;
  double cartesian_dx_ = -0.14;
  double cartesian_dy_ = 0.0;
  double cartesian_dz_ = 0.0;
};

int main(int argc, char** argv)
{
  double dx = -0.1;
  double dy = 0.0;
  double dz = 0.0;
  parseCartesianOffsets(argc, argv, dx, dy, dz);

  rclcpp::init(argc, argv);

  auto node = std::make_shared<HarvestNode>();
  node->initMoveGroup();
  node->setCartesianOffsets(dx, dy, dz);

  RCLCPP_INFO(node->get_logger(), "Cartesian offset: dx=%.3f dy=%.3f dz=%.3f", dx, dy, dz);
  RCLCPP_INFO(node->get_logger(), "Waiting for /hand_position ...");

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
