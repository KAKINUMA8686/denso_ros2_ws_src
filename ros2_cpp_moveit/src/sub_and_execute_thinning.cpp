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
constexpr int ADDR_TORQUE_ENABLE = 64;
constexpr int ADDR_GOAL_POSITION = 116;
constexpr int ADDR_OPERATING_MODE = 11;

constexpr double PROTOCOL_VERSION = 2.0;
constexpr int BAUDRATE = 1000000;
// constexpr const char * DEVICENAME = "/dev/ttyUSB1";

constexpr int DXL_ID_1 = 1;
constexpr int DXL_ID_10 = 10;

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
}  // namespace

class MoveItWithSubscriber : public rclcpp::Node
{
public:
  MoveItWithSubscriber()
  : Node("sub_and_execute_thinning")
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

  void setCartesianOffsets(double dx, double dy, double dz)
  {
    cartesian_dx_ = dx;
    cartesian_dy_ = dy;
    cartesian_dz_ = dz;
  }

  void pointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    target_x_ = msg->pose.position.x;
    target_y_ = msg->pose.position.y;
    target_z_ = msg->pose.position.z;
    RCLCPP_INFO(this->get_logger(),
                "受信 -> x: %.3f, y: %.3f, z: %.3f",
                target_x_, target_y_, target_z_);

    geometry_msgs::msg::Pose target_pose = msg->pose;
    setFixedOrientation(target_pose);
    RCLCPP_INFO(this->get_logger(), "fixed target orientation = x: %.6f y: %.6f z: %.6f w: %.6f",
                target_pose.orientation.x,
                target_pose.orientation.y,
                target_pose.orientation.z,
                target_pose.orientation.w);
    planAndExecute(target_pose);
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

    moveDynamixelsAfterArmMotion();

    RCLCPP_INFO(
      this->get_logger(),
      "Stage 3: retract from (%.3f, %.3f, %.3f) to (%.3f, %.3f, %.3f)",
      fixed_target.position.x, fixed_target.position.y, fixed_target.position.z,
      approach_pose.position.x, approach_pose.position.y, approach_pose.position.z);
    if (!executeCartesianPath(approach_pose, "retract to approach")) {
      return;
    }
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

  void moveCartesianByOffset(const geometry_msgs::msg::Pose & start_pose)
  {
    move_group_->setStartStateToCurrentState();
    std::vector<geometry_msgs::msg::Pose> waypoints;
    geometry_msgs::msg::Pose goal_pose = start_pose;
    goal_pose.position.x += cartesian_dx_;
    goal_pose.position.y += cartesian_dy_;
    goal_pose.position.z += cartesian_dz_;
    setFixedOrientation(goal_pose);
    waypoints.push_back(goal_pose);

    moveit_msgs::msg::RobotTrajectory trajectory;
    const double eef_step = 0.01;
    const double jump_threshold = 0.0;

    double fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
    RCLCPP_INFO(this->get_logger(), "Cartesian path computed: %.2f%% (dx=%.3f dy=%.3f dz=%.3f)", fraction * 100.0, cartesian_dx_, cartesian_dy_, cartesian_dz_);

    if (fraction > 0.85) {
      if (move_group_->execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(this->get_logger(), "Cartesian path execution succeeded.");
      } else {
        RCLCPP_WARN(this->get_logger(), "Cartesian path execution failed.");
      }
    } else {
      RCLCPP_WARN(this->get_logger(), "Cartesian path incompletely computed; only %.2f%% achieved.", fraction * 100.0);
    }
  }

private:
  // void initDynamixels()
  // {
  //   portHandler_ = dynamixel::PortHandler::getPortHandler(DEVICENAME);
  //   packetHandler_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

  //   if (!portHandler_->openPort()) {
  //     RCLCPP_ERROR(this->get_logger(), "Failed to open Dynamixel port: %s", DEVICENAME);
  //     portHandler_ = nullptr;
  //     return;
  //   }

  //   if (!portHandler_->setBaudRate(BAUDRATE)) {
  //     RCLCPP_ERROR(this->get_logger(), "Failed to set Dynamixel baudrate: %d", BAUDRATE);
  //     portHandler_->closePort();
  //     portHandler_ = nullptr;
  //     return;
  //   }

  //   for (const auto id : {DXL_ID_1, DXL_ID_10}) {
  //     packetHandler_->write1ByteTxRx(portHandler_, id, ADDR_OPERATING_MODE, 3);
  //     packetHandler_->write1ByteTxRx(portHandler_, id, ADDR_TORQUE_ENABLE, 1);
  //     RCLCPP_INFO(this->get_logger(), "Initialized Dynamixel ID %d", id);
  //   }
  // }
  void initDynamixels()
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

    for (const auto id : {DXL_ID_1, DXL_ID_10}) {
      packetHandler_->write1ByteTxRx(portHandler_, id,
                                    ADDR_OPERATING_MODE, 3);
      packetHandler_->write1ByteTxRx(portHandler_, id,
                                    ADDR_TORQUE_ENABLE, 1);

      RCLCPP_INFO(this->get_logger(),
                  "Initialized Dynamixel ID %d",
                  id);
    }
  }

  void moveDynamixelsAfterArmMotion()
  {
    if (portHandler_ == nullptr) {
      RCLCPP_WARN(this->get_logger(), "Dynamixel port is not ready.");
      return;
    }

    const int id10_goal_position = 1750;
    const int id1_goal_position = 1810;

    writeGoalPosition(this->get_logger(), portHandler_, packetHandler_, DXL_ID_10, id10_goal_position);
    rclcpp::sleep_for(std::chrono::seconds(1));
    writeGoalPosition(this->get_logger(), portHandler_, packetHandler_, DXL_ID_1, id1_goal_position);
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  dynamixel::PortHandler * portHandler_ = nullptr;
  dynamixel::PacketHandler * packetHandler_ = nullptr;
  double target_x_, target_y_, target_z_;
  double cartesian_dx_ = -0.14;
  double cartesian_dy_ = 0.0;
  double cartesian_dz_ = 0.0;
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
  double dx = -0.1;
  double dy = 0.0;
  double dz = 0.0;
  parseCartesianOffsets(argc, argv, dx, dy, dz);

  rclcpp::init(argc, argv);

  auto node = std::make_shared<MoveItWithSubscriber>();
  node->initMoveGroup();
  node->setCartesianOffsets(dx, dy, dz);

  RCLCPP_INFO(node->get_logger(), "Cartesian offset: dx=%.3f dy=%.3f dz=%.3f", dx, dy, dz);
  RCLCPP_INFO(node->get_logger(), "Waiting for /hand_position ...");

  rclcpp::spin(node);  // ← 無限に待ち続ける

  rclcpp::shutdown();
  return 0;
}
