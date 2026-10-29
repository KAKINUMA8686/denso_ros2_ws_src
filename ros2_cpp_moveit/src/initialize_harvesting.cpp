#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <tf2/LinearMath/Quaternion.h>
#include <dynamixel_sdk/dynamixel_sdk.h>

#include <chrono>
#include <string>

namespace
{
constexpr int ADDR_TORQUE_ENABLE = 64;
constexpr int ADDR_GOAL_POSITION = 116;
constexpr int ADDR_OPERATING_MODE = 11;

constexpr double PROTOCOL_VERSION = 2.0;
constexpr int BAUDRATE = 1000000;
constexpr const char * DEVICENAME = "/dev/ttyUSB1";

constexpr int DXL_ID_1 = 1;
constexpr int DXL_ID_10 = 10;

// bool initDynamixels(
//   const rclcpp::Logger & logger,
//   dynamixel::PortHandler *& portHandler,
//   dynamixel::PacketHandler *& packetHandler)
// {
//   portHandler = dynamixel::PortHandler::getPortHandler(DEVICENAME);
//   packetHandler = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

//   if (!portHandler->openPort()) {
//     RCLCPP_ERROR(logger, "Failed to open Dynamixel port: %s", DEVICENAME);
//     portHandler = nullptr;
//     return false;
//   }

//   if (!portHandler->setBaudRate(BAUDRATE)) {
//     RCLCPP_ERROR(logger, "Failed to set Dynamixel baudrate: %d", BAUDRATE);
//     portHandler->closePort();
//     portHandler = nullptr;
//     return false;
//   }

//   for (const auto id : {DXL_ID_1, DXL_ID_10}) {
//     packetHandler->write1ByteTxRx(portHandler, id, ADDR_OPERATING_MODE, 3);
//     packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 1);
//     RCLCPP_INFO(logger, "Initialized Dynamixel ID %d", id);
//   }

//   return true;
// }

bool initDynamixels(
    const rclcpp::Logger & logger,
    dynamixel::PortHandler *& portHandler,
    dynamixel::PacketHandler *& packetHandler)
{
    packetHandler = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    std::vector<std::string> ports = {
        "/dev/ttyUSB1",
        "/dev/ttyUSB0"
    };

    for (const auto &port_name : ports)
    {
        portHandler = dynamixel::PortHandler::getPortHandler(port_name.c_str());

        if (!portHandler->openPort()) {
            RCLCPP_WARN(logger, "Failed to open %s", port_name.c_str());
            continue;
        }

        if (!portHandler->setBaudRate(BAUDRATE)) {
            RCLCPP_WARN(logger, "Failed to set baudrate on %s", port_name.c_str());
            portHandler->closePort();
            continue;
        }

        RCLCPP_INFO(logger, "Connected to %s", port_name.c_str());

        for (const auto id : {DXL_ID_1, DXL_ID_10}) {
            packetHandler->write1ByteTxRx(portHandler, id, ADDR_OPERATING_MODE, 3);
            packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 1);
        }

        return true;
    }

    portHandler = nullptr;
    RCLCPP_ERROR(logger, "Could not open /dev/ttyUSB0 or /dev/ttyUSB1");
    return false;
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

void parseTargetPosition(int argc, char ** argv, double & x, double & y, double & z)
{
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    try {
      if (arg.rfind("--x=", 0) == 0) {
        x = std::stod(arg.substr(4));
      } else if (arg.rfind("--y=", 0) == 0) {
        y = std::stod(arg.substr(4));
      } else if (arg.rfind("--z=", 0) == 0) {
        z = std::stod(arg.substr(4));
      }
    } catch (const std::exception & e) {
      fprintf(stderr, "Invalid argument '%s': %s\n", arg.c_str(), e.what());
    }
  }
}

void moveDynamixelsForInitialize(const rclcpp::Logger & logger)
{
  dynamixel::PortHandler * portHandler = nullptr;
  dynamixel::PacketHandler * packetHandler = nullptr;

  if (!initDynamixels(logger, portHandler, packetHandler)) {
    return;
  }

  writeGoalPosition(logger, portHandler, packetHandler, DXL_ID_10, 2550);
  rclcpp::sleep_for(std::chrono::seconds(1));
  writeGoalPosition(logger, portHandler, packetHandler, DXL_ID_1, 1240);

  portHandler->closePort();
}
}  // namespace

int main(int argc, char** argv)
{
  double target_x = 0.25;
  double target_y = 0.0;
  double target_z = 0.65;
  parseTargetPosition(argc, argv, target_x, target_y, target_z);

  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("initialize_harvesting");

  // MoveGroupInterfaceの作成（panda_armグループ）
  moveit::planning_interface::MoveGroupInterface move_group(node, "arm");

  RCLCPP_INFO(node->get_logger(), "MoveIt2 Node started.");

  // 現在位置を表示
  // auto current_pose = move_group.getCurrentPose();
  // RCLCPP_INFO(node->get_logger(), "Current pose: [%.3f, %.3f, %.3f]",
  //             current_pose.pose.position.x,
  //             current_pose.pose.position.y,
  //             current_pose.pose.position.z);

  // 目標位置を設定
  geometry_msgs::msg::Pose target_pose;
  target_pose.position.x = target_x;
  target_pose.position.y = target_y;
  target_pose.position.z = target_z;

  tf2::Quaternion q;
  q.setRPY(0, M_PI/2, 0);   // RPY → quaternion

  target_pose.orientation.x = q.x();
  target_pose.orientation.y = q.y();
  target_pose.orientation.z = q.z();
  target_pose.orientation.w = q.w();

  RCLCPP_INFO(node->get_logger(),
              "Target Pose:\n"
              "  Position: [x=%.3f, y=%.3f, z=%.3f]\n"
              "  Orientation(quat): [x=%.4f, y=%.4f, z=%.4f, w=%.4f]",
              target_pose.position.x,
              target_pose.position.y,
              target_pose.position.z,
              target_pose.orientation.x,
              target_pose.orientation.y,
              target_pose.orientation.z,
              target_pose.orientation.w);
  move_group.setPoseTarget(target_pose);

  // 計画
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

  if (success)
  {
    RCLCPP_INFO(node->get_logger(), "Planning successful, moving Dynamixels...");
    moveDynamixelsForInitialize(node->get_logger());

    RCLCPP_INFO(node->get_logger(), "Executing MoveIt plan...");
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
