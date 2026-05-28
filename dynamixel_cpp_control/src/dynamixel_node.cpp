#include <rclcpp/rclcpp.hpp>
#include <dynamixel_sdk/dynamixel_sdk.h>

#define ADDR_TORQUE_ENABLE 64
#define ADDR_GOAL_POSITION 116
#define ADDR_OPERATING_MODE 11

#define PROTOCOL_VERSION 2.0
#define DXL_ID 1
#define BAUDRATE 1000000
#define DEVICENAME "/dev/ttyUSB0"

class DynamixelNode : public rclcpp::Node
{
public:
  DynamixelNode() : Node("dynamixel_cpp_node")
  {
    RCLCPP_INFO(this->get_logger(), "Starting Dynamixel Node");

    portHandler_ = dynamixel::PortHandler::getPortHandler(DEVICENAME);
    packetHandler_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    portHandler_->openPort();
    portHandler_->setBaudRate(BAUDRATE);

    // モードを位置制御に
    packetHandler_->write1ByteTxRx(portHandler_, DXL_ID, ADDR_OPERATING_MODE, 3);

    // トルクON
    packetHandler_->write1ByteTxRx(portHandler_, DXL_ID, ADDR_TORQUE_ENABLE, 1);

    // タイマーで動かす
    timer_ = this->create_wall_timer(
      std::chrono::seconds(2),
      std::bind(&DynamixelNode::move_motor, this));
  }

private:
  void move_motor()
  {
    static bool toggle = false;
    int goal_position = toggle ? 1024 : 3072;

    packetHandler_->write4ByteTxRx(
      portHandler_, DXL_ID,
      ADDR_GOAL_POSITION,
      goal_position);

    RCLCPP_INFO(this->get_logger(), "Move to %d", goal_position);

    toggle = !toggle;
  }

  rclcpp::TimerBase::SharedPtr timer_;
  dynamixel::PortHandler *portHandler_;
  dynamixel::PacketHandler *packetHandler_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynamixelNode>());
  rclcpp::shutdown();
  return 0;
}