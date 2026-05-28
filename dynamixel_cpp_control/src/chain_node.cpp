#include <rclcpp/rclcpp.hpp>
#include <dynamixel_sdk/dynamixel_sdk.h>

#define ADDR_TORQUE_ENABLE 64
#define ADDR_GOAL_POSITION 116
#define ADDR_OPERATING_MODE 11

#define PROTOCOL_VERSION 2.0
#define BAUDRATE 1000000
#define DEVICENAME "/dev/ttyUSB0"

// ここに複数ID
std::vector<int> DXL_IDS = {1, 10};

class DynamixelNode : public rclcpp::Node
{
public:
  DynamixelNode() : Node("chain_node")
  {
    RCLCPP_INFO(this->get_logger(), "Starting Dynamixel Node");

    portHandler_ = dynamixel::PortHandler::getPortHandler(DEVICENAME);
    packetHandler_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    portHandler_->openPort();
    portHandler_->setBaudRate(BAUDRATE);

    // 全モータ初期化
    for (auto id : DXL_IDS) {
      // 位置制御モード
      packetHandler_->write1ByteTxRx(portHandler_, id, ADDR_OPERATING_MODE, 3);

      // トルクON
      packetHandler_->write1ByteTxRx(portHandler_, id, ADDR_TORQUE_ENABLE, 1);

      RCLCPP_INFO(this->get_logger(), "Initialized ID %d", id);
    }

    timer_ = this->create_wall_timer(
      std::chrono::seconds(2),
      std::bind(&DynamixelNode::move_motor, this));
  }

private:
  void move_motor()
  {
    static bool toggle = false;
    int goal_position = toggle ? 1024 : 3072;

    for (auto id : DXL_IDS) {
      packetHandler_->write4ByteTxRx(
        portHandler_,
        id,
        ADDR_GOAL_POSITION,
        goal_position
      );

      RCLCPP_INFO(this->get_logger(),
        "ID %d -> Move to %d", id, goal_position);
    }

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