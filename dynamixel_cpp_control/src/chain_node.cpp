#include <rclcpp/rclcpp.hpp>
#include <dynamixel_sdk/dynamixel_sdk.h>

#define ADDR_TORQUE_ENABLE 64
#define ADDR_GOAL_POSITION 116
#define ADDR_OPERATING_MODE 11

#define PROTOCOL_VERSION 2.0
#define BAUDRATE 1000000
#define DEVICENAME "/dev/ttyUSB1"

// ここに複数ID
std::vector<int> DXL_IDS = {1, 10};

class DynamixelNode : public rclcpp::Node
{
public:
  DynamixelNode() : Node("chain_node")
  {
    RCLCPP_INFO(this->get_logger(), "Starting Dynamixel Node");

    // portHandler_ = dynamixel::PortHandler::getPortHandler(DEVICENAME);
    // packetHandler_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    // portHandler_->openPort();
    // portHandler_->setBaudRate(BAUDRATE);

    packetHandler_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    std::vector<std::string> ports = {
      "/dev/ttyUSB1",
      "/dev/ttyUSB0"
    };

    bool connected = false;

    for (const auto &port : ports)
    {
      portHandler_ = dynamixel::PortHandler::getPortHandler(port.c_str());

      if (!portHandler_->openPort()) {
        RCLCPP_WARN(this->get_logger(),
                    "Failed to open %s",
                    port.c_str());
        continue;
      }

      if (!portHandler_->setBaudRate(BAUDRATE)) {
        RCLCPP_WARN(this->get_logger(),
                    "Failed to set baudrate on %s",
                    port.c_str());
        portHandler_->closePort();
        continue;
      }

      RCLCPP_INFO(this->get_logger(),
                  "Connected to %s",
                  port.c_str());

      connected = true;
      break;
    }

    if (!connected)
    {
      RCLCPP_ERROR(this->get_logger(),
                  "Could not connect to /dev/ttyUSB0 or /dev/ttyUSB1");
      throw std::runtime_error("Failed to connect Dynamixel");
    }

    // 全モータ初期化
    for (auto id : DXL_IDS) {
      // 位置制御モード
      packetHandler_->write1ByteTxRx(portHandler_, id, ADDR_OPERATING_MODE, 3);

      // トルクON
      packetHandler_->write1ByteTxRx(portHandler_, id, ADDR_TORQUE_ENABLE, 1);

      RCLCPP_INFO(this->get_logger(), "Initialized ID %d", id);
    }

    timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&DynamixelNode::move_motor, this));
  }

private:
  void move_motor()
  {
    if (step_ == 0) {
      for (auto id : DXL_IDS) {
        int goal_position = 0;

        if (id == 1) {
          // ID 1: range between 1300 and 1900
          goal_position = toggle_ ? 1300 : 1600;
        } else if (id == 10) {
          // ID 10: small motion between 1810 and 2500
          goal_position = toggle_ ? 1750 : 2550;
        } else {
          // fallback: full range
          goal_position = toggle_ ? 0 : 4095;
        }

        packetHandler_->write4ByteTxRx(
          portHandler_,
          id,
          ADDR_GOAL_POSITION,
          goal_position
        );

        RCLCPP_INFO(this->get_logger(),
          "ID %d -> Move to %d", id, goal_position);
      }

      step_ = 1; // wait cycle
    } else {
      // 1秒待ってから状態を反転し、次の送信で別方向へ移動する
      toggle_ = !toggle_;
      step_ = 0;
    }
  }

  rclcpp::TimerBase::SharedPtr timer_;
  dynamixel::PortHandler *portHandler_;
  dynamixel::PacketHandler *packetHandler_;
  bool toggle_ = false;
  int step_ = 0;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynamixelNode>());
  rclcpp::shutdown();
  return 0;
}