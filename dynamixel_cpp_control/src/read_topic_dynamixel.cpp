#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <dynamixel_sdk/dynamixel_sdk.h>

#define ADDR_TORQUE_ENABLE 64
#define ADDR_GOAL_POSITION 116
#define ADDR_OPERATING_MODE 11

#define PROTOCOL_VERSION 2.0

#define POSITION_MIN 0
#define POSITION_MAX 4095

class ReadTopicDynamixel : public rclcpp::Node
{
public:
  ReadTopicDynamixel() : Node("read_topic_dynamixel")
  {
    // パラメータ（起動時に --ros-args -p で変更可能）
    std::string port = this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
    int baudrate = this->declare_parameter<int>("baudrate", 1000000);
    dxl_id_ = this->declare_parameter<int>("id", 1);

    packetHandler_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);
    portHandler_ = dynamixel::PortHandler::getPortHandler(port.c_str());

    if (!portHandler_->openPort()) {
      throw std::runtime_error("Failed to open " + port);
    }
    if (!portHandler_->setBaudRate(baudrate)) {
      throw std::runtime_error("Failed to set baudrate " + std::to_string(baudrate));
    }
    RCLCPP_INFO(this->get_logger(), "Connected to %s (%d bps)", port.c_str(), baudrate);

    // 位置制御モードに切り替えてトルクON（モード変更はトルクOFF中のみ有効）
    if (!write1Byte(ADDR_TORQUE_ENABLE, 0) ||
        !write1Byte(ADDR_OPERATING_MODE, 3) ||
        !write1Byte(ADDR_TORQUE_ENABLE, 1))
    {
      throw std::runtime_error("Failed to initialize ID " + std::to_string(dxl_id_));
    }
    RCLCPP_INFO(this->get_logger(), "Initialized ID %d", dxl_id_);

    subscription_ = this->create_subscription<std_msgs::msg::Int32>(
      "goal_position", 10,
      std::bind(&ReadTopicDynamixel::goal_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
      "Waiting for goal position (%d - %d) on /goal_position", POSITION_MIN, POSITION_MAX);
  }

  ~ReadTopicDynamixel()
  {
    write1Byte(ADDR_TORQUE_ENABLE, 0);
    portHandler_->closePort();
  }

private:
  void goal_callback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    int goal_position = msg->data;

    if (goal_position < POSITION_MIN || goal_position > POSITION_MAX) {
      RCLCPP_WARN(this->get_logger(),
        "Ignored %d: out of range (%d - %d)", goal_position, POSITION_MIN, POSITION_MAX);
      return;
    }

    uint8_t dxl_error = 0;
    int result = packetHandler_->write4ByteTxRx(
      portHandler_, dxl_id_, ADDR_GOAL_POSITION, goal_position, &dxl_error);

    if (result != COMM_SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "ID %d: %s",
        dxl_id_, packetHandler_->getTxRxResult(result));
      return;
    }
    if (dxl_error != 0) {
      RCLCPP_ERROR(this->get_logger(), "ID %d: %s",
        dxl_id_, packetHandler_->getRxPacketError(dxl_error));
      return;
    }

    RCLCPP_INFO(this->get_logger(), "ID %d -> Move to %d", dxl_id_, goal_position);
  }

  bool write1Byte(uint16_t addr, uint8_t value)
  {
    uint8_t dxl_error = 0;
    int result = packetHandler_->write1ByteTxRx(portHandler_, dxl_id_, addr, value, &dxl_error);

    if (result != COMM_SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "ID %d addr %d: %s",
        dxl_id_, addr, packetHandler_->getTxRxResult(result));
      return false;
    }
    if (dxl_error != 0) {
      RCLCPP_ERROR(this->get_logger(), "ID %d addr %d: %s",
        dxl_id_, addr, packetHandler_->getRxPacketError(dxl_error));
      return false;
    }
    return true;
  }

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscription_;
  dynamixel::PortHandler *portHandler_;
  dynamixel::PacketHandler *packetHandler_;
  int dxl_id_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ReadTopicDynamixel>());
  rclcpp::shutdown();
  return 0;
}
