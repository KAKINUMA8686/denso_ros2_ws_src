// Dynamixel (Protocol 2.0, Xシリーズ) をコマンドラインから位置値(int)指定で動かすノード。
//
// - 起動時に現在の位置値 (Present Position) を読み取り、ターミナルに表示する
// - その後プロンプトに位置値 (整数, 0〜4095) を入力すると、その位置へ移動する
//   (入力例: "2048" / "1300")。"r" で現在位置を再表示、"q" で終了。
//
// 位置値は Goal Position にそのまま書き込む生の値 (4096 = 1回転)。
// 参考として角度[deg]も併記する。
// 起動直後は現在位置を目標にしてからトルクONするので、勝手には動かない。
//
// 使い方 (stdinを使うので ros2 launch ではなく ros2 run で起動する):
//   ros2 run dynamixel_cpp_control dynamixel_position_cli --ros-args -p port:=/dev/ttyUSB0 -p dxl_id:=1

#include <rclcpp/rclcpp.hpp>
#include <dynamixel_sdk/dynamixel_sdk.h>

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

using namespace std::chrono_literals;

namespace
{
constexpr uint16_t ADDR_OPERATING_MODE = 11;
constexpr uint16_t ADDR_TORQUE_ENABLE = 64;
constexpr uint16_t ADDR_GOAL_POSITION = 116;
constexpr uint16_t ADDR_PRESENT_POSITION = 132;
constexpr uint8_t POSITION_CONTROL_MODE = 3;
constexpr double PROTOCOL_VERSION = 2.0;

constexpr int TICKS_PER_REV = 4096;
constexpr double DEG_PER_TICK = 360.0 / TICKS_PER_REV;

double ticks_to_deg(int32_t ticks) {return ticks * DEG_PER_TICK;}

// stdinから1行読む。rclcppが終了したら false を返す (Ctrl+Cで抜けられるようにpollで待つ)。
bool read_line_interruptible(std::string & line)
{
  while (rclcpp::ok()) {
    pollfd pfd{STDIN_FILENO, POLLIN, 0};
    const int r = ::poll(&pfd, 1, 200);
    if (r > 0) {
      return static_cast<bool>(std::getline(std::cin, line));
    }
  }
  return false;
}
}  // namespace

class DynamixelPositionCli : public rclcpp::Node
{
public:
  DynamixelPositionCli()
  : Node("dynamixel_position_cli")
  {
    const std::string port = this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
    const int baudrate = this->declare_parameter<int>("baudrate", 1000000);
    dxl_id_ = static_cast<uint8_t>(this->declare_parameter<int>("dxl_id", 1));
    position_min_ = static_cast<int32_t>(this->declare_parameter<int>("position_min", 0));
    position_max_ = static_cast<int32_t>(
      this->declare_parameter<int>("position_max", TICKS_PER_REV - 1));
    move_timeout_sec_ = this->declare_parameter<double>("move_timeout_sec", 5.0);

    packet_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);
    port_ = dynamixel::PortHandler::getPortHandler(port.c_str());
    if (!port_->openPort()) {
      throw std::runtime_error("ポート " + port + " を開けませんでした");
    }
    if (!port_->setBaudRate(baudrate)) {
      throw std::runtime_error("ボーレート " + std::to_string(baudrate) + " を設定できませんでした");
    }

    // 1. 現在角度を読み取って表示
    const int32_t present = read_present_position();
    std::cout << "\n[Dynamixel ID " << int(dxl_id_) << " @ " << port << "] 起動時の現在位置: "
              << present << " (" << ticks_to_deg(present) << " deg)" << std::endl;

    // 2. 位置制御モードでなければ切り替え (Operating Modeはトルクオフ時のみ書き込み可)
    uint8_t mode = 0;
    check(packet_->read1ByteTxRx(port_, dxl_id_, ADDR_OPERATING_MODE, &mode, &dxl_error_),
      "Operating Mode 読み取り");
    if (mode != POSITION_CONTROL_MODE) {
      check(packet_->write1ByteTxRx(port_, dxl_id_, ADDR_TORQUE_ENABLE, 0, &dxl_error_), "トルクOFF");
      check(packet_->write1ByteTxRx(port_, dxl_id_, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE,
        &dxl_error_), "Operating Mode 書き込み");
      RCLCPP_INFO(this->get_logger(), "Operating Mode を %d -> 3 (位置制御) に変更しました", mode);
    }

    // 3. 現在位置を目標にしてからトルクON (その場で保持)
    check(packet_->write4ByteTxRx(port_, dxl_id_, ADDR_GOAL_POSITION,
      static_cast<uint32_t>(present), &dxl_error_), "Goal Position 書き込み");
    check(packet_->write1ByteTxRx(port_, dxl_id_, ADDR_TORQUE_ENABLE, 1, &dxl_error_), "トルクON");

    input_thread_ = std::thread([this] {input_loop();});
  }

  ~DynamixelPositionCli() override
  {
    if (input_thread_.joinable()) {
      input_thread_.join();
    }
    // トルクはONのまま残す (アームが落ちないように)。ポートだけ閉じる。
    if (port_) {
      port_->closePort();
    }
  }

private:
  void check(int comm_result, const std::string & what)
  {
    if (comm_result != COMM_SUCCESS) {
      throw std::runtime_error(what + " 失敗: " + packet_->getTxRxResult(comm_result));
    }
    if (dxl_error_ != 0) {
      RCLCPP_WARN(this->get_logger(), "%s: %s", what.c_str(),
        packet_->getRxPacketError(dxl_error_));
    }
  }

  int32_t read_present_position()
  {
    uint32_t raw = 0;
    check(packet_->read4ByteTxRx(port_, dxl_id_, ADDR_PRESENT_POSITION, &raw, &dxl_error_),
      "Present Position 読み取り");
    return static_cast<int32_t>(raw);
  }

  void print_present()
  {
    const int32_t p = read_present_position();
    std::cout << "現在位置: " << p << " (" << ticks_to_deg(p) << " deg)" << std::endl;
  }

  void move_to(long long requested)
  {
    const int32_t goal = static_cast<int32_t>(
      std::clamp<long long>(requested, position_min_, position_max_));
    if (goal != requested) {
      std::cout << "  " << requested << " は範囲外 [" << position_min_ << ", " << position_max_
                << "] なので " << goal << " に制限します" << std::endl;
    }
    check(packet_->write4ByteTxRx(port_, dxl_id_, ADDR_GOAL_POSITION,
      static_cast<uint32_t>(goal), &dxl_error_), "Goal Position 書き込み");
    std::cout << "  -> " << goal << " (" << ticks_to_deg(goal) << " deg) へ移動中..." << std::endl;

    // 到達待ち: 目標との差が小さくなるか、タイムアウトまで
    constexpr int kTolTicks = 10;  // 約0.9deg
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(move_timeout_sec_);
    int32_t present = read_present_position();
    while (std::abs(present - goal) > kTolTicks && std::chrono::steady_clock::now() < deadline &&
      rclcpp::ok())
    {
      std::this_thread::sleep_for(50ms);
      present = read_present_position();
    }
    if (std::abs(present - goal) > kTolTicks) {
      std::cout << "  タイムアウト: ";
    } else {
      std::cout << "  到達: ";
    }
    std::cout << present << " (" << ticks_to_deg(present) << " deg)" << std::endl;
  }

  void input_loop()
  {
    std::cout << "目標位置 (整数) を入力してください (範囲 " << position_min_ << "〜" << position_max_
              << ", r=現在位置表示, q=終了)" << std::endl;
    std::string line;
    while (rclcpp::ok()) {
      std::cout << "目標位置 > " << std::flush;
      if (!read_line_interruptible(line)) {
        if (rclcpp::ok()) {
          RCLCPP_WARN(this->get_logger(), "stdinが閉じられました (ros2 run で起動してください)");
        }
        break;
      }
      line.erase(0, line.find_first_not_of(" \t"));
      line.erase(line.find_last_not_of(" \t\r") + 1);
      if (line.empty()) {
        continue;
      }
      try {
        if (line == "q" || line == "quit" || line == "exit") {
          break;
        } else if (line == "r") {
          print_present();
        } else {
          size_t pos = 0;
          const long long value = std::stoll(line, &pos);
          if (pos != line.size()) {
            throw std::invalid_argument("bad number");
          }
          move_to(value);
        }
      } catch (const std::invalid_argument &) {
        std::cout << "  整数を入力してください: \"" << line << "\"" << std::endl;
      } catch (const std::out_of_range &) {
        std::cout << "  数値が大きすぎます: \"" << line << "\"" << std::endl;
      } catch (const std::runtime_error & e) {
        RCLCPP_ERROR(this->get_logger(), "%s", e.what());
      }
    }
    rclcpp::shutdown();
  }

  dynamixel::PortHandler * port_{nullptr};
  dynamixel::PacketHandler * packet_{nullptr};
  uint8_t dxl_id_{1};
  uint8_t dxl_error_{0};
  int32_t position_min_{0}, position_max_{TICKS_PER_REV - 1};
  double move_timeout_sec_{5.0};
  std::thread input_thread_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<DynamixelPositionCli>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("dynamixel_position_cli"), "起動失敗: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
