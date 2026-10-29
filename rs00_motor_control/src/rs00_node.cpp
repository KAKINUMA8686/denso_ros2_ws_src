#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "candevice/RS00.hpp"
#include "canstack/canstack.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;

// RS00を1台だけ繋いでROS2から位置制御するノード。
//
// モータ内蔵のCSP位置モード(run_mode=5)を使う。std_msgs/Float64 を
// target_position [rad] にpublishすると、モータが limit_speed 以下の速度で
// その角度まで移動し、到達後もその角度を保持し続ける。
// 起動直後は現在角度を目標にするので、その場で保持する（勝手には動かない）。
//
// CANインターフェースはudevで固定名+自動upされている前提（既定 "canrs00"）。
// ノード自身はsudoを必要とする操作を一切行わない。
class Rs00Node : public rclcpp::Node
{
public:
  Rs00Node() : Node("rs00_node")
  {
    using RS00 = candevice::RS00;

    const std::string ifname = this->declare_parameter<std::string>("ifname", "canrs00");
    const int motor_can_id = this->declare_parameter<int>("motor_can_id", 0x7F);
    const double control_rate_hz = this->declare_parameter<double>("control_rate_hz", 50.0);
    const double limit_speed = this->declare_parameter<double>("limit_speed", 1.0);      // [rad/s]
    const double limit_current = this->declare_parameter<double>("limit_current", 3.0);  // [A]
    position_min_ = this->declare_parameter<double>("position_min", -3.14);              // [rad]
    position_max_ = this->declare_parameter<double>("position_max", 3.14);               // [rad]

    motor_ = std::make_unique<RS00>(motor_can_id, "RS00");
    can_ = std::make_unique<canstack::CanStack>(ifname);
    can_->set_callback([this](const canstack::Frame & frame) {
        motor_->receive_frame(frame);
      });

    // udevがインターフェースをupするのに一瞬かかることがあるのでリトライする。
    constexpr int kOpenRetries = 20;
    bool opened = false;
    for (int i = 0; i < kOpenRetries; i++) {
      try {
        can_->open();
        opened = true;
        break;
      } catch (const std::runtime_error & e) {
        RCLCPP_WARN(this->get_logger(), "CAN open失敗 (%s) retry %d/%d: %s",
          ifname.c_str(), i + 1, kOpenRetries, e.what());
        std::this_thread::sleep_for(300ms);
      }
    }
    if (!opened) {
      throw std::runtime_error("CANインターフェース '" + ifname + "' を開けませんでした");
    }

    // 停止フレームの応答(フィードバック)で現在角度を取得する。
    // run_modeの変更は停止状態で行う必要があるので、ここで止めておく意味もある。
    for (int i = 0; i < 10 && !motor_->has_feedback(); i++) {
      can_->send_frame(motor_->build_stop_motor_frame());
      std::this_thread::sleep_for(100ms);
    }
    if (!motor_->has_feedback()) {
      throw std::runtime_error("RS00 (CAN ID " + std::to_string(motor_can_id) +
              ") から応答がありません。電源・配線・CAN IDを確認してください");
    }
    const double start_angle = motor_->get_state().angle;
    target_position_ = start_angle;

    // CSP位置モードに切り替えて上限を設定し、現在角度を目標にしてenable
    send_with_gap(motor_->build_set_run_mode_frame(RS00::RunMode::POSITION_CSP));
    send_with_gap(motor_->build_write_param_frame(RS00::ParamIndex::LIMIT_CUR,
        static_cast<float>(limit_current)));
    send_with_gap(motor_->build_write_param_frame(RS00::ParamIndex::LIMIT_SPD,
        static_cast<float>(limit_speed)));
    send_with_gap(motor_->build_enable_motor_frame());
    send_with_gap(motor_->build_write_param_frame(RS00::ParamIndex::LOC_REF,
        static_cast<float>(target_position_)));

    RCLCPP_INFO(this->get_logger(),
      "RS00 (CAN ID 0x%02X) on %s をCSP位置モードで初期化しました。"
      "現在角度 %.3f rad で保持中 (limit_speed=%.2f rad/s, limit_current=%.2f A)",
      motor_can_id, ifname.c_str(), start_angle, limit_speed, limit_current);

    target_sub_ = this->create_subscription<std_msgs::msg::Float64>(
      "target_position", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        const double clamped = std::clamp(msg->data, position_min_, position_max_);
        if (clamped != msg->data) {
          RCLCPP_WARN(this->get_logger(), "目標 %.3f rad は範囲外なので %.3f rad に制限します",
            msg->data, clamped);
        }
        target_position_ = clamped;
        RCLCPP_INFO(this->get_logger(), "目標角度: %.3f rad", target_position_);
      });

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_state", 10);

    const auto period = std::chrono::duration<double>(1.0 / control_rate_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&Rs00Node::control_loop, this));
  }

  ~Rs00Node() override
  {
    if (can_ && motor_) {
      try {
        can_->send_frame(motor_->build_stop_motor_frame());
      } catch (const std::runtime_error &) {
        // 終了処理なので無視
      }
    }
  }

private:
  void send_with_gap(const canstack::Frame & frame)
  {
    can_->send_frame(frame);
    std::this_thread::sleep_for(10ms);
  }

  void control_loop()
  {
    // 目標角度を毎周期書き込む。モータはこれに応答してフィードバックを返すので、
    // joint_state 更新用のポーリングも兼ねる。
    try {
      can_->send_frame(motor_->build_write_param_frame(
        candevice::RS00::ParamIndex::LOC_REF, static_cast<float>(target_position_)));
    } catch (const std::runtime_error & e) {
      // ENOBUFS など。1フレーム落として次周期で再試行。
      RCLCPP_WARN(this->get_logger(), "send_frame失敗: %s", e.what());
    }

    const auto state = motor_->get_state();

    sensor_msgs::msg::JointState js;
    js.header.stamp = this->now();
    js.name = {"rs00_joint"};
    js.position = {state.angle};
    js.velocity = {state.omega};
    js.effort = {state.actual_torque};
    joint_state_pub_->publish(js);
  }

  std::unique_ptr<candevice::RS00> motor_;
  std::unique_ptr<canstack::CanStack> can_;

  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double target_position_{0.0};
  double position_min_, position_max_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Rs00Node>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("rs00_node"), "起動失敗: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
