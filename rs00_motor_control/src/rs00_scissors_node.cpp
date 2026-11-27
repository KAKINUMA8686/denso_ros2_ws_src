// RS00 で駆動するはさみを ROS2 から操作するノード。
//
//   action  scissors/cut   (rs00_motor_control/action/Cut)
//       開く(CSP) → 閉じる(MIT, 低トルク) → 接触検出 → トルクを上げて切断 → 開く(CSP)
//   service scissors/open  (std_srvs/Trigger)  CSPで open_angle へ移動を開始する (待たない)
//   topic   target_position (std_msgs/Float64)  CSPの目標角度 [rad] (rs00_node と同じ)
//   topic   joint_state     (sensor_msgs/JointState)
//
// パラメータは config/rs00_scissors.yaml。scissors.* は ros2 param set で変えると次の cut から反映される。
// 全開・全閉はキャリブレーションファイル (既定 ~/.ros/rs00_scissors_calibration.yaml、rs00_angle_cli の
// co / cc で作る) があればそちらを使う。角度指令は position_min〜max の外なら拒否する。
//
// 起動: ros2 launch rs00_motor_control rs00_scissors.launch.py
// 切断: ros2 action send_goal /scissors/cut rs00_motor_control/action/Cut "{}" --feedback

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "rs00_motor_control/action/cut.hpp"
#include "rs00_motor_control/ros_params.hpp"
#include "rs00_motor_control/rs00_calibration.hpp"
#include "rs00_motor_control/rs00_controller.hpp"

#include <chrono>
#include <cstdio>
#include <memory>
#include <thread>

using namespace std::chrono_literals;
using rs00_motor_control::CutOutcome;
using rs00_motor_control::Rs00Controller;

class Rs00ScissorsNode : public rclcpp::Node
{
public:
  using Cut = rs00_motor_control::action::Cut;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Cut>;

  Rs00ScissorsNode()
  : Node("rs00_scissors_node")
  {
    auto cfg = rs00_motor_control::declare_config(*this);
    rs00_motor_control::declare_cut_params(*this);
    const double control_rate_hz = this->declare_parameter<double>("control_rate_hz", 50.0);
    std::string calib_path = this->declare_parameter<std::string>("calibration_file", "");
    if (calib_path.empty()) {calib_path = rs00_motor_control::default_rs00_calibration_path();}
    std::string cerr;
    calib_ = rs00_motor_control::load_rs00_calibration(calib_path, &cerr);
    if (calib_.calibrated()) {
      rs00_motor_control::apply_calibration(calib_, cfg);  // 角度の基準範囲 (360 deg ずれ対策)
      RCLCPP_INFO(this->get_logger(), "キャリブレーション %s: 全開 %.1f deg, 全閉 %.1f deg (%s)",
        calib_path.c_str(), calib_.open_angle * 180.0 / M_PI, calib_.closed_angle * 180.0 / M_PI,
        calib_.calibrated_at.c_str());
    } else {
      RCLCPP_WARN(this->get_logger(), "%s。rs00_scissors.yaml の全開・全閉を使います",
        cerr.empty() ? "キャリブレーションが不完全です" : cerr.c_str());
    }

    if (auto err = rs00_motor_control::validate_cut_params(cut_params(), cfg); !err.empty())
    {
      RCLCPP_WARN(this->get_logger(), "%s (cut は拒否されます)", err.c_str());
    }

    ctrl_ = std::make_unique<Rs00Controller>(cfg);
    ctrl_->initialize();
    const auto st = ctrl_->state();
    RCLCPP_INFO(this->get_logger(),
      "RS00 (CAN ID %d) on %s 初期化完了。現在角度 %.3f rad で保持中 (faults: %s)。"
      "角度指令の許可範囲 %.3f〜%.3f rad, 回転オフセット %.1f deg",
      cfg.motor_can_id, cfg.ifname.c_str(), st.angle,
      Rs00Controller::fault_string(ctrl_->faults()).c_str(), ctrl_->command_lo(), ctrl_->command_hi(),
      ctrl_->angle_offset() * 180.0 / M_PI);
    if (ctrl_->out_of_safety_range()) {
      RCLCPP_WARN(this->get_logger(), "現在角度が安全範囲の外です。その場で保持しています");
    }

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_state", 10);

    target_sub_ = this->create_subscription<std_msgs::msg::Float64>(
      "target_position", 10, [this](const std_msgs::msg::Float64::SharedPtr msg) {
        if (ctrl_->busy()) {
          RCLCPP_WARN(this->get_logger(), "切断動作中なので target_position を無視します");
          return;
        }
        if (!ctrl_->set_target(msg->data)) {
          RCLCPP_WARN(this->get_logger(), "目標 %.3f rad は許可範囲 %.3f〜%.3f rad の外なので拒否します",
          msg->data, ctrl_->command_lo(), ctrl_->command_hi());
          return;
        }
        RCLCPP_INFO(this->get_logger(), "目標角度: %.3f rad", msg->data);
      });

    open_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "scissors/open",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr res) {
        if (ctrl_->busy()) {
          res->success = false;
          res->message = "切断動作中";
          return;
        }
        const double a = cut_params().open_angle;
        res->success = ctrl_->set_target(a);
        res->message = res->success ? "open_angle " + std::to_string(a) + " rad へ移動開始" :
        "open_angle " + std::to_string(a) + " rad が許可範囲の外です";
      });

    action_server_ = rclcpp_action::create_server<Cut>(
      this, "scissors/cut",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Cut::Goal>) {
        if (ctrl_->busy() || worker_running_) {
          RCLCPP_WARN(this->get_logger(), "切断動作中なので新しい goal を拒否します");
          return rclcpp_action::GoalResponse::REJECT;
        }
        const auto err = rs00_motor_control::validate_cut_params(cut_params(), ctrl_->config());
        if (!err.empty()) {
          RCLCPP_ERROR(this->get_logger(), "goal拒否: %s", err.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> gh) {
        // 実行はブロッキングなので別スレッドで (executorを止めない)
        if (worker_.joinable()) {worker_.join();}
        worker_running_ = true;
        worker_ = std::thread([this, gh] {execute_cut(gh); worker_running_ = false;});
      });

    const auto period = std::chrono::duration<double>(1.0 / control_rate_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this] {
        ctrl_->poll();
        publish_joint_state();
      });
  }

  ~Rs00ScissorsNode() override
  {
    shutting_down_ = true;  // 実行中の cut をキャンセル扱いにする
    if (worker_.joinable()) {worker_.join();}
  }

private:
  void execute_cut(const std::shared_ptr<GoalHandle> gh)
  {
    const auto goal = gh->get_goal();
    auto prm = cut_params();
    if (goal->tau_cut > 0.0) {prm.tau_cut = goal->tau_cut;}
    if (goal->close_speed > 0.0) {prm.close_speed = goal->close_speed;}
    if (goal->keep_closed) {prm.open_after_cut = false;}

    RCLCPP_INFO(this->get_logger(),
      "cut開始: open %.3f → closed %.3f rad, speed %.2f rad/s, tau_free %.2f → tau_cut %.2f Nm",
      prm.open_angle, prm.closed_angle, prm.close_speed, prm.tau_free, prm.tau_cut);

    auto fb = std::make_shared<Cut::Feedback>();
    auto last_phase = rs00_motor_control::CutPhase::DONE;
    const auto r = ctrl_->cut(
      prm,
      [&](const rs00_motor_control::CutFeedback & f) {
        if (f.phase != last_phase) {
          RCLCPP_INFO(this->get_logger(), "  phase %s (angle %.3f rad, effort %.2f Nm)",
          rs00_motor_control::to_string(f.phase), f.angle, f.effort);
          last_phase = f.phase;
        }
        fb->phase = rs00_motor_control::to_string(f.phase);
        fb->angle = f.angle;
        fb->effort = f.effort;
        fb->tau_cap = f.tau_cap;
        gh->publish_feedback(fb);
      },
      [&] {return shutting_down_.load() || !rclcpp::ok() || gh->is_canceling();});

    auto res = std::make_shared<Cut::Result>();
    res->success = r.outcome == CutOutcome::SUCCESS;
    res->outcome = rs00_motor_control::to_string(r.outcome);
    res->message = r.message;
    res->peak_effort = r.peak_effort;
    res->contact_angle = r.contact_angle;
    res->final_angle = r.final_angle;
    res->temperature = r.temperature;

    char summary[256];
    std::snprintf(summary, sizeof(summary),
      "cut終了: %s (%s) peak %.2f Nm, contact %.3f rad, final %.3f rad, %.1f ℃, faults: %s",
      res->outcome.c_str(), r.message.c_str(), r.peak_effort, r.contact_angle, r.final_angle,
      r.temperature, Rs00Controller::fault_string(r.faults).c_str());
    if (res->success) {
      RCLCPP_INFO(this->get_logger(), "%s", summary);
    } else {
      RCLCPP_WARN(this->get_logger(), "%s", summary);
    }

    if (r.outcome == CutOutcome::CANCELED && gh->is_canceling()) {
      gh->canceled(res);
    } else if (res->success) {
      gh->succeed(res);
    } else {
      gh->abort(res);
    }
  }

  // 切断パラメータ (ROSパラメータ + キャリブレーション)
  rs00_motor_control::CutParams cut_params()
  {
    auto prm = rs00_motor_control::get_cut_params(*this);
    rs00_motor_control::apply_calibration(calib_, prm);
    return prm;
  }

  void publish_joint_state()
  {
    const auto state = ctrl_->state();
    sensor_msgs::msg::JointState js;
    js.header.stamp = this->now();
    js.name = {"rs00_joint"};
    js.position = {state.angle};
    js.velocity = {state.omega};
    js.effort = {state.actual_torque};
    joint_state_pub_->publish(js);
  }

  std::unique_ptr<Rs00Controller> ctrl_;
  rs00_motor_control::Rs00Calibration calib_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr open_srv_;
  rclcpp_action::Server<Cut>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread worker_;
  std::atomic<bool> worker_running_{false};
  std::atomic<bool> shutting_down_{false};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Rs00ScissorsNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("rs00_scissors_node"), "起動失敗: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
