// 収穫ハンド (Dynamixel グリッパ + RS00 はさみ) の動作。
// sub_and_execute_harvest と bottom_insert_harvest で共用し、両ノードの違いは差し込み角度の選び方だけにする。
//
//   prepare()     差し込み前: グリッパを全開、はさみを全開 (scissors/open)
//                 グリッパ / はさみがつながっていなければ警告だけ出して続ける (アームは動かす)
//   grasp()       差し込み後: グリッパで把持して判定する (GRASPED / FAILED / SKIPPED)
//   cut()         はさみで切断する
//   graspAndCut() grasp() → 把持できたら cut()
//                 切断は rs00_scissors_node の scissors/cut アクションに既定値 ("{}") で送る。
//                 これは rs00_angle_cli の c コマンド (引数なし) と同じ処理
//                 (開く → 低トルクで閉じる → 接触検出 → tau_cut まで上げて切断 → 開く)。
//                 アームの引き抜きは行わない。
//
// はさみを使うときは rs00_scissors_node を先に起動しておく:
//   ros2 launch rs00_motor_control rs00_scissors.launch.py
// (rs00_angle_cli と同時には起動できない。どちらも同じ CAN のモータを掴むため)
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "dynamixel_cpp_control/gripper.hpp"
#include "rs00_motor_control/action/cut.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <thread>

namespace ros2_cpp_moveit
{

class HarvestTool
{
public:
  using Cut = rs00_motor_control::action::Cut;

  // require_grasped = true なら把持判定が GRASPED のときだけ「掴めた」とする
  // (cut_on_empty は宣言せず、EMPTY も失敗扱い)。bottom_insert_harvest が使う
  explicit HarvestTool(rclcpp::Node & node, const bool require_grasped = false)
  : node_(node)
  {
    // シミュレーションでは false にして、実機のグリッパー / はさみに触らないようにする
    use_dynamixel_ = node.declare_parameter<bool>("use_dynamixel", true);
    use_scissors_ = node.declare_parameter<bool>("use_scissors", true);
    // グリッパのキャリブレーション (dynamixel_angle_cli の co / cc / cal)。空なら ~/.ros/gripper_calibration.yaml
    gripper_calibration_file_ = node.declare_parameter<std::string>("gripper_calibration_file", "");
    cut_action_ = node.declare_parameter<std::string>("cut_action", "/scissors/cut");
    open_service_ = node.declare_parameter<std::string>("scissors_open_service", "/scissors/open");
    // cut の結果を待つ上限 [s]。scissors.timeout (全開〜全閉の時間 + 8 s) より長くする
    cut_result_timeout_ = node.declare_parameter<double>("cut_result_timeout", 30.0);
    // 把持判定が EMPTY でも切断に進むか
    cut_on_empty_ = require_grasped ? false : node.declare_parameter<bool>("cut_on_empty", true);

    // 結果待ちの間も応答を受け取れるよう、動作処理とは別のグループにする
    client_group_ = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    if (use_scissors_) {
      cut_client_ = rclcpp_action::create_client<Cut>(&node, cut_action_, client_group_);
      open_client_ = node.create_client<std_srvs::srv::Trigger>(
        open_service_, rmw_qos_profile_services_default, client_group_);
    }
    if (use_dynamixel_) {
      initGripper();
    }
  }

  enum class GraspOutcome {kGrasped, kFailed, kSkipped};

  // 差し込み前の準備。つながっていない機器は警告だけ出してとばす。
  // つながっているのに開けないときだけ false (アームは動かさない)
  bool prepare()
  {
    if (use_dynamixel_ && !gripper_) {
      initGripper();  // 起動後につないだ場合のために再接続を試す
      if (!gripper_) {
        RCLCPP_WARN(logger(), "Gripper is not connected. Move the arm without opening / grasping.");
      }
    }
    if (hasGripper()) {
      std::string msg;
      if (!gripper_->open(&msg)) {
        RCLCPP_ERROR(logger(), "Gripper open failed (%s). Abort.", msg.c_str());
        return false;
      }
      RCLCPP_INFO(logger(), "Gripper opened (%s)", msg.c_str());
    }

    if (use_scissors_) {
      if (!cut_client_->wait_for_action_server(std::chrono::seconds(2))) {
        RCLCPP_WARN(logger(), "%s is not available (rs00_scissors_node is not running?). "
                    "Move the arm without cutting.", cut_action_.c_str());
        return true;
      }
      // 開いた状態で差し込む (移動開始だけ。開ききるまでは待たない)
      if (open_client_->wait_for_service(std::chrono::seconds(1))) {
        auto future = open_client_->async_send_request(
          std::make_shared<std_srvs::srv::Trigger::Request>());
        // future.get() は1回しか呼べない (2回目は std::future_error で落ちる) ので結果を保持する
        std::shared_ptr<std_srvs::srv::Trigger::Response> res;
        if (future.wait_for(std::chrono::seconds(2)) == std::future_status::ready) {
          res = future.get();
        }
        if (res && res->success) {
          RCLCPP_INFO(logger(), "Scissors opening (%s)", res->message.c_str());
        } else {
          RCLCPP_WARN(logger(), "Scissors open request failed. Continue (cut opens them first).");
        }
      } else {
        RCLCPP_WARN(logger(), "%s is not available. Continue (cut opens them first).",
                    open_service_.c_str());
      }
    }
    return true;
  }

  // 差し込み後: 把持 → 切断。把持できなければ切らない (果実を落とすため)。引き抜きはしない
  void graspAndCut()
  {
    if (grasp() == GraspOutcome::kFailed) {
      RCLCPP_WARN(logger(), "Grasp failed. Skip cutting and stop here.");
      return;
    }
    cut();
  }

  bool hasGripper() const {return use_dynamixel_ && gripper_ != nullptr;}

  // グリッパを全開にする。グリッパがなければ何もせず true
  bool openGripper()
  {
    if (!hasGripper()) {return true;}
    std::string msg;
    if (!gripper_->open(&msg)) {
      RCLCPP_ERROR(logger(), "Gripper open failed (%s).", msg.c_str());
      return false;
    }
    return true;
  }

  // Stage 3: 把持して判定する。グリッパがない / 使わないなら kSkipped
  GraspOutcome grasp()
  {
    if (!use_dynamixel_) {
      RCLCPP_WARN(logger(), "Stage 3: use_dynamixel = false, skip grasping.");
      return GraspOutcome::kSkipped;
    }
    if (!gripper_) {
      RCLCPP_WARN(logger(), "Stage 3: gripper is not connected, skip grasping.");
      return GraspOutcome::kSkipped;
    }
    RCLCPP_INFO(logger(), "Stage 3: grasp");
    return gripFruit() ? GraspOutcome::kGrasped : GraspOutcome::kFailed;
  }

  // 把持に失敗したら「開く → retry_wait_sec 待つ → また把持」を繰り返す。
  // max_attempts 回 (0 以下なら成功するまで) 試す。開けなかったときや Ctrl-C で止めたときは kFailed
  GraspOutcome graspWithRetry(const int max_attempts, const double retry_wait_sec)
  {
    for (int attempt = 1; rclcpp::ok(); ++attempt) {
      const auto outcome = grasp();
      if (outcome != GraspOutcome::kFailed) {
        return outcome;
      }
      if (max_attempts > 0 && attempt >= max_attempts) {
        RCLCPP_WARN(logger(), "Grasp failed %d times. Give up.", attempt);
        return GraspOutcome::kFailed;
      }
      RCLCPP_WARN(logger(), "Grasp failed (attempt %d%s). Open, wait %.1f s and retry.",
                  attempt, max_attempts > 0 ? ("/" + std::to_string(max_attempts)).c_str() : "",
                  retry_wait_sec);
      if (!openGripper()) {
        return GraspOutcome::kFailed;
      }
      std::this_thread::sleep_for(std::chrono::duration<double>(retry_wait_sec));
    }
    return GraspOutcome::kFailed;
  }

  // Stage 4: 切断。はさみを使わない / つながっていないなら警告だけ出して false
  bool cut()
  {
    if (!use_scissors_) {
      RCLCPP_WARN(logger(), "Stage 4: use_scissors = false, skip cutting.");
      return false;
    }
    if (!cut_client_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_WARN(logger(), "Stage 4: %s is not available (scissors not connected?), skip cutting.",
                  cut_action_.c_str());
      return false;
    }
    RCLCPP_INFO(logger(), "Stage 4: cut");
    return sendCut();
  }

private:
  rclcpp::Logger logger() const {return node_.get_logger();}

  // 把持して判定する。GRASPED なら true
  bool gripFruit()
  {
    const auto r = gripper_->grip();
    const auto & c = gripper_->config();
    const char * outcome = dynamixel_cpp_control::to_string(r.outcome);
    if (r.grasped()) {
      RCLCPP_INFO(logger(),
        "Grasp: %s (stop %d, %d ticks before closed %d, current %d / goal %d)",
        outcome, r.position, r.to_closed, c.closed_position, r.current, r.goal_current);
      return true;
    }
    const std::string detail = r.message.empty() ? "" : "[" + r.message + "] ";
    const std::string hw = dynamixel_cpp_control::hw_error_string(r.hw_error);
    RCLCPP_WARN(logger(),
      "Grasp: %s %s(stop %d, %d ticks before closed %d, current %d / goal %d, hw_error %s)",
      outcome, detail.c_str(), r.position, r.to_closed, c.closed_position, r.current,
      r.goal_current, hw.c_str());
    // EMPTY (全閉近くまで閉じた) でも、小さい・柔らかい果実は掴めていることがあるので切断へ進む
    if (cut_on_empty_ && r.outcome == dynamixel_cpp_control::GripOutcome::EMPTY) {
      RCLCPP_WARN(logger(), "Grasp is EMPTY, but continue to cutting (cut_on_empty = true).");
      return true;
    }
    return false;
  }

  // rs00_angle_cli の "c" (引数なし) と同じ: tau_cut / close_speed は 0 で rs00_scissors.yaml の値、
  // keep_closed = false で切断後に開く
  bool sendCut()
  {
    Cut::Goal goal;
    goal.tau_cut = 0.0;
    goal.close_speed = 0.0;
    goal.keep_closed = false;

    auto options = rclcpp_action::Client<Cut>::SendGoalOptions();
    auto last_phase = std::make_shared<std::string>();
    options.feedback_callback =
      [this, last_phase](auto, const std::shared_ptr<const Cut::Feedback> f) {
        if (f->phase != *last_phase) {
          RCLCPP_INFO(logger(), "  [%s] angle %.1f deg, effort %.2f Nm",
                      f->phase.c_str(), f->angle * 180.0 / M_PI, f->effort);
          *last_phase = f->phase;
        }
      };

    auto goal_future = cut_client_->async_send_goal(goal, options);
    if (goal_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(logger(), "Cut goal was not answered.");
      return false;
    }
    const auto handle = goal_future.get();
    if (!handle) {
      RCLCPP_ERROR(logger(), "Cut goal was rejected (busy or scissors not calibrated).");
      return false;
    }

    auto result_future = cut_client_->async_get_result(handle);
    const auto timeout = std::chrono::duration<double>(cut_result_timeout_);
    if (result_future.wait_for(timeout) != std::future_status::ready) {
      RCLCPP_ERROR(logger(), "Cut did not finish in %.1f s. Cancel.", cut_result_timeout_);
      cut_client_->async_cancel_goal(handle);
      return false;
    }
    const auto wrapped = result_future.get();
    const auto & r = *wrapped.result;
    const double contact_deg = r.contact_angle * 180.0 / M_PI;  // 未接触なら NaN
    if (r.success) {
      RCLCPP_INFO(logger(),
        "Cut: %s (%s) contact %.1f deg, final %.1f deg, peak %.2f Nm, %.1f degC",
        r.outcome.c_str(), r.message.c_str(), contact_deg, r.final_angle * 180.0 / M_PI,
        r.peak_effort, r.temperature);
    } else {
      RCLCPP_WARN(logger(),
        "Cut: %s (%s) contact %.1f deg, final %.1f deg, peak %.2f Nm, %.1f degC",
        r.outcome.c_str(), r.message.c_str(), contact_deg, r.final_angle * 180.0 / M_PI,
        r.peak_effort, r.temperature);
    }
    return r.success;
  }

  // キャリブレーションを読んでグリッパに接続する。失敗したら gripper_ は空のまま
  void initGripper()
  {
    const std::string path = gripper_calibration_file_.empty() ?
      dynamixel_cpp_control::default_gripper_calibration_path() : gripper_calibration_file_;
    std::string err;
    auto cfg = dynamixel_cpp_control::load_gripper_config(path, &err);
    if (!err.empty() || !cfg.calibrated()) {
      RCLCPP_WARN(logger(),
        "Gripper calibration is not available (%s): %s. "
        "Run dynamixel_angle_cli and record co / cc (or cal).",
        path.c_str(), err.empty() ? "open/closed not set" : err.c_str());
      return;
    }
    auto gripper = std::make_unique<dynamixel_cpp_control::Gripper>(cfg);
    if (!gripper->connect(&err)) {
      RCLCPP_WARN(logger(), "Gripper is not connected: %s", err.c_str());
      return;
    }
    RCLCPP_INFO(logger(),
      "Gripper (ID %d) on %s: open %d, closed %d, grip_current %d (calibrated %s, %s)",
      cfg.id, gripper->port_name().c_str(), cfg.open_position, cfg.closed_position,
      cfg.grip_current, cfg.calibrated_at.c_str(), path.c_str());
    gripper_ = std::move(gripper);
  }

  rclcpp::Node & node_;
  bool use_dynamixel_{true};
  bool use_scissors_{true};
  std::string gripper_calibration_file_;
  std::string cut_action_;
  std::string open_service_;
  double cut_result_timeout_{30.0};
  bool cut_on_empty_{true};
  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp_action::Client<Cut>::SharedPtr cut_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr open_client_;
  std::unique_ptr<dynamixel_cpp_control::Gripper> gripper_;  // 破棄でポートを閉じる (トルクはONのまま)
};

}  // namespace ros2_cpp_moveit
