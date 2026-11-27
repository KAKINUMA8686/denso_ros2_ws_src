#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include "dynamixel_cpp_control/gripper.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>

// 収穫の初期姿勢へ移動する。
//   1. はさみ (RS00) を全開にする (rs00_angle_cli の o と同じ: CSP で open_angle へ移動し、止まるまで待つ)
//      rs00_scissors_node の scissors/open を呼ぶので、先に rs00_scissors.launch.py を起動しておく
//   2. グリッパを全開にする
//   3. ハンドの手先を真上 (ツール +Z = base +Z) に向けて目標位置へ移動する
//      --roll= --pitch= --yaw= [deg] で姿勢を指定できる (--pitch が正なら手先を前方 base +X へ傾ける)

namespace
{
// --x= --y= --z= [m] と --roll= --pitch= --yaw= [deg] を読む。--ros-args 以降は ROS の引数なので見ない
void parseTargetPosition(
  int argc, char ** argv, double & x, double & y, double & z,
  double & roll_deg, double & pitch_deg, double & yaw_deg)
{
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "--ros-args") {break;}
    try {
      if (arg.rfind("--x=", 0) == 0) {
        x = std::stod(arg.substr(4));
      } else if (arg.rfind("--y=", 0) == 0) {
        y = std::stod(arg.substr(4));
      } else if (arg.rfind("--z=", 0) == 0) {
        z = std::stod(arg.substr(4));
      } else if (arg.rfind("--roll=", 0) == 0) {
        roll_deg = std::stod(arg.substr(7));
      } else if (arg.rfind("--pitch=", 0) == 0) {
        pitch_deg = std::stod(arg.substr(8));
      } else if (arg.rfind("--yaw=", 0) == 0) {
        yaw_deg = std::stod(arg.substr(6));
      } else {
        fprintf(stderr,
          "Unknown argument '%s' is ignored (use --x= --y= --z= --roll= --pitch= --yaw=)\n",
          arg.c_str());
      }
    } catch (const std::exception & e) {
      fprintf(stderr, "Invalid argument '%s': %s\n", arg.c_str(), e.what());
    }
  }
}

// グリッパを全開にする。全開角度はキャリブレーションファイル (dynamixel_angle_cli で作る) から読む
void openGripperForInitialize(const rclcpp::Logger & logger, const std::string & calibration_file)
{
  const std::string path = calibration_file.empty() ?
    dynamixel_cpp_control::default_gripper_calibration_path() : calibration_file;
  std::string err;
  const auto cfg = dynamixel_cpp_control::load_gripper_config(path, &err);
  if (!err.empty() || !cfg.calibrated()) {
    const std::string why = err.empty() ? path + " に全開・全閉がありません" : err;
    RCLCPP_WARN(logger, "Gripper calibration is not available: %s. Gripper is not moved.",
      why.c_str());
    return;
  }
  dynamixel_cpp_control::Gripper gripper(cfg);
  if (!gripper.connect(&err)) {
    RCLCPP_WARN(logger, "Gripper is not connected (%s). Gripper is not moved.", err.c_str());
    return;
  }
  std::string msg;
  if (gripper.open(&msg)) {
    RCLCPP_INFO(logger, "Gripper opened to %d (%s)", cfg.open_position, msg.c_str());
  } else {
    RCLCPP_WARN(logger, "Gripper open: %s", msg.c_str());
  }
  // gripper の破棄でポートを閉じる (トルクはONのまま全開で保持)
}

// rs00_scissors_node の scissors/open で全開へ動かし、joint_state の角度で開き終わりを判定する。
// 速度は保持中も揺れて止まったと判定できないので使わない。
//   - 角度が open_angle から scissors_target_tolerance_deg 以内に入った、または
//   - 角度の変化が scissors_still_sec の間 scissors_still_angle_deg 以内に収まった
// のどちらかで到達とみなす
// サービスがなければ (つながっていなければ) 警告だけで true。サービスはあるのに動かせなければ false
bool openScissorsForInitialize(const rclcpp::Node::SharedPtr & node)
{
  const auto logger = node->get_logger();
  const auto service = node->declare_parameter<std::string>("scissors_open_service", "/scissors/open");
  const auto state_topic = node->declare_parameter<std::string>("scissors_state_topic", "/joint_state");
  const double timeout = node->declare_parameter<double>("scissors_open_timeout", 5.0);  // [s]
  const double target_tol = node->declare_parameter<double>(
    "scissors_target_tolerance_deg", 1.0) * M_PI / 180.0;  // 目標角度からの許容差
  const double still_angle = node->declare_parameter<double>(
    "scissors_still_angle_deg", 0.5) * M_PI / 180.0;       // この変化以内なら止まっている
  const double still_sec = node->declare_parameter<double>("scissors_still_sec", 0.3);  // [s]
  const double start_grace = 0.3;    // [s] 動き出す前に止まっていると誤判定しないための待ち

  std::atomic<double> angle{std::nan("")};
  auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
    state_topic, 10, [&](const sensor_msgs::msg::JointState::SharedPtr msg) {
      if (!msg->position.empty()) {angle = msg->position[0];}
    });
  auto client = node->create_client<std_srvs::srv::Trigger>(service);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);

  if (!client->wait_for_service(std::chrono::seconds(2))) {
    // はさみがつながっていない (ノードが起動していない) ときは警告だけ出してアームは動かす
    RCLCPP_WARN(logger, "%s is not available (rs00_scissors_node is not running?). "
      "Skip opening scissors.", service.c_str());
    return true;
  }
  auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  if (exec.spin_until_future_complete(future, std::chrono::seconds(2)) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(logger, "%s did not respond.", service.c_str());
    return false;
  }
  const auto res = future.get();
  if (!res->success) {
    RCLCPP_ERROR(logger, "Scissors open rejected: %s", res->message.c_str());
    return false;
  }
  RCLCPP_INFO(logger, "Scissors: %s", res->message.c_str());

  // 目標角度は応答メッセージ "open_angle <rad> rad へ移動開始" から読む。読めなければ静止判定だけ使う
  double target = std::nan("");
  if (std::sscanf(res->message.c_str(), "open_angle %lf", &target) != 1) {
    target = std::nan("");
    RCLCPP_WARN(logger, "Could not read open_angle from the response. Use the still check only.");
  }

  const auto start = std::chrono::steady_clock::now();
  auto still_since = start;
  double anchor = std::nan("");  // 静止判定の基準角度
  while (rclcpp::ok()) {
    exec.spin_some(std::chrono::milliseconds(20));
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - start).count();
    const double a = angle.load();
    if (std::isfinite(a)) {
      if (!std::isfinite(anchor) || std::abs(a - anchor) > still_angle) {
        anchor = a;
        still_since = now;
      }
      const bool near_target = std::isfinite(target) && std::abs(a - target) <= target_tol;
      const bool still = elapsed > start_grace &&
        std::chrono::duration<double>(now - still_since).count() >= still_sec;
      if (near_target || still) {
        RCLCPP_INFO(logger, "Scissors opened: %.1f deg (%s)", a * 180.0 / M_PI,
          near_target ? "reached open_angle" : "stopped moving");
        return true;
      }
    }
    if (elapsed > timeout) {
      if (std::isfinite(a)) {
        RCLCPP_WARN(logger, "Scissors did not settle in %.1f s (angle %.1f deg, still moving).",
          timeout, a * 180.0 / M_PI);
      } else {
        RCLCPP_WARN(logger, "Scissors did not settle in %.1f s (no %s).", timeout,
          state_topic.c_str());
      }
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return false;
}
}  // namespace

int main(int argc, char** argv)
{
  double target_x = 0.3;
  double target_y = 0.0;
  double target_z = 0.9;
  // 手先の姿勢 [deg]。すべて 0 なら真上向き
  double roll_deg = 0.0;
  double pitch_deg = 0.0;  // 正なら手先が前方 (base +X) へ倒れる
  double yaw_deg = 0.0;
  parseTargetPosition(argc, argv, target_x, target_y, target_z, roll_deg, pitch_deg, yaw_deg);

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

  // ハンドの手先を真上に向ける: ツール +Z = base +Z。
  // (以前の RPY(0, π/2, 0) はツール +Z が base +X = 前方を向いていた。
  //  これを +X → +Z に最小回転させると単位姿勢になり、sub_and_execute_harvest の角度の基準と揃う)
  tf2::Quaternion q;
  // --roll / --pitch / --yaw は base の固定軸 X → Y → Z の順に回す (tf2 setRPY)。
  // pitch が正なら手先 (ツール +Z) が前方 (base +X) へ倒れる: yaw = roll = 0 でツール +Z = (sin pitch, 0, cos pitch)
  q.setRPY(roll_deg * M_PI / 180.0, pitch_deg * M_PI / 180.0, yaw_deg * M_PI / 180.0);

  target_pose.orientation.x = q.x();
  target_pose.orientation.y = q.y();
  target_pose.orientation.z = q.z();
  target_pose.orientation.w = q.w();

  RCLCPP_INFO(node->get_logger(),
              "Target Pose (roll %.1f, pitch %.1f, yaw %.1f deg):\n"
              "  Position: [x=%.3f, y=%.3f, z=%.3f]\n"
              "  Orientation(quat): [x=%.4f, y=%.4f, z=%.4f, w=%.4f]",
              roll_deg, pitch_deg, yaw_deg,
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
    // はさみ → グリッパの順に開いてからアームを動かす。はさみが開けなければアームは動かさない
    RCLCPP_INFO(node->get_logger(), "Planning successful, opening scissors...");
    if (node->declare_parameter<bool>("use_scissors", true) && !openScissorsForInitialize(node)) {
      RCLCPP_ERROR(node->get_logger(), "Scissors are not opened. Arm is not moved.");
      rclcpp::shutdown();
      return 1;
    }
    RCLCPP_INFO(node->get_logger(), "Opening gripper...");
    openGripperForInitialize(node->get_logger(),
      node->declare_parameter<std::string>("gripper_calibration_file", ""));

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
