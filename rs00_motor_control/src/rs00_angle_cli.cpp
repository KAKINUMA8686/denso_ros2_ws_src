// RS00 をコマンドラインから操作するノード (はさみのキャリブレーション・特性取り用)。
//
// 起動時にキャリブレーションファイル (既定 ~/.ros/rs00_scissors_calibration.yaml) を読み込む。
// co / cc で記録した全開・全閉はすぐに保存され、rs00_scissors_node も起動時に読み込む (colcon build 不要)。
// ファイルが無ければ rs00_scissors.yaml の scissors.open_angle / closed_angle / position_min / max を使う。
//
// 角度指令 (<角度>, p) は許可範囲 position_min〜max (既定 -180〜180 deg) の外なら
// 打ち間違いとみなして動かさない (切り詰めもしない)。
//
// - 起動時に現在角度を読み取り、ターミナルに表示する
// - "<角度[deg]>"  CSP位置モードでその角度へ移動 (例: "90" / "130.5")
// - "r"            現在角度・トルク・温度・故障ビット・キャリブレーション値を表示
// - "co" / "cc"    現在角度を全開 / 全閉として記録・保存
// - "save"         キャリブレーション値を保存
// - "t <トルク[Nm]> [秒]"
//       運動制御(MIT)モードで一定トルクを指令し、その後CSPでその場保持。符号で回転方向を指定する。
// - "p <目標角度[deg]> <最大トルク[Nm]> [速度[deg/s]]"
//       目標角度へゆっくり進みながら最大トルクまで押す。トルクのみ指令し、PDはノード内で計算する:
//         tau = clamp(kp*(p_ref - p) + kd*(v_ref - v), ±最大トルク)
//       p_ref は実角度から tau_max/kp 以上先行させないので、切れた瞬間に刃が飛び出さない。
// - "c [tau_cut[Nm]] [速度[deg/s]]"
//       切断シーケンス (rs00_scissors_node の scissors/cut と同じ処理)。
//       開く → 低トルクで閉じる → 接触検出 → tau_cut までトルクを上げて切断 → 開く
// - "o"            scissors.open_angle へ移動
// - "q"            終了
//
// 処理は Rs00Controller (rs00_scissors_node と共通)。パラメータは rs00_scissors.yaml を渡せる。
//
// 使い方 (stdinを使うので ros2 launch ではなく ros2 run で起動する):
//   ros2 run rs00_motor_control rs00_angle_cli --ros-args \
//     --params-file $(ros2 pkg prefix rs00_motor_control)/share/rs00_motor_control/config/rs00_scissors.yaml

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "rs00_motor_control/ros_params.hpp"
#include "rs00_motor_control/rs00_calibration.hpp"
#include "rs00_motor_control/rs00_controller.hpp"

#include <poll.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

using namespace std::chrono_literals;
using rs00_motor_control::Rs00Controller;

namespace
{
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kDegToRad = M_PI / 180.0;

std::string now_string()
{
  const std::time_t t = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", std::localtime(&t));
  return buf;
}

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

class Rs00AngleCli : public rclcpp::Node
{
public:
  Rs00AngleCli()
  : Node("rs00_angle_cli")
  {
    auto cfg = rs00_motor_control::declare_config(*this);
    rs00_motor_control::declare_cut_params(*this);
    calib_path_ = this->declare_parameter<std::string>("calibration_file", "");
    if (calib_path_.empty()) {calib_path_ = rs00_motor_control::default_rs00_calibration_path();}
    std::string cerr;
    calib_ = rs00_motor_control::load_rs00_calibration(calib_path_, &cerr);
    if (!cerr.empty()) {
      RCLCPP_WARN(this->get_logger(), "%s。rs00_scissors.yaml の値を使います", cerr.c_str());
    }

    const double control_rate_hz = this->declare_parameter<double>("control_rate_hz", 50.0);
    torque_kd_ = this->declare_parameter<double>("torque_kd", 0.2);            // tコマンド中の速度ダンピング
    torque_default_sec_ = this->declare_parameter<double>("torque_default_sec", 1.5);
    track_kp_ = this->declare_parameter<double>("track_kp", 20.0);        // [Nm/rad] pコマンド
    track_kd_ = this->declare_parameter<double>("track_kd", 0.5);         // [Nm/(rad/s)]
    track_speed_deg_ = this->declare_parameter<double>("track_speed_deg", 30.0);  // [deg/s] 既定速度
    track_hold_sec_ = this->declare_parameter<double>("track_hold_sec", 1.0);     // 到達できない時の粘り時間

    rs00_motor_control::apply_calibration(calib_, cfg);  // 角度の基準範囲 (360 deg ずれ対策)
    ctrl_ = std::make_unique<Rs00Controller>(cfg);
    ctrl_->initialize();
    const double start_angle = ctrl_->state().angle;
    std::cout << "\n[RS00 CAN ID " << cfg.motor_can_id << " @ " << cfg.ifname << "] 起動時の現在角度: "
              << start_angle * kRadToDeg << " deg (" << start_angle << " rad, 回転オフセット "
              << ctrl_->angle_offset() * kRadToDeg << " deg)\n"
              << "キャリブレーションファイル: " << calib_path_ << std::endl;
    print_calibration();
    if (ctrl_->out_of_safety_range()) {
      std::cout << "  ※ 現在角度が安全範囲の外です。その場で保持しています (勝手には動かしません)"
                << std::endl;
    }

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_state", 10);

    // CSP中は LOC_REF を周期的に書き込む (フィードバック取得のポーリングも兼ねる)
    const auto period = std::chrono::duration<double>(1.0 / control_rate_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this] {
        ctrl_->poll();
        publish_joint_state();
      });

    input_thread_ = std::thread([this] {input_loop();});
  }

  ~Rs00AngleCli() override
  {
    if (input_thread_.joinable()) {
      input_thread_.join();
    }
  }

private:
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

  // 切断パラメータ (ROSパラメータ + キャリブレーション)
  rs00_motor_control::CutParams cut_params()
  {
    auto prm = rs00_motor_control::get_cut_params(*this);
    rs00_motor_control::apply_calibration(calib_, prm);
    return prm;
  }

  void print_calibration()
  {
    const auto prm = cut_params();
    std::cout << "  全開 " << prm.open_angle * kRadToDeg << " deg, 全閉 " << prm.closed_angle * kRadToDeg
              << " deg " << (calib_.calibrated() ? "(キャリブレーション " + calib_.calibrated_at + ")" :
                 std::string("(rs00_scissors.yaml の値。co / cc で記録してください)")) << "\n"
              << "  角度指令の許可範囲: " << ctrl_->command_lo() * kRadToDeg << " 〜 "
              << ctrl_->command_hi() * kRadToDeg << " deg (切断中は全開〜全閉 ±"
              << prm.range_margin * kRadToDeg << " deg)" << std::endl;
  }

  void save()
  {
    calib_.calibrated_at = now_string();
    std::string err;
    if (rs00_motor_control::save_rs00_calibration(calib_, calib_path_, &err)) {
      std::cout << "  保存しました: " << calib_path_ << std::endl;
    } else {
      std::cout << "  保存に失敗: " << err << std::endl;
    }
  }

  void record(bool open)
  {
    const double a = ctrl_->state().angle;
    // 片方だけ記録したときは、もう片方を今の値 (yaml) で埋めておく
    const auto prm = cut_params();
    if (!std::isfinite(calib_.open_angle)) {calib_.open_angle = prm.open_angle;}
    if (!std::isfinite(calib_.closed_angle)) {calib_.closed_angle = prm.closed_angle;}
    (open ? calib_.open_angle : calib_.closed_angle) = a;
    std::cout << "  " << (open ? "全開" : "全閉") << " = " << a * kRadToDeg << " deg (" << a
              << " rad) を記録しました" << std::endl;
    if (std::abs(calib_.open_angle - calib_.closed_angle) < 5.0 * kDegToRad) {
      std::cout << "  ※ 全開と全閉が 5 deg 未満しか離れていません。もう片方も記録し直してください"
                << std::endl;
    }
    save();
    print_calibration();
  }

  void print_present()
  {
    const auto st = ctrl_->state();
    std::cout << "現在角度: " << st.angle * kRadToDeg << " deg (" << st.angle << " rad), トルク "
              << st.actual_torque << " Nm, 温度 " << st.temperature << " ℃, faults: "
              << Rs00Controller::fault_string(ctrl_->faults()) << std::endl;
    print_calibration();
  }

  // 許可範囲の外なら理由を表示して true
  bool reject_out_of_range(double deg)
  {
    const double rad = deg * kDegToRad;
    if (ctrl_->in_command_range(rad)) {return false;}
    std::cout << "  " << deg << " deg は許可範囲 " << ctrl_->command_lo() * kRadToDeg << " 〜 "
              << ctrl_->command_hi() * kRadToDeg
              << " deg の外です。動かしません (打ち間違いでないか確認してください)" << std::endl;
    return true;
  }

  void move_to(double deg)
  {
    if (reject_out_of_range(deg)) {return;}
    const double rad = deg * kDegToRad;
    std::cout << "  -> " << deg << " deg へ移動中..." << std::endl;
    const bool ok = ctrl_->move_to(rad, 3.0, [] {return !rclcpp::ok();});
    const auto st = ctrl_->state();
    std::cout << (ok ? "  到達: " : "  タイムアウト: ") << st.angle * kRadToDeg << " deg ("
              << st.angle << " rad), トルク " << st.actual_torque << " Nm, 温度 "
              << st.temperature << " ℃" << std::endl;
  }

  void print_track_result(const rs00_motor_control::TrackResult & r, const char * ok_label)
  {
    std::cout << "  " << (r.aborted ? "中断(" + r.message + "): " : std::string(ok_label))
              << "角度 " << r.final_angle * kRadToDeg << " deg, 最大トルク " << r.peak_effort
              << " Nm, 温度 " << r.temperature << " ℃ (この角度で保持中)" << std::endl;
  }

  void torque_push(double torque, double sec)
  {
    const double tmax = ctrl_->config().torque_max;
    if (std::abs(torque) > tmax) {
      std::cout << "  " << torque << " Nm は上限 ±" << tmax << " Nm を超えるので制限します"
                << " (torque_max パラメータで変更可)" << std::endl;
    }
    std::cout << "  トルク " << std::clamp(torque, -tmax, tmax) << " Nm を "
              << std::clamp(sec, 0.1, 5.0) << " 秒間指令します..." << std::endl;
    const auto r = ctrl_->torque_push(torque, sec, torque_kd_, [] {return !rclcpp::ok();});
    print_track_result(r, "完了: ");
  }

  void track_push(double target_deg, double tau_max, double speed_deg)
  {
    if (reject_out_of_range(target_deg)) {return;}
    const double start = ctrl_->state().angle;
    const double speed = std::clamp(std::abs(speed_deg), 1.0, 360.0) * kDegToRad;
    std::cout << "  " << start * kRadToDeg << " -> " << target_deg << " deg を "
              << speed * kRadToDeg << " deg/s, 最大トルク " << std::abs(tau_max)
              << " Nm で移動します..." << std::endl;
    const auto r = ctrl_->track_push(target_deg * kDegToRad, tau_max, speed, track_kp_, track_kd_,
        track_hold_sec_, [] {return !rclcpp::ok();});
    print_track_result(r, r.reached ? "到達: " : "終了(未到達): ");
  }

  void cut(double tau_cut, double speed_deg)
  {
    auto prm = cut_params();
    if (tau_cut > 0.0) {prm.tau_cut = tau_cut;}
    if (speed_deg > 0.0) {prm.close_speed = speed_deg * kDegToRad;}
    if (auto err = rs00_motor_control::validate_cut_params(prm, ctrl_->config()); !err.empty()) {
      std::cout << "  " << err << " (co / cc でキャリブレーションするか、--params-file で"
                << " rs00_scissors.yaml を渡してください)" << std::endl;
      return;
    }
    const double dir = prm.closed_angle >= prm.open_angle ? 1.0 : -1.0;
    const double push_to = prm.closed_angle + dir * std::abs(prm.overdrive);
    std::cout << "  切断: " << prm.open_angle * kRadToDeg << " → " << prm.closed_angle * kRadToDeg
              << " deg (当たったら強押し、トルクが " << prm.cut_drop_torque << " Nm 以上急低下 + "
              << prm.cut_jump * kRadToDeg << " deg 前進 or 速度 " << prm.cut_spike_speed * kRadToDeg
              << " deg/s 以上で切断判定、壁 "
              << push_to * kRadToDeg << " deg), " << prm.close_speed * kRadToDeg << " deg/s, tau " << prm.tau_free
              << " → " << prm.tau_cut << " Nm" << std::endl;
    auto last = rs00_motor_control::CutPhase::DONE;
    const auto r = ctrl_->cut(prm,
        [&](const rs00_motor_control::CutFeedback & f) {
          if (f.phase != last) {
            std::cout << "    [" << rs00_motor_control::to_string(f.phase) << "] 角度 "
                      << f.angle * kRadToDeg << " deg, トルク " << f.effort << " Nm" << std::endl;
            last = f.phase;
          }
        },
        [] {return !rclcpp::ok();});
    std::cout << "  結果: " << rs00_motor_control::to_string(r.outcome) << " (" << r.message
              << ")\n    接触角度 "
              << (std::isnan(r.contact_angle) ? std::string("-") :
                  std::to_string(r.contact_angle * kRadToDeg) + " deg")
              << ", 終了角度 " << r.final_angle * kRadToDeg << " deg, 最大トルク " << r.peak_effort
              << " Nm, 温度 " << r.temperature << " ℃, faults: "
              << Rs00Controller::fault_string(r.faults) << std::endl;
    write_cut_log(r);
  }

  // 切断中の記録を ~/.ros/rs00_cut_logs/cut_YYYYmmdd_HHMMSS.csv に書く (判定の調整用)
  static void write_cut_log(const rs00_motor_control::CutResult & r)
  {
    if (r.trace.empty()) {return;}
    const char * home = std::getenv("HOME");
    const std::filesystem::path dir = std::filesystem::path(home ? home : ".") / ".ros" / "rs00_cut_logs";
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    char name[64];
    const std::time_t now = std::time(nullptr);
    std::strftime(name, sizeof(name), "cut_%Y%m%d_%H%M%S.csv", std::localtime(&now));
    const auto path = dir / name;
    std::ofstream f(path);
    if (!f) {
      std::cout << "    (ログを書けませんでした: " << path << ")" << std::endl;
      return;
    }
    f << "# " << rs00_motor_control::to_string(r.outcome) << ": " << r.message << "\n";
    f << "t,phase,angle_deg,omega_dps,tau_cmd,tau_meas,tau_f,tau_cap,p_ref_deg\n";
    for (const auto & s : r.trace) {
      f << s.t << ',' << rs00_motor_control::to_string(static_cast<rs00_motor_control::CutPhase>(s.phase))
        << ',' << s.angle * kRadToDeg << ',' << s.omega * kRadToDeg << ',' << s.tau_cmd << ','
        << s.tau_meas << ',' << s.tau_f << ',' << s.tau_cap << ',' << s.p_ref * kRadToDeg << '\n';
    }
    std::cout << "    ログ: " << path.string() << std::endl;
  }

  void input_loop()
  {
    std::cout << "目標角度[deg]を入力してください (許可範囲 " << ctrl_->command_lo() * kRadToDeg << "〜"
              << ctrl_->command_hi() * kRadToDeg << ", r=状態表示, q=終了)\n"
              << "  co / cc で現在角度を全開 / 全閉として記録・保存、save で保存\n"
              << "  t <トルク[Nm]> [秒] でトルク直接指令 (例: t 3 / t -3 2)\n"
              << "  p <角度[deg]> <最大トルク[Nm]> [速度deg/s] でゆっくり強く押す (例: p -40 5 20)\n"
              << "  c [tau_cut[Nm]] [速度deg/s] で切断シーケンス (例: c / c 3 20)\n"
              << "  o で scissors.open_angle へ開く" << std::endl;
    std::string line;
    while (rclcpp::ok()) {
      if (ctrl_->angle_jumped()) {
        std::cout << "  !! 角度の読み取りが " << ctrl_->angle_jump_deg()
                  << " deg 飛びました。モータは脱力しています。CLIを終了し、RS00 の電源を入れ直してください"
                  << std::endl;
      }
      std::cout << "目標角度[deg] > " << std::flush;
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
      if (line == "q" || line == "quit" || line == "exit") {
        break;
      } else if (line == "r") {
        print_present();
        continue;
      } else if (line == "o") {
        move_to(cut_params().open_angle * kRadToDeg);
        continue;
      } else if (line == "co" || line == "cc") {
        record(line == "co");
        continue;
      } else if (line == "save") {
        save();
        continue;
      }
      char extra = 0;
      if (line == "c" || line.rfind("c ", 0) == 0) {
        double tau = 0.0, spd = 0.0;
        const int n = line.size() > 2 ?
          std::sscanf(line.c_str() + 2, "%lf %lf %c", &tau, &spd, &extra) : 0;
        if (n >= 0 && n <= 2 && std::isfinite(tau) && std::isfinite(spd)) {
          cut(tau, spd);
        } else {
          std::cout << "  書式: c [tau_cut[Nm]] [速度deg/s]  (例: c / c 3 20)" << std::endl;
        }
        continue;
      }
      if (line.rfind("p ", 0) == 0) {
        double deg = 0.0, tau = 0.0, spd = track_speed_deg_;
        const int n = std::sscanf(line.c_str() + 2, "%lf %lf %lf %c", &deg, &tau, &spd, &extra);
        if ((n == 2 || n == 3) && std::isfinite(deg) && std::isfinite(tau) && std::isfinite(spd)) {
          track_push(deg, tau, spd);
        } else {
          std::cout << "  書式: p <角度[deg]> <最大トルク[Nm]> [速度deg/s]  (例: p -40 5 20)"
                    << std::endl;
        }
        continue;
      }
      if (line.rfind("t ", 0) == 0) {
        double torque = 0.0, sec = torque_default_sec_;
        const int n = std::sscanf(line.c_str() + 2, "%lf %lf %c", &torque, &sec, &extra);
        if ((n == 1 || n == 2) && std::isfinite(torque) && std::isfinite(sec)) {
          torque_push(torque, sec);
        } else {
          std::cout << "  書式: t <トルク[Nm]> [秒]  (例: t 3 / t -3 2)" << std::endl;
        }
        continue;
      }
      try {
        size_t pos = 0;
        const double deg = std::stod(line, &pos);
        if (pos != line.size() || !std::isfinite(deg)) {
          throw std::invalid_argument("bad number");
        }
        move_to(deg);
      } catch (const std::invalid_argument &) {
        std::cout << "  数値 (deg) を入力してください: \"" << line << "\"" << std::endl;
      } catch (const std::out_of_range &) {
        std::cout << "  数値が大きすぎます: \"" << line << "\"" << std::endl;
      }
    }
    rclcpp::shutdown();
  }

  std::unique_ptr<Rs00Controller> ctrl_;
  rs00_motor_control::Rs00Calibration calib_;
  std::string calib_path_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread input_thread_;

  double torque_kd_{0.2}, torque_default_sec_{1.5};
  double track_kp_{20.0}, track_kd_{0.5}, track_speed_deg_{30.0}, track_hold_sec_{1.0};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<Rs00AngleCli>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("rs00_angle_cli"), "起動失敗: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
