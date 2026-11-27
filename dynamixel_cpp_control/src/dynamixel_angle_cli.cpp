// 果実グリッパ (Dynamixel ID 1, XH430-V350) のキャリブレーション・試験用CLI。
//
// 起動時にキャリブレーションファイル (既定 ~/.ros/gripper_calibration.yaml) を読み込む。
// co / cc / cal で記録した値はすぐにファイルへ保存され、bottom_insert や initialize_harvesting が
// 起動時に読み込む (colcon build は不要)。
//
// コマンド:
//   <角度[deg]>   その角度へ移動 (Goal Current = move_current)。例: "90" / "130.5"
//                 許可範囲の外の角度は打ち間違いとみなして動かさない (切り詰めもしない)。
//                 許可範囲 = キャリブレーションファイルの angle_min_deg〜angle_max_deg (既定 -180〜180)
//   r             現在の角度・電流・エラーとキャリブレーション値を表示
//   co            現在位置を全開として記録・保存
//   cc            現在位置を全閉として記録・保存 (何も挟まず閉じきった位置)
//   cal [電流]    全閉の取り直し: 全開へ開き、何も挟まず [電流] (既定 grip_current) で g して、
//                 止まった位置を全閉、その電流を grip_current として保存する。
//                 grip_current を変えたら必ずこれで取り直す (押す力で閉じきる位置が変わるため)
//   o             全開へ移動
//   g [電流]      把持して判定 (GRASPED / EMPTY / UNCERTAIN / TIMEOUT / ERROR)。例: "g" / "g 150"
//   m [秒]        把持中の監視: 滑り・電流低下を検出する (既定 5 秒)
//   save          現在の設定をファイルへ保存
//   q             終了 (トルクはONのまま)
//
// 初回の手順: 角度指定で全開へ → co → 角度指定でだいたい閉じた位置へ → cc → cal
//
// 使い方 (stdinを使うので ros2 launch ではなく ros2 run で起動する):
//   ros2 run dynamixel_cpp_control dynamixel_angle_cli
//   (別ファイル: --ros-args -p calibration_file:=/path/to/file.yaml)

#include <rclcpp/rclcpp.hpp>

#include "dynamixel_cpp_control/gripper.hpp"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

using namespace std::chrono_literals;
using dynamixel_cpp_control::GripOutcome;
using dynamixel_cpp_control::Gripper;
using dynamixel_cpp_control::kGripperUnset;

namespace
{
constexpr double DEG_PER_TICK = 360.0 / 4096;
double ticks_to_deg(int ticks) {return ticks * DEG_PER_TICK;}
int deg_to_ticks(double deg) {return static_cast<int>(std::lround(deg / DEG_PER_TICK));}

std::string now_string()
{
  const std::time_t t = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", std::localtime(&t));
  return buf;
}

const char * outcome_label(GripOutcome o)
{
  switch (o) {
    case GripOutcome::GRASPED: return "GRASPED (把持できている)";
    case GripOutcome::EMPTY: return "EMPTY (何も挟んでいない)";
    case GripOutcome::UNCERTAIN: return "UNCERTAIN (途中で止まったが電流が低い)";
    case GripOutcome::TIMEOUT: return "TIMEOUT (止まらなかった)";
    case GripOutcome::ERROR: return "ERROR";
    case GripOutcome::NOT_READY: return "NOT_READY";
  }
  return "?";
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

class DynamixelAngleCli : public rclcpp::Node
{
public:
  DynamixelAngleCli()
  : Node("dynamixel_angle_cli")
  {
    calib_path_ = this->declare_parameter<std::string>("calibration_file", "");
    if (calib_path_.empty()) {calib_path_ = dynamixel_cpp_control::default_gripper_calibration_path();}
    const std::string port = this->declare_parameter<std::string>("port", "");  // 空 = ファイルの ports
    const int dxl_id = this->declare_parameter<int>("dxl_id", -1);              // -1 = ファイルの id
    current_unit_ma_ = this->declare_parameter<double>("current_unit_ma", 1.34);  // 参考表示用

    std::string err;
    auto cfg = dynamixel_cpp_control::load_gripper_config(calib_path_, &err);
    if (!err.empty()) {
      RCLCPP_WARN(this->get_logger(), "%s。既定値で起動します", err.c_str());
    }
    if (!port.empty()) {cfg.ports = {port};}
    if (dxl_id >= 0) {cfg.id = dxl_id;}

    gripper_ = std::make_unique<Gripper>(cfg);
    if (!gripper_->connect(&err)) {
      throw std::runtime_error(err);
    }
    const auto s = gripper_->read_state();
    std::cout << "\n[Dynamixel ID " << cfg.id << " @ " << gripper_->port_name() << "] 起動時の現在角度: "
              << ticks_to_deg(s ? s->position : 0) << " deg (position " << (s ? s->position : 0)
              << ", 回転オフセット " << gripper_->turn_offset() << ")\n"
              << "Current Limit " << current_str(gripper_->current_limit())
              << "。Operating Mode 5 でトルクONしました\n"
              << "キャリブレーションファイル: " << calib_path_ << std::endl;
    print_calibration();

    input_thread_ = std::thread([this] {input_loop();});
  }

  ~DynamixelAngleCli() override
  {
    if (input_thread_.joinable()) {
      input_thread_.join();
    }
  }

private:
  std::string current_str(int raw)
  {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%d (約%.0f mA)", raw, raw * current_unit_ma_);
    return buf;
  }

  void print_calibration()
  {
    const auto & c = gripper_->config();
    auto pos = [](int p) {
        return p == kGripperUnset ? std::string("未設定") :
               std::to_string(p) + " (" + std::to_string(ticks_to_deg(p)) + " deg)";
      };
    std::cout << "  全開 " << pos(c.open_position) << ", 全閉 " << pos(c.closed_position)
              << ", grip_current " << current_str(c.grip_current)
              << (c.calibrated_at.empty() ? "" : ", 記録 " + c.calibrated_at) << std::endl;
    if (!c.calibrated()) {
      std::cout << "  未キャリブレーション: 全開へ動かして co → だいたい閉じた位置で cc → cal"
                << std::endl;
    }
    double lo = 0.0, hi = 0.0;
    allowed_range_deg(lo, hi);
    std::cout << "  角度指令の許可範囲: " << lo << " 〜 " << hi << " deg" << std::endl;
  }

  void allowed_range_deg(double & lo, double & hi)
  {
    lo = gripper_->config().angle_min_deg;
    hi = gripper_->config().angle_max_deg;
  }

  void save()
  {
    gripper_->config().calibrated_at = now_string();
    std::string err;
    if (dynamixel_cpp_control::save_gripper_config(gripper_->config(), calib_path_, &err)) {
      std::cout << "  保存しました: " << calib_path_ << std::endl;
    } else {
      std::cout << "  保存に失敗: " << err << std::endl;
    }
  }

  void print_present()
  {
    std::string err;
    const auto s = gripper_->read_state(&err);
    if (!s) {
      std::cout << "  読み取り失敗: " << err << std::endl;
      return;
    }
    std::cout << "現在角度: " << ticks_to_deg(s->position) << " deg (position " << s->position
              << "), 電流 " << current_str(s->current) << ", Hardware Error: "
              << dynamixel_cpp_control::hw_error_string(s->hw_error) << std::endl;
    print_calibration();
  }

  void record(bool open)
  {
    const auto s = gripper_->read_state();
    if (!s) {
      std::cout << "  読み取り失敗" << std::endl;
      return;
    }
    (open ? gripper_->config().open_position : gripper_->config().closed_position) = s->position;
    std::cout << "  " << (open ? "全開" : "全閉") << " = position " << s->position << " ("
              << ticks_to_deg(s->position) << " deg) を記録しました" << std::endl;
    save();
  }

  void move_to(double deg)
  {
    // 範囲外は打ち間違いとみなして動かさない (端に切り詰めて動かすこともしない)
    const int goal = deg_to_ticks(deg);
    double lo = 0.0, hi = 0.0;
    allowed_range_deg(lo, hi);
    if (!gripper_->config().in_range(goal)) {
      std::cout << "  " << deg << " deg は許可範囲 " << lo << " 〜 " << hi
                << " deg の外です。動かしません (打ち間違いでないか確認してください)" << std::endl;
      return;
    }
    std::cout << "  -> " << ticks_to_deg(goal) << " deg (position " << goal << ") へ移動中..."
              << std::endl;
    std::string msg;
    gripper_->move_to(goal, gripper_->move_current(), &msg);
    std::cout << "  " << msg << std::endl;
  }

  void open()
  {
    std::string msg;
    gripper_->open(&msg);
    std::cout << "  " << msg << std::endl;
  }

  dynamixel_cpp_control::GripResult grip(int current)
  {
    const auto & c = gripper_->config();
    const int goal_current = current > 0 ? current : c.grip_current;
    std::cout << "  把持: Goal Current " << current_str(std::min(goal_current, gripper_->current_limit()))
              << " で閉じます..." << std::endl;
    const auto r = gripper_->grip(current);
    std::cout << "  結果: " << outcome_label(r.outcome)
              << (r.message.empty() ? "" : " (" + r.message + ")") << "\n";
    if (r.outcome != GripOutcome::NOT_READY) {
      std::cout << "    停止位置 " << r.position << " (" << ticks_to_deg(r.position) << " deg), 全閉まで "
                << r.to_closed << " ticks (" << r.to_closed * DEG_PER_TICK << " deg)\n"
                << "    電流 " << current_str(r.current) << " / 目標 " << current_str(r.goal_current)
                << ", 最大 " << current_str(r.peak_current) << ", Hardware Error: "
                << dynamixel_cpp_control::hw_error_string(r.hw_error) << "\n"
                << "    (この電流で押したまま保持中。o で開く / m で監視)";
    }
    std::cout << std::endl;
    return r;
  }

  void calibrate_closed(int current)
  {
    if (!gripper_->config().calibrated()) {
      std::cout << "  先に co (全開) と cc (だいたいの全閉) を記録してください" << std::endl;
      return;
    }
    std::cout << "  全閉の取り直し: 何も挟んでいないことを確認してください。全開へ開きます..."
              << std::endl;
    open();
    const auto r = grip(current);
    if (r.outcome == GripOutcome::ERROR || r.outcome == GripOutcome::NOT_READY ||
      r.outcome == GripOutcome::TIMEOUT)
    {
      std::cout << "  取り直しを中止しました (全閉は変更していません)" << std::endl;
      return;
    }
    auto & c = gripper_->config();
    c.closed_position = r.position;
    c.grip_current = r.goal_current;
    std::cout << "  全閉 = position " << r.position << " (" << ticks_to_deg(r.position)
              << " deg), grip_current = " << current_str(r.goal_current) << " を記録しました"
              << std::endl;
    save();
    open();
  }

  void monitor(double sec)
  {
    if (gripper_->last_grip_position() == kGripperUnset) {
      std::cout << "  先に g で把持してください" << std::endl;
      return;
    }
    sec = std::clamp(sec, 0.5, 60.0);
    std::cout << "  " << sec << " 秒間監視します (基準位置 " << gripper_->last_grip_position() << ")"
              << std::endl;
    const auto t0 = std::chrono::steady_clock::now();
    int k = 0;
    bool lost = false;
    while (rclcpp::ok()) {
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      if (t >= sec) {break;}
      std::string why;
      const bool ok = gripper_->still_holding(&why);
      if (k++ % 5 == 0 || !ok) {
        std::printf("    t=%4.1fs  %s%s\n", t, why.c_str(), ok ? "" : "  ←");
      }
      if (!ok) {
        lost = true;
        break;
      }
      std::this_thread::sleep_for(40ms);
    }
    std::cout << (lost ? "  把持が外れた可能性があります" : "  把持を維持しています") << std::endl;
  }

  void input_loop()
  {
    std::cout << "コマンド:\n"
              << "  <角度>   : その角度へ移動        r : 状態表示        q : 終了\n"
              << "  co / cc  : 現在位置を全開 / 全閉として記録・保存\n"
              << "  cal [電流]: 何も挟まず閉じて全閉と grip_current を取り直し・保存\n"
              << "  o        : 全開へ             g [電流] : 把持して判定\n"
              << "  m [秒]   : 把持中の監視        save : 設定を保存" << std::endl;
    std::string line;
    while (rclcpp::ok()) {
      std::cout << "gripper > " << std::flush;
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
      int ival = 0;
      double dval = 0.0;
      char extra = 0;
      auto arg_int = [&](size_t skip, int & out) {
          if (line.size() <= skip) {
            out = 0;
            return true;
          }
          return std::sscanf(line.c_str() + skip, "%d %c", &out, &extra) == 1 && out > 0;
        };
      if (line == "q" || line == "quit" || line == "exit") {
        break;
      } else if (line == "r") {
        print_present();
      } else if (line == "co") {
        record(true);
      } else if (line == "cc") {
        record(false);
      } else if (line == "save") {
        save();
      } else if (line == "o") {
        open();
      } else if (line == "cal" || line.rfind("cal ", 0) == 0) {
        if (arg_int(4, ival)) {calibrate_closed(ival);} else {
          std::cout << "  書式: cal [電流(raw, 正の整数)]" << std::endl;
        }
      } else if (line == "g" || line.rfind("g ", 0) == 0) {
        if (arg_int(2, ival)) {grip(ival);} else {
          std::cout << "  書式: g [電流(raw, 正の整数)]  (例: g 150)" << std::endl;
        }
      } else if (line == "m" || line.rfind("m ", 0) == 0) {
        dval = 5.0;
        if (line.size() <= 2 ||
          (std::sscanf(line.c_str() + 2, "%lf %c", &dval, &extra) == 1 && std::isfinite(dval)))
        {
          monitor(dval);
        } else {
          std::cout << "  書式: m [秒]  (例: m 10)" << std::endl;
        }
      } else {
        try {
          size_t pos = 0;
          const double deg = std::stod(line, &pos);
          if (pos != line.size() || !std::isfinite(deg)) {
            throw std::invalid_argument("bad number");
          }
          move_to(deg);
        } catch (const std::invalid_argument &) {
          std::cout << "  角度 (deg) かコマンドを入力してください: \"" << line << "\"" << std::endl;
        } catch (const std::out_of_range &) {
          std::cout << "  数値が大きすぎます: \"" << line << "\"" << std::endl;
        }
      }
    }
    rclcpp::shutdown();
  }

  std::unique_ptr<Gripper> gripper_;
  std::string calib_path_;
  double current_unit_ma_{1.34};
  std::thread input_thread_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<DynamixelAngleCli>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("dynamixel_angle_cli"), "起動失敗: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
