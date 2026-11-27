// 果実グリッパ (Dynamixel XH430-V350, ID 1) の制御とキャリブレーション値の読み書き。
// dynamixel_angle_cli (キャリブレーション用CLI)、bottom_insert、initialize_harvesting で共用する。
//
// 制御モードは「電流制御付き位置制御」(Operating Mode 5)。目標位置へ動くが、出す力は
// Goal Current までに制限される。把持 (grip) では全閉より overdrive_ticks 奥を目標にして
// grip_current で閉じ、止まった位置と電流から判定する:
//   Hardware Error                                   → ERROR
//   全閉から empty_margin_ticks 以内で停止               → EMPTY
//   全閉より手前で停止し |電流| >= hold_current_ratio*目標 → GRASPED
//   全閉より手前で停止したが電流が低い                     → UNCERTAIN
//
// 位置: Mode 5 では Present Position が回転数込みになる。connect() 時に1回転単位のオフセットを決め、
// このクラスの位置は常に angle_min_deg から1回転の範囲 (既定 -180〜180 deg = -2048〜2047) で扱う。
// キャリブレーションファイルの位置もこの座標。
// move_to は angle_min_deg〜angle_max_deg の外の指令を打ち間違いとみなして拒否する (切り詰めない)。
//
// キャリブレーション値は YAML (既定 ~/.ros/gripper_calibration.yaml) に保存する。
// install/ 以下ではないので colcon build で上書きされず、ビルドし直さなくても反映される。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace dynamixel
{
class PortHandler;
class PacketHandler;
}

namespace dynamixel_cpp_control
{

constexpr int kGripperUnset = -99999;  // 位置の未設定値 (位置は負にもなり得るので -1 は使えない)

struct GripperConfig
{
  std::vector<std::string> ports{
    "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAO4Y9E-if00-port0",
    "/dev/ttyUSB0", "/dev/ttyUSB1"};
  int baudrate{1000000};
  int id{1};

  int open_position{kGripperUnset};    // 全開
  int closed_position{kGripperUnset};  // 全閉 (何も挟まず grip_current で閉じきった位置)
  int grip_current{100};               // 把持力 (Goal Current の生の値)
  int move_current{-1};                // 通常移動・開く時の電流 (-1 = Current Limit)
  int overdrive_ticks{100};            // 全閉のどれだけ奥を目標にするか
  int empty_margin_ticks{20};          // 全閉からこの範囲で止まれば EMPTY
  double hold_current_ratio{0.6};      // GRASPED と判定する電流の割合
  int still_ticks{2};                  // この変化量以下を「止まっている」
  double settle_sec{0.3};              // 止まった状態がこの時間続いたら判定
  double timeout_sec{3.0};             // 把持の最大待ち時間
  double move_timeout_sec{5.0};        // 移動の最大待ち時間
  int slip_ticks{15};                  // 把持後に閉方向へこれ以上動けば滑り
  double angle_min_deg{-180.0};        // move_to で許す角度の範囲 (外は動かさない)
  double angle_max_deg{180.0};
  std::string calibrated_at;           // 記録日時 (情報用)

  bool calibrated() const
  {
    return open_position != kGripperUnset && closed_position != kGripperUnset;
  }
  // move_to で許す位置の範囲 [lo, hi] (ticks)
  int range_lo() const {return static_cast<int>(std::lround(angle_min_deg * 4096.0 / 360.0));}
  int range_hi() const {return static_cast<int>(std::lround(angle_max_deg * 4096.0 / 360.0));}
  bool in_range(int position) const {return position >= range_lo() && position <= range_hi();}
};

// $HOME/.ros/gripper_calibration.yaml
std::string default_gripper_calibration_path();
// ファイルが無い・読めない場合は既定値を返し、err に理由を入れる
GripperConfig load_gripper_config(const std::string & path, std::string * err = nullptr);
bool save_gripper_config(const GripperConfig & cfg, const std::string & path,
  std::string * err = nullptr);

enum class GripOutcome { GRASPED, EMPTY, UNCERTAIN, TIMEOUT, ERROR, NOT_READY };
const char * to_string(GripOutcome o);
std::string hw_error_string(uint8_t e);

struct GripResult
{
  GripOutcome outcome{GripOutcome::NOT_READY};
  int position{0};      // 停止位置
  int to_closed{0};     // 全閉までの残り [ticks] (正 = 全閉より手前で止まった)
  int current{0};       // 停止時の電流 (raw)
  int peak_current{0};
  int goal_current{0};
  uint8_t hw_error{0};
  std::string message;
  bool grasped() const {return outcome == GripOutcome::GRASPED;}
};

struct GripperState
{
  int position{0};
  int current{0};
  uint8_t hw_error{0};
};

class Gripper
{
public:
  explicit Gripper(GripperConfig cfg);
  ~Gripper();  // ポートを閉じる (トルクはONのまま。把持物を落とさないため)
  Gripper(const Gripper &) = delete;
  Gripper & operator=(const Gripper &) = delete;

  // ポートを開き (ports を順に試し、ID が ping に応答したものを使う)、
  // Mode 5 にして現在位置で保持する。他プロセスが同じポートを使っていたら失敗する。
  bool connect(std::string * err = nullptr);
  void disconnect();
  bool connected() const {return port_ != nullptr;}
  const std::string & port_name() const {return port_name_;}

  const GripperConfig & config() const {return cfg_;}
  GripperConfig & config() {return cfg_;}
  int current_limit() const {return current_limit_;}
  int move_current() const;
  int32_t turn_offset() const {return turn_offset_;}

  std::optional<GripperState> read_state(std::string * err = nullptr);

  // 目標位置 (このクラスの座標) へ current で移動し、到達まで待つ。
  // angle_min_deg〜angle_max_deg の外なら動かさずに false
  bool move_to(int position, int current, std::string * msg = nullptr);
  // 全開へ (要キャリブレーション)
  bool open(std::string * msg = nullptr);
  // 把持して判定。current <= 0 なら config の grip_current
  GripResult grip(int current = 0);
  // 直前の grip() 以降も把持を保っているか (滑り・電流低下を検出)
  bool still_holding(std::string * why = nullptr);
  int last_grip_position() const {return last_grip_position_;}

private:
  void check(int comm_result, uint8_t dxl_error, const std::string & what);
  int32_t read_raw_position();
  int16_t read_current();
  uint8_t read_hw_error();
  void write_goal_current(int current);
  void write_goal_position(int position);
  void update_turn_offset(int32_t raw);

  GripperConfig cfg_;
  dynamixel::PortHandler * port_{nullptr};
  dynamixel::PacketHandler * packet_{nullptr};
  std::string port_name_;
  int lock_fd_{-1};
  int current_limit_{0};
  int32_t turn_offset_{0};
  int last_grip_position_{kGripperUnset};
  int last_grip_current_{0};
};

}  // namespace dynamixel_cpp_control
