#include "dynamixel_cpp_control/gripper.hpp"

#include <dynamixel_sdk/dynamixel_sdk.h>
#include <yaml-cpp/yaml.h>

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;

namespace dynamixel_cpp_control
{

namespace
{
constexpr uint16_t ADDR_OPERATING_MODE = 11;
constexpr uint16_t ADDR_CURRENT_LIMIT = 38;
constexpr uint16_t ADDR_TORQUE_ENABLE = 64;
constexpr uint16_t ADDR_HARDWARE_ERROR = 70;
constexpr uint16_t ADDR_GOAL_CURRENT = 102;
constexpr uint16_t ADDR_GOAL_POSITION = 116;
constexpr uint16_t ADDR_PRESENT_CURRENT = 126;
constexpr uint16_t ADDR_PRESENT_POSITION = 132;
constexpr uint8_t CURRENT_BASED_POSITION_MODE = 5;
constexpr int TICKS_PER_REV = 4096;

using Clock = std::chrono::steady_clock;
double since(Clock::time_point t) {return std::chrono::duration<double>(Clock::now() - t).count();}

void set_err(std::string * err, const std::string & msg)
{
  if (err) {*err = msg;}
}

template<typename T>
void read_key(const YAML::Node & n, const char * key, T & out)
{
  if (n[key]) {out = n[key].as<T>();}
}
}  // namespace

const char * to_string(GripOutcome o)
{
  switch (o) {
    case GripOutcome::GRASPED: return "GRASPED";
    case GripOutcome::EMPTY: return "EMPTY";
    case GripOutcome::UNCERTAIN: return "UNCERTAIN";
    case GripOutcome::TIMEOUT: return "TIMEOUT";
    case GripOutcome::ERROR: return "ERROR";
    case GripOutcome::NOT_READY: return "NOT_READY";
  }
  return "?";
}

std::string hw_error_string(uint8_t e)
{
  if (e == 0) {return "none";}
  std::string s;
  auto add = [&](uint8_t bit, const char * name) {
      if (e & bit) {
        if (!s.empty()) {s += ",";}
        s += name;
      }
    };
  add(0x01, "InputVoltage");
  add(0x04, "Overheating");
  add(0x08, "MotorEncoder");
  add(0x10, "ElectricalShock");
  add(0x20, "Overload");
  return s;
}

// ---------------- キャリブレーションファイル ----------------

std::string default_gripper_calibration_path()
{
  const char * home = std::getenv("HOME");
  return std::string(home ? home : ".") + "/.ros/gripper_calibration.yaml";
}

GripperConfig load_gripper_config(const std::string & path, std::string * err)
{
  GripperConfig c;
  try {
    const YAML::Node root = YAML::LoadFile(path);
    const YAML::Node g = root["gripper"];
    if (!g) {
      set_err(err, path + " に gripper: がありません");
      return c;
    }
    if (g["ports"]) {c.ports = g["ports"].as<std::vector<std::string>>();}
    read_key(g, "baudrate", c.baudrate);
    read_key(g, "id", c.id);
    read_key(g, "open_position", c.open_position);
    read_key(g, "closed_position", c.closed_position);
    read_key(g, "grip_current", c.grip_current);
    read_key(g, "move_current", c.move_current);
    read_key(g, "overdrive_ticks", c.overdrive_ticks);
    read_key(g, "empty_margin_ticks", c.empty_margin_ticks);
    read_key(g, "hold_current_ratio", c.hold_current_ratio);
    read_key(g, "still_ticks", c.still_ticks);
    read_key(g, "settle_sec", c.settle_sec);
    read_key(g, "timeout_sec", c.timeout_sec);
    read_key(g, "move_timeout_sec", c.move_timeout_sec);
    read_key(g, "slip_ticks", c.slip_ticks);
    read_key(g, "angle_min_deg", c.angle_min_deg);
    read_key(g, "angle_max_deg", c.angle_max_deg);
    read_key(g, "calibrated_at", c.calibrated_at);
  } catch (const YAML::BadFile &) {
    set_err(err, path + " がありません (dynamixel_angle_cli でキャリブレーションしてください)");
    return GripperConfig{};
  } catch (const YAML::Exception & e) {
    set_err(err, path + " の読み込みに失敗: " + e.what());
    return GripperConfig{};
  }
  return c;
}

bool save_gripper_config(const GripperConfig & c, const std::string & path, std::string * err)
{
  // ディレクトリが無ければ作る (~/.ros)
  const auto slash = path.find_last_of('/');
  if (slash != std::string::npos) {
    ::mkdir(path.substr(0, slash).c_str(), 0755);
  }
  YAML::Emitter out;
  out.SetDoublePrecision(6);
  out << YAML::BeginMap << YAML::Key << "gripper" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "id" << YAML::Value << c.id;
  out << YAML::Key << "baudrate" << YAML::Value << c.baudrate;
  out << YAML::Key << "ports" << YAML::Value << YAML::Flow << c.ports;
  out << YAML::Key << "open_position" << YAML::Value << c.open_position;
  out << YAML::Key << "closed_position" << YAML::Value << c.closed_position;
  out << YAML::Key << "grip_current" << YAML::Value << c.grip_current;
  out << YAML::Key << "move_current" << YAML::Value << c.move_current;
  out << YAML::Key << "overdrive_ticks" << YAML::Value << c.overdrive_ticks;
  out << YAML::Key << "empty_margin_ticks" << YAML::Value << c.empty_margin_ticks;
  out << YAML::Key << "hold_current_ratio" << YAML::Value << c.hold_current_ratio;
  out << YAML::Key << "still_ticks" << YAML::Value << c.still_ticks;
  out << YAML::Key << "settle_sec" << YAML::Value << c.settle_sec;
  out << YAML::Key << "timeout_sec" << YAML::Value << c.timeout_sec;
  out << YAML::Key << "move_timeout_sec" << YAML::Value << c.move_timeout_sec;
  out << YAML::Key << "slip_ticks" << YAML::Value << c.slip_ticks;
  out << YAML::Key << "angle_min_deg" << YAML::Value << c.angle_min_deg;
  out << YAML::Key << "angle_max_deg" << YAML::Value << c.angle_max_deg;
  out << YAML::Key << "calibrated_at" << YAML::Value << c.calibrated_at;
  out << YAML::EndMap << YAML::EndMap;

  // 書きかけのファイルを残さないよう、一時ファイルに書いてから置き換える
  const std::string tmp = path + ".tmp";
  {
    std::ofstream f(tmp);
    if (!f) {
      set_err(err, tmp + " を書き込めません");
      return false;
    }
    f << "# 果実グリッパ (Dynamixel) のキャリブレーション。\n"
      << "# dynamixel_angle_cli の co / cc / cal / save で更新される。位置は Gripper クラスの座標 (ticks)。\n"
      << "# 電流は Goal Current の生の値。grip_current を変えたら cal で全閉を取り直すこと。\n"
      << out.c_str() << "\n";
    if (!f) {
      set_err(err, tmp + " の書き込みに失敗");
      return false;
    }
  }
  if (std::rename(tmp.c_str(), path.c_str()) != 0) {
    set_err(err, path + " へ置き換えられません");
    return false;
  }
  return true;
}

// ---------------- Gripper ----------------

Gripper::Gripper(GripperConfig cfg)
: cfg_(std::move(cfg)) {}

Gripper::~Gripper() {disconnect();}

void Gripper::disconnect()
{
  if (port_) {
    port_->closePort();
    delete port_;
    port_ = nullptr;
  }
  if (lock_fd_ >= 0) {
    ::flock(lock_fd_, LOCK_UN);
    ::close(lock_fd_);
    lock_fd_ = -1;
  }
}

void Gripper::check(int comm_result, uint8_t dxl_error, const std::string & what)
{
  if (comm_result != COMM_SUCCESS) {
    throw std::runtime_error(what + " 失敗: " + packet_->getTxRxResult(comm_result));
  }
  (void)dxl_error;  // Hardware Error はアドレス70で別途見る
}

bool Gripper::connect(std::string * err)
{
  disconnect();
  packet_ = dynamixel::PacketHandler::getPacketHandler(2.0);
  std::string tried;
  for (const auto & name : cfg_.ports) {
    if (::access(name.c_str(), F_OK) != 0) {continue;}
    // 同じポートを他プロセス (他のノードやCLI) と同時に使うと通信が衝突するのでロックする
    const int fd = ::open(name.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
      tried += " " + name + "(open失敗)";
      continue;
    }
    if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
      ::close(fd);
      tried += " " + name + "(他のプロセスが使用中)";
      continue;
    }
    auto * ph = dynamixel::PortHandler::getPortHandler(name.c_str());
    if (!ph->openPort() || !ph->setBaudRate(cfg_.baudrate)) {
      delete ph;
      ::flock(fd, LOCK_UN);
      ::close(fd);
      tried += " " + name + "(ボーレート設定失敗)";
      continue;
    }
    uint16_t model = 0;
    uint8_t e = 0;
    if (packet_->ping(ph, static_cast<uint8_t>(cfg_.id), &model, &e) != COMM_SUCCESS) {
      ph->closePort();
      delete ph;
      ::flock(fd, LOCK_UN);
      ::close(fd);
      tried += " " + name + "(ID " + std::to_string(cfg_.id) + " 応答なし)";
      continue;
    }
    port_ = ph;
    port_name_ = name;
    lock_fd_ = fd;
    break;
  }
  if (!port_) {
    set_err(err, "グリッパに接続できません:" + (tried.empty() ? std::string(" ポートがありません") : tried));
    return false;
  }

  try {
    const uint8_t id = static_cast<uint8_t>(cfg_.id);
    uint8_t e = 0;
    uint16_t lim = 0;
    check(packet_->read2ByteTxRx(port_, id, ADDR_CURRENT_LIMIT, &lim, &e), e, "Current Limit 読み取り");
    current_limit_ = lim;

    // Operating Mode は EEPROM でトルクOFF時のみ書き込める。既に Mode 5 なら触らない
    // (把持中にトルクが抜けないように)
    uint8_t mode = 0;
    check(packet_->read1ByteTxRx(port_, id, ADDR_OPERATING_MODE, &mode, &e), e, "Operating Mode 読み取り");
    if (mode != CURRENT_BASED_POSITION_MODE) {
      check(packet_->write1ByteTxRx(port_, id, ADDR_TORQUE_ENABLE, 0, &e), e, "トルクOFF");
      check(packet_->write1ByteTxRx(port_, id, ADDR_OPERATING_MODE, CURRENT_BASED_POSITION_MODE, &e),
        e, "Operating Mode 書き込み");
    }
    // 現在位置で保持してトルクON (動かない)
    const int32_t raw = read_raw_position();
    update_turn_offset(raw);
    write_goal_current(move_current());
    check(packet_->write4ByteTxRx(port_, id, ADDR_GOAL_POSITION, static_cast<uint32_t>(raw), &e), e,
      "Goal Position 書き込み");
    check(packet_->write1ByteTxRx(port_, id, ADDR_TORQUE_ENABLE, 1, &e), e, "トルクON");
  } catch (const std::runtime_error & ex) {
    set_err(err, ex.what());
    disconnect();
    return false;
  }
  return true;
}

int Gripper::move_current() const
{
  return cfg_.move_current < 0 ? current_limit_ : std::min(cfg_.move_current, current_limit_);
}

void Gripper::update_turn_offset(int32_t raw)
{
  // 座標の1回転は angle_min_deg から始まる (既定 -180 deg → -2048〜2047)
  const int32_t lo = cfg_.range_lo();
  const int32_t d = raw - lo;
  const int32_t turns = (d >= 0) ? d / TICKS_PER_REV : -((-d + TICKS_PER_REV - 1) / TICKS_PER_REV);
  turn_offset_ = turns * TICKS_PER_REV;
}

int32_t Gripper::read_raw_position()
{
  uint32_t v = 0;
  uint8_t e = 0;
  check(packet_->read4ByteTxRx(port_, static_cast<uint8_t>(cfg_.id), ADDR_PRESENT_POSITION, &v, &e), e,
    "Present Position 読み取り");
  return static_cast<int32_t>(v);
}

int16_t Gripper::read_current()
{
  uint16_t v = 0;
  uint8_t e = 0;
  check(packet_->read2ByteTxRx(port_, static_cast<uint8_t>(cfg_.id), ADDR_PRESENT_CURRENT, &v, &e), e,
    "Present Current 読み取り");
  return static_cast<int16_t>(v);
}

uint8_t Gripper::read_hw_error()
{
  uint8_t v = 0, e = 0;
  check(packet_->read1ByteTxRx(port_, static_cast<uint8_t>(cfg_.id), ADDR_HARDWARE_ERROR, &v, &e), e,
    "Hardware Error Status 読み取り");
  return v;
}

void Gripper::write_goal_current(int current)
{
  uint8_t e = 0;
  const int c = std::clamp(current, 0, current_limit_);
  check(packet_->write2ByteTxRx(port_, static_cast<uint8_t>(cfg_.id), ADDR_GOAL_CURRENT,
    static_cast<uint16_t>(c), &e), e, "Goal Current 書き込み");
}

void Gripper::write_goal_position(int position)
{
  uint8_t e = 0;
  check(packet_->write4ByteTxRx(port_, static_cast<uint8_t>(cfg_.id), ADDR_GOAL_POSITION,
    static_cast<uint32_t>(position + turn_offset_), &e), e, "Goal Position 書き込み");
}

std::optional<GripperState> Gripper::read_state(std::string * err)
{
  if (!port_) {
    set_err(err, "未接続");
    return std::nullopt;
  }
  try {
    GripperState s;
    s.position = read_raw_position() - turn_offset_;
    s.current = read_current();
    s.hw_error = read_hw_error();
    return s;
  } catch (const std::runtime_error & ex) {
    set_err(err, ex.what());
    return std::nullopt;
  }
}

bool Gripper::move_to(int position, int current, std::string * msg)
{
  if (!port_) {
    set_err(msg, "未接続");
    return false;
  }
  // 範囲外の指令は打ち間違いとみなして動かさない (ハンドを壊さないため)
  if (!cfg_.in_range(position)) {
    set_err(msg, "position " + std::to_string(position) + " は許可範囲 [" +
      std::to_string(cfg_.range_lo()) + ", " + std::to_string(cfg_.range_hi()) +
      "] の外なので動かしません");
    return false;
  }
  try {
    write_goal_current(current);
    write_goal_position(position);
    constexpr int kTolTicks = 10;  // 約0.9deg
    const auto t0 = Clock::now();
    int32_t p = read_raw_position() - turn_offset_;
    while (std::abs(p - position) > kTolTicks && since(t0) < cfg_.move_timeout_sec) {
      std::this_thread::sleep_for(30ms);
      p = read_raw_position() - turn_offset_;
    }
    const bool ok = std::abs(p - position) <= kTolTicks;
    set_err(msg, std::string(ok ? "到達" : "タイムアウト") + ": position " + std::to_string(p) +
      " (目標 " + std::to_string(position) + ")");
    last_grip_position_ = kGripperUnset;
    return ok;
  } catch (const std::runtime_error & ex) {
    set_err(msg, ex.what());
    return false;
  }
}

bool Gripper::open(std::string * msg)
{
  if (!cfg_.calibrated()) {
    set_err(msg, "全開・全閉が未キャリブレーションです");
    return false;
  }
  return move_to(cfg_.open_position, move_current(), msg);
}

GripResult Gripper::grip(int current)
{
  GripResult r;
  if (!port_) {
    r.message = "未接続";
    return r;
  }
  if (!cfg_.calibrated()) {
    r.message = "全開・全閉が未キャリブレーションです";
    return r;
  }
  const int open = cfg_.open_position, closed = cfg_.closed_position;
  if (std::abs(open - closed) < 3 * cfg_.empty_margin_ticks) {
    r.message = "全開と全閉が近すぎます";
    return r;
  }
  if (current <= 0) {current = cfg_.grip_current;}
  current = std::clamp(current, 1, current_limit_);
  r.goal_current = current;
  const int dir = closed > open ? 1 : -1;
  const int goal = closed + dir * cfg_.overdrive_ticks;

  try {
    write_goal_current(current);
    write_goal_position(goal);

    r.outcome = GripOutcome::TIMEOUT;
    const auto t0 = Clock::now();
    auto still_since = t0;
    int32_t prev = read_raw_position() - turn_offset_;
    int32_t pos = prev;
    int16_t cur = 0;
    while (true) {
      std::this_thread::sleep_for(20ms);
      pos = read_raw_position() - turn_offset_;
      cur = read_current();
      r.peak_current = std::max(r.peak_current, std::abs(static_cast<int>(cur)));
      r.hw_error = read_hw_error();
      if (r.hw_error != 0) {
        r.outcome = GripOutcome::ERROR;
        r.message = "Hardware Error: " + hw_error_string(r.hw_error);
        break;
      }
      if (std::abs(pos - prev) > cfg_.still_ticks) {still_since = Clock::now();}
      prev = pos;
      // 動き出し前を「停止」と誤判定しないよう、最初の settle_sec は判定しない
      if (since(t0) > cfg_.settle_sec && since(still_since) >= cfg_.settle_sec) {
        const int to_closed = dir * (closed - pos);
        if (to_closed <= cfg_.empty_margin_ticks) {
          r.outcome = GripOutcome::EMPTY;
        } else if (std::abs(cur) >= cfg_.hold_current_ratio * current) {
          r.outcome = GripOutcome::GRASPED;
        } else {
          r.outcome = GripOutcome::UNCERTAIN;
        }
        break;
      }
      if (since(t0) > cfg_.timeout_sec) {
        r.message = "止まりませんでした";
        break;
      }
    }
    r.position = pos;
    r.current = cur;
    r.to_closed = dir * (closed - pos);
    last_grip_position_ = pos;
    last_grip_current_ = current;
  } catch (const std::runtime_error & ex) {
    r.outcome = GripOutcome::ERROR;
    r.message = ex.what();
  }
  return r;
}

bool Gripper::still_holding(std::string * why)
{
  if (last_grip_position_ == kGripperUnset) {
    set_err(why, "把持していません");
    return false;
  }
  const auto s = read_state(why);
  if (!s) {return false;}
  const int dir = cfg_.closed_position > cfg_.open_position ? 1 : -1;
  const int moved = dir * (s->position - last_grip_position_);  // 正 = 閉方向へ動いた
  if (s->hw_error != 0) {
    set_err(why, "Hardware Error: " + hw_error_string(s->hw_error));
    return false;
  }
  if (moved >= cfg_.slip_ticks) {
    set_err(why, "閉方向へ " + std::to_string(moved) + " ticks 動いた (滑り/落下)");
    return false;
  }
  if (std::abs(s->current) < cfg_.hold_current_ratio * last_grip_current_) {
    set_err(why, "電流が低下 (" + std::to_string(s->current) + ")");
    return false;
  }
  set_err(why, "把持を維持 (閉方向へ " + std::to_string(moved) + " ticks, 電流 " +
    std::to_string(s->current) + ")");
  return true;
}

}  // namespace dynamixel_cpp_control
