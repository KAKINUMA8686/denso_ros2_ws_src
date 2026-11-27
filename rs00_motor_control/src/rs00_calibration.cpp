#include "rs00_motor_control/rs00_calibration.hpp"

#include <yaml-cpp/yaml.h>

#include <sys/stat.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>

namespace rs00_motor_control
{

namespace
{
void set_err(std::string * err, const std::string & msg)
{
  if (err) {*err = msg;}
}
constexpr double kRadToDeg = 180.0 / M_PI;
}  // namespace

std::string default_rs00_calibration_path()
{
  const char * home = std::getenv("HOME");
  return std::string(home ? home : ".") + "/.ros/rs00_scissors_calibration.yaml";
}

Rs00Calibration load_rs00_calibration(const std::string & path, std::string * err)
{
  Rs00Calibration c;
  try {
    const YAML::Node root = YAML::LoadFile(path);
    const YAML::Node s = root["rs00_scissors"];
    if (!s) {
      set_err(err, path + " に rs00_scissors: がありません");
      return c;
    }
    if (s["open_angle"]) {c.open_angle = s["open_angle"].as<double>();}
    if (s["closed_angle"]) {c.closed_angle = s["closed_angle"].as<double>();}
    if (s["safety_margin"]) {c.safety_margin = s["safety_margin"].as<double>();}
    if (s["calibrated_at"]) {c.calibrated_at = s["calibrated_at"].as<std::string>();}
  } catch (const YAML::BadFile &) {
    set_err(err, path + " がありません (rs00_angle_cli の co / cc でキャリブレーションしてください)");
    return Rs00Calibration{};
  } catch (const YAML::Exception & e) {
    set_err(err, path + " の読み込みに失敗: " + e.what());
    return Rs00Calibration{};
  }
  return c;
}

bool save_rs00_calibration(const Rs00Calibration & c, const std::string & path, std::string * err)
{
  const auto slash = path.find_last_of('/');
  if (slash != std::string::npos) {
    ::mkdir(path.substr(0, slash).c_str(), 0755);
  }
  auto num = [](double v) {return std::isfinite(v) ? v : 0.0;};
  YAML::Emitter out;
  out.SetDoublePrecision(9);
  out << YAML::BeginMap << YAML::Key << "rs00_scissors" << YAML::Value << YAML::BeginMap;
  if (std::isfinite(c.open_angle)) {
    out << YAML::Key << "open_angle" << YAML::Value << c.open_angle;
    out << YAML::Key << "open_angle_deg" << YAML::Value << num(c.open_angle) * kRadToDeg;
  }
  if (std::isfinite(c.closed_angle)) {
    out << YAML::Key << "closed_angle" << YAML::Value << c.closed_angle;
    out << YAML::Key << "closed_angle_deg" << YAML::Value << num(c.closed_angle) * kRadToDeg;
  }
  out << YAML::Key << "safety_margin" << YAML::Value << c.safety_margin;
  out << YAML::Key << "calibrated_at" << YAML::Value << c.calibrated_at;
  out << YAML::EndMap << YAML::EndMap;

  const std::string tmp = path + ".tmp";
  {
    std::ofstream f(tmp);
    if (!f) {
      set_err(err, tmp + " を書き込めません");
      return false;
    }
    f << "# RS00 はさみのキャリブレーション。rs00_angle_cli の co / cc / save で更新される。\n"
      << "# 角度は [rad] (*_deg は確認用で、読み込みでは使わない)。\n"
      << "# safety_margin: 切断中、全開〜全閉の外側にこれ以上出たら中断する余裕 [rad]\n"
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

void apply_calibration(const Rs00Calibration & c, Rs00Config & cfg)
{
  if (!c.calibrated()) {return;}
  cfg.angle_window_center = 0.5 * (c.open_angle + c.closed_angle);
}

void apply_calibration(const Rs00Calibration & c, CutParams & p)
{
  if (!c.calibrated()) {return;}
  p.open_angle = c.open_angle;
  p.closed_angle = c.closed_angle;
  p.range_margin = c.safety_margin;
}

}  // namespace rs00_motor_control
