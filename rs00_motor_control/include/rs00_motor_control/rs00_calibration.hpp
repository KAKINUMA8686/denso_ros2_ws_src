// RS00 はさみのキャリブレーション (全開・全閉角度) の読み書き。
// rs00_angle_cli の co / cc / save で書き、rs00_angle_cli と rs00_scissors_node が起動時に読む。
// 既定の保存先は ~/.ros/rs00_scissors_calibration.yaml (install/ 以下ではないので colcon build で消えない)。
//
// 角度指令の範囲はキャリブレーションに関係なく position_min〜max (rs00_scissors.yaml、既定 -180〜180 deg)。
// 切断 (cut) 中だけは、全開〜全閉 ± safety_margin の外へ出たら中断する。
#pragma once

#include <cmath>
#include <limits>
#include <string>

#include "rs00_motor_control/rs00_controller.hpp"

namespace rs00_motor_control
{

struct Rs00Calibration
{
  double open_angle{std::numeric_limits<double>::quiet_NaN()};    // [rad]
  double closed_angle{std::numeric_limits<double>::quiet_NaN()};  // [rad]
  double safety_margin{20.0 * M_PI / 180.0};                       // [rad]
  std::string calibrated_at;

  bool calibrated() const {return std::isfinite(open_angle) && std::isfinite(closed_angle);}
};

std::string default_rs00_calibration_path();
// ファイルが無い・読めない場合は未キャリブレーションの値を返し、err に理由を入れる
Rs00Calibration load_rs00_calibration(const std::string & path, std::string * err = nullptr);
bool save_rs00_calibration(const Rs00Calibration & c, const std::string & path,
  std::string * err = nullptr);

// キャリブレーション済みなら、角度の基準範囲の中心を全開・全閉の中央にする (電源投入時の 360 deg ずれ対策)
void apply_calibration(const Rs00Calibration & c, Rs00Config & cfg);
// キャリブレーション済みなら、切断パラメータの全開・全閉 (と切断中の範囲の余裕) を上書きする
void apply_calibration(const Rs00Calibration & c, CutParams & p);

}  // namespace rs00_motor_control
