// Rs00Config / CutParams を ROS パラメータから読む (rs00_scissors_node と rs00_angle_cli で共用)
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <string>

#include "rs00_motor_control/rs00_controller.hpp"

namespace rs00_motor_control
{

inline Rs00Config declare_config(rclcpp::Node & n)
{
  Rs00Config c;
  c.ifname = n.declare_parameter<std::string>("ifname", c.ifname);
  c.motor_can_id = n.declare_parameter<int>("motor_can_id", c.motor_can_id);
  c.limit_speed = n.declare_parameter<double>("limit_speed", c.limit_speed);
  c.limit_current = n.declare_parameter<double>("limit_current", c.limit_current);
  c.position_min = n.declare_parameter<double>("position_min", c.position_min);
  c.position_max = n.declare_parameter<double>("position_max", c.position_max);
  c.torque_max = n.declare_parameter<double>("torque_max", c.torque_max);
  c.temperature_max = n.declare_parameter<double>("temperature_max", c.temperature_max);
  return c;
}

// "scissors.*" を宣言する。値はノード起動後も ros2 param set で変えられるので、
// 使う直前に get_cut_params() で読み直すこと。
inline void declare_cut_params(rclcpp::Node & n)
{
  const CutParams d;
  n.declare_parameter<double>("scissors.open_angle", d.open_angle);
  n.declare_parameter<double>("scissors.closed_angle", d.closed_angle);
  n.declare_parameter<double>("scissors.close_speed", d.close_speed);
  n.declare_parameter<double>("scissors.kp", d.kp);
  n.declare_parameter<double>("scissors.kd", d.kd);
  n.declare_parameter<double>("scissors.tau_free", d.tau_free);
  n.declare_parameter<double>("scissors.tau_cut", d.tau_cut);
  n.declare_parameter<double>("scissors.cut_speed", d.cut_speed);
  n.declare_parameter<double>("scissors.stall_speed", d.stall_speed);
  n.declare_parameter<double>("scissors.stall_lead_ratio", d.stall_lead_ratio);
  n.declare_parameter<double>("scissors.contact_time", d.contact_time);
  n.declare_parameter<double>("scissors.start_grace", d.start_grace);
  n.declare_parameter<double>("scissors.cut_hold_sec", d.cut_hold_sec);
  n.declare_parameter<double>("scissors.range_margin", d.range_margin);
  n.declare_parameter<double>("scissors.overdrive", d.overdrive);
  n.declare_parameter<double>("scissors.cut_kp", d.cut_kp);
  n.declare_parameter<double>("scissors.cut_drop_torque", d.cut_drop_torque);
  n.declare_parameter<double>("scissors.cut_jump", d.cut_jump);
  n.declare_parameter<double>("scissors.cut_window", d.cut_window);
  n.declare_parameter<double>("scissors.cut_spike_speed", d.cut_spike_speed);
  n.declare_parameter<double>("scissors.cut_spike_speed_high", d.cut_spike_speed_high);
  n.declare_parameter<double>("scissors.cut_spike_high_torque", d.cut_spike_high_torque);
  n.declare_parameter<double>("scissors.cut_filter_sec", d.cut_filter_sec);
  n.declare_parameter<double>("scissors.finish_sec", d.finish_sec);
  n.declare_parameter<bool>("scissors.require_contact", d.require_contact);
  n.declare_parameter<double>("scissors.timeout", d.timeout);
  n.declare_parameter<bool>("scissors.open_after_cut", d.open_after_cut);
}

inline CutParams get_cut_params(rclcpp::Node & n)
{
  CutParams p;
  auto g = [&](const char * name) {return n.get_parameter(std::string("scissors.") + name);};
  p.open_angle = g("open_angle").as_double();
  p.closed_angle = g("closed_angle").as_double();
  p.close_speed = g("close_speed").as_double();
  p.kp = g("kp").as_double();
  p.kd = g("kd").as_double();
  p.tau_free = g("tau_free").as_double();
  p.tau_cut = g("tau_cut").as_double();
  p.cut_speed = g("cut_speed").as_double();
  p.stall_speed = g("stall_speed").as_double();
  p.stall_lead_ratio = g("stall_lead_ratio").as_double();
  p.contact_time = g("contact_time").as_double();
  p.start_grace = g("start_grace").as_double();
  p.cut_hold_sec = g("cut_hold_sec").as_double();
  p.range_margin = g("range_margin").as_double();
  p.overdrive = g("overdrive").as_double();
  p.cut_kp = g("cut_kp").as_double();
  p.cut_drop_torque = g("cut_drop_torque").as_double();
  p.cut_jump = g("cut_jump").as_double();
  p.cut_window = g("cut_window").as_double();
  p.cut_spike_speed = g("cut_spike_speed").as_double();
  p.cut_spike_speed_high = g("cut_spike_speed_high").as_double();
  p.cut_spike_high_torque = g("cut_spike_high_torque").as_double();
  p.cut_filter_sec = g("cut_filter_sec").as_double();
  p.finish_sec = g("finish_sec").as_double();
  p.require_contact = g("require_contact").as_bool();
  p.timeout = g("timeout").as_double();
  p.open_after_cut = g("open_after_cut").as_bool();
  return p;
}

// 設定ミスを検出する。問題なければ空文字。
inline std::string validate_cut_params(const CutParams & p, const Rs00Config & c)
{
  if (std::abs(p.closed_angle - p.open_angle) < 5.0 * M_PI / 180.0) {
    return "scissors.open_angle と scissors.closed_angle が近すぎます (未キャリブレーション?)";
  }
  for (double a : {p.open_angle, p.closed_angle}) {
    if (!std::isfinite(a) || a < c.position_min || a > c.position_max) {
      return "open_angle / closed_angle が position_min〜position_max の外です";
    }
  }
  if (std::abs(p.overdrive) >= std::abs(p.range_margin)) {
    return "scissors.overdrive は scissors.range_margin より小さくしてください";
  }
  if (p.cut_drop_torque <= 0.0 || p.cut_drop_torque >= p.tau_cut) {
    return "scissors.cut_drop_torque は 0 より大きく tau_cut より小さくしてください";
  }
  if (p.cut_window < 0.02) {
    return "scissors.cut_window は 0.02 s 以上にしてください";
  }
  if (p.tau_free > p.tau_cut) {
    return "scissors.tau_free が scissors.tau_cut より大きいです";
  }
  return {};
}

}  // namespace rs00_motor_control
