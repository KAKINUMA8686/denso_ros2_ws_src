#include "rs00_motor_control/rs00_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;

namespace rs00_motor_control
{

namespace
{
using Clock = std::chrono::steady_clock;
using RS00 = candevice::RS00;

double seconds_since(Clock::time_point t0)
{
  return std::chrono::duration<double>(Clock::now() - t0).count();
}

// busy_ を立てて、スコープを抜けるときに下ろす
class BusyGuard
{
public:
  explicit BusyGuard(std::atomic<bool> & flag)
  : flag_(flag), acquired_(!flag.exchange(true)) {}
  ~BusyGuard()
  {
    if (acquired_) {flag_.store(false);}
  }
  bool acquired() const {return acquired_;}

private:
  std::atomic<bool> & flag_;
  bool acquired_;
};

// UNCALIBRATED は常時立っている個体があるので中断条件にしない
constexpr uint8_t kAbortFaultMask = static_cast<uint8_t>(
  RS00::Fault::UNDER_VOLTAGE | RS00::Fault::OVER_CURRENT | RS00::Fault::OVER_TEMPERATURE |
  RS00::Fault::MAGNETIC_CODING_ERROR | RS00::Fault::GRIDLOCK_OVERLOAD);

constexpr double kLoopDt = 0.01;  // [s] MIT指令周期
}  // namespace

const char * to_string(CutPhase p)
{
  switch (p) {
    case CutPhase::OPEN: return "OPEN";
    case CutPhase::CLOSE_FREE: return "CLOSE_FREE";
    case CutPhase::CUT: return "CUT";
    case CutPhase::FINISH: return "FINISH";
    case CutPhase::RELEASE: return "RELEASE";
    case CutPhase::DONE: return "DONE";
  }
  return "?";
}

const char * to_string(CutOutcome o)
{
  switch (o) {
    case CutOutcome::SUCCESS: return "SUCCESS";
    case CutOutcome::NOT_CUT: return "NOT_CUT";
    case CutOutcome::TIMEOUT: return "TIMEOUT";
    case CutOutcome::OUT_OF_RANGE: return "OUT_OF_RANGE";
    case CutOutcome::FAULT: return "FAULT";
    case CutOutcome::CANCELED: return "CANCELED";
    case CutOutcome::OPEN_FAILED: return "OPEN_FAILED";
    case CutOutcome::BUSY: return "BUSY";
  }
  return "?";
}

std::string Rs00Controller::fault_string(uint8_t bits)
{
  std::string s;
  auto add = [&](uint8_t bit, const char * name) {
      if (bits & bit) {
        if (!s.empty()) {s += ",";}
        s += name;
      }
    };
  add(RS00::Fault::UNDER_VOLTAGE, "UnderVoltage");
  add(RS00::Fault::OVER_CURRENT, "OverCurrent");
  add(RS00::Fault::OVER_TEMPERATURE, "OverTemperature");
  add(RS00::Fault::MAGNETIC_CODING_ERROR, "MagneticCodingError");
  add(RS00::Fault::GRIDLOCK_OVERLOAD, "GridlockOverload");
  add(RS00::Fault::UNCALIBRATED, "Uncalibrated");
  return s.empty() ? "none" : s;
}

Rs00Controller::Rs00Controller(Rs00Config cfg)
: cfg_(std::move(cfg))
{
  motor_ = std::make_unique<RS00>(cfg_.motor_can_id, "RS00");
  can_ = std::make_unique<canstack::CanStack>(cfg_.ifname);
  can_->set_callback([this](const canstack::Frame & frame) {
      motor_->receive_frame(frame);
      // このモータからのフィードバックフレームを数える (起動時に「新しい値」を待つため)
      const auto ret = motor_->parse_frame_id(frame.id);
      if (ret.motor_id == motor_->motor_id && ret.mode == static_cast<uint8_t>(RS00::Mode::FEEDBACK)) {
        feedback_count_.fetch_add(1);
        // 角度の飛び検出: 50 ms 以内に 20 deg 以上 (= 7 rad/s 以上) 変わるのは、この機構ではありえない
        constexpr double kJumpRad = 20.0 * M_PI / 180.0;
        const double a = motor_->get_state().angle;
        const auto now = Clock::now();
        if (jump_armed_ && have_fb_ && !angle_jumped_ && seconds_since(last_fb_time_) < 0.05 &&
          std::abs(a - last_fb_angle_) >= kJumpRad)
        {
          angle_jump_deg_ = (a - last_fb_angle_) * 180.0 / M_PI;
          angle_jumped_ = true;
        }
        have_fb_ = true;
        last_fb_angle_ = a;
        last_fb_time_ = now;
      }
    });
}

Rs00Controller::~Rs00Controller()
{
  if (!initialized_) {return;}
  try {
    std::lock_guard<std::mutex> lk(can_mtx_);
    can_->send_frame(motor_->build_stop_motor_frame());
  } catch (const std::runtime_error &) {
    // 終了処理なので無視
  }
}

void Rs00Controller::initialize()
{
  // udevがインターフェースをupするのに一瞬かかることがあるのでリトライする。
  constexpr int kOpenRetries = 20;
  std::string last_error;
  bool opened = false;
  for (int i = 0; i < kOpenRetries && !opened; i++) {
    try {
      can_->open();
      opened = true;
    } catch (const std::runtime_error & e) {
      last_error = e.what();
      std::this_thread::sleep_for(300ms);
    }
  }
  if (!opened) {
    throw std::runtime_error("CANインターフェース '" + cfg_.ifname + "' を開けませんでした: " +
            last_error);
  }

  // 停止フレームの応答(フィードバック)で現在角度を取得する。
  // RS00 は電源投入直後の最初のフィードバックだけ でたらめな角度を返すことがある
  // (2026-11-22 実測: -36 deg → 0.1 s 後に正しい -0.03 deg)。新しく届いた値が
  // kStableCount 回続けて kStableTolDeg 以内にそろうまで待ち、その値を使う。
  std::lock_guard<std::mutex> lk(can_mtx_);
  constexpr int kStableCount = 5;
  constexpr double kStableTol = 0.5 * M_PI / 180.0;
  int stable = 0;
  int received = 0;
  double prev = 0.0;
  const auto t_start = Clock::now();
  while (stable < kStableCount && seconds_since(t_start) < 3.0) {
    const int before = feedback_count_.load();
    can_->send_frame(motor_->build_stop_motor_frame());
    std::this_thread::sleep_for(50ms);
    if (feedback_count_.load() == before) {continue;}  // 応答なし (新しい値ではない)
    const double a = motor_->get_state().angle;
    stable = (received > 0 && std::abs(a - prev) <= kStableTol) ? stable + 1 : 1;
    prev = a;
    received++;
  }
  if (received == 0) {
    throw std::runtime_error("RS00 (CAN ID " + std::to_string(cfg_.motor_can_id) +
            ") から応答がありません。電源・配線・CAN IDを確認してください");
  }
  if (stable < kStableCount) {
    throw std::runtime_error("RS00 の角度が安定しません (電源投入直後ならもう一度起動してください)");
  }
  // 1回転 (2π) 単位のオフセットを決める: 生の角度 − offset が [center − π, center + π) に入るように
  {
    constexpr double kTwoPi = 2.0 * M_PI;
    const double raw = prev;
    const double lo = cfg_.angle_window_center - M_PI;
    angle_offset_ = std::floor((raw - lo) / kTwoPi) * kTwoPi;
  }
  // 範囲外にあっても端へ動かさず、その場で保持する (勝手に動かない)
  enter_csp_locked(state().angle);
  initialized_ = true;
  jump_armed_ = true;
}

void Rs00Controller::send(const canstack::Frame & f)
{
  try {
    can_->send_frame(f);
  } catch (const std::runtime_error &) {
    // ENOBUFS など。1フレーム落として次周期で再試行する
  }
}

void Rs00Controller::send_with_gap(const canstack::Frame & f)
{
  can_->send_frame(f);
  std::this_thread::sleep_for(10ms);
}

double Rs00Controller::clamp_pos(double rad) const
{
  return std::clamp(rad, cfg_.position_min, cfg_.position_max);
}

void Rs00Controller::enter_csp_locked(double hold_angle)
{
  target_ = hold_angle;
  // run_modeの変更は停止状態で行う必要がある
  send_with_gap(motor_->build_stop_motor_frame());
  send_with_gap(motor_->build_set_run_mode_frame(RS00::RunMode::POSITION_CSP));
  send_with_gap(motor_->build_write_param_frame(RS00::ParamIndex::LIMIT_CUR,
      static_cast<float>(cfg_.limit_current)));
  send_with_gap(motor_->build_write_param_frame(RS00::ParamIndex::LIMIT_SPD,
      static_cast<float>(cfg_.limit_speed)));
  send_with_gap(motor_->build_enable_motor_frame());
  send_with_gap(motor_->build_write_param_frame(RS00::ParamIndex::LOC_REF,
      static_cast<float>(hold_angle + angle_offset_)));  // モータへは生の角度で送る
  mit_mode_ = false;
}

void Rs00Controller::enter_mit()
{
  std::lock_guard<std::mutex> lk(can_mtx_);
  mit_mode_ = true;  // 以降 poll() は LOC_REF を送らない
  send_with_gap(motor_->build_stop_motor_frame());
  send_with_gap(motor_->build_set_run_mode_frame(RS00::RunMode::OPERATION_CONTROL));
  send_with_gap(motor_->build_enable_motor_frame());
}

void Rs00Controller::leave_mit_hold_here()
{
  // 保持角度は新しく届いたフィードバックで決める (古い値だと、そこへCSPで押し戻してしまう)
  const int before = feedback_count_.load();
  send_torque(0.0, 0.5);
  const auto t0 = Clock::now();
  while (feedback_count_.load() == before && seconds_since(t0) < 0.05) {
    std::this_thread::sleep_for(1ms);
  }
  std::lock_guard<std::mutex> lk(can_mtx_);
  if (angle_jumped_) {
    send_with_gap(motor_->build_stop_motor_frame());
    mit_mode_ = false;
    return;
  }
  enter_csp_locked(state().angle);  // その場で保持 (範囲の端へは動かさない)
}

void Rs00Controller::release_torque(double from_tau, double kd, double sec,
  const std::function<void(double)> & on_tick)
{
  kd = std::max(kd, 0.3);
  const int n = std::max(1, static_cast<int>(sec / kLoopDt));
  for (int i = 1; i <= n + 20; i++) {  // 下げ終わってから 0.2 s はダンピングだけで待つ
    const double tau = (i <= n) ? from_tau * (1.0 - static_cast<double>(i) / n) : 0.0;
    send_torque(tau, kd);
    if (on_tick) {on_tick(tau);}
    std::this_thread::sleep_for(std::chrono::duration<double>(kLoopDt));
  }
}

void Rs00Controller::send_torque(double tau, double kd)
{
  tau = std::clamp(tau, -cfg_.torque_max, cfg_.torque_max);
  std::lock_guard<std::mutex> lk(can_mtx_);
  send(motor_->build_operation_control_frame(static_cast<float>(tau), 0.0f, 0.0f, 0.0f,
    static_cast<float>(kd)));
}

RS00::State Rs00Controller::state() const
{
  auto st = motor_->get_state();
  st.angle = static_cast<float>(st.angle - angle_offset_);
  return st;
}

std::string Rs00Controller::check_abort(const RS00::State & st) const
{
  if (angle_jumped_) {
    return "角度の読み取りが " + std::to_string(angle_jump_deg_.load()) +
           " deg 飛びました (エンコーダの読み違い)。電源を入れ直してください";
  }
  if (st.angle < cfg_.position_min || st.angle > cfg_.position_max) {
    return "角度が範囲外 (" + std::to_string(st.angle) + " rad)";
  }
  const uint8_t f = motor_->get_faults() & kAbortFaultMask;
  if (f) {
    return "モータ故障ビット: " + fault_string(f);
  }
  if (st.temperature > cfg_.temperature_max) {
    return "温度超過 (" + std::to_string(st.temperature) + " ℃)";
  }
  return {};
}

void Rs00Controller::poll()
{
  if (!initialized_ || mit_mode_) {return;}
  std::unique_lock<std::mutex> lk(can_mtx_, std::try_to_lock);
  if (!lk.owns_lock() || mit_mode_) {return;}  // モード切替中
  if (angle_jumped_) {
    send(motor_->build_stop_motor_frame());  // 角度が信用できないので脱力したまま (フィードバックは取る)
    return;
  }
  send(motor_->build_write_param_frame(RS00::ParamIndex::LOC_REF,
    static_cast<float>(target_.load() + angle_offset_)));  // モータへは生の角度で送る
}

bool Rs00Controller::out_of_safety_range() const
{
  const double a = state().angle;
  return a < cfg_.position_min || a > cfg_.position_max;
}

bool Rs00Controller::set_target(double rad)
{
  if (angle_jumped_) {return false;}
  if (!std::isfinite(rad) || !in_command_range(rad)) {return false;}
  target_ = rad;
  return true;
}

bool Rs00Controller::move_to(double rad, double extra_timeout_sec, const CancelFn & cancel)
{
  if (mit_mode_) {return false;}
  if (!set_target(rad)) {return false;}  // 許可範囲外は動かさない
  const double goal = rad;
  const double start = state().angle;
  constexpr double kTolRad = 0.01;  // 約0.6deg
  const double expected = std::abs(goal - start) / std::max(cfg_.limit_speed, 1e-3);
  const auto t0 = Clock::now();
  while (seconds_since(t0) < expected + extra_timeout_sec) {
    if (cancel && cancel()) {return false;}
    if (angle_jumped_) {return false;}
    if (std::abs(state().angle - goal) < kTolRad) {return true;}
    std::this_thread::sleep_for(20ms);
  }
  return std::abs(state().angle - goal) < kTolRad;
}

TrackResult Rs00Controller::torque_push(double torque, double sec, double kd,
  const CancelFn & cancel)
{
  TrackResult r;
  BusyGuard guard(busy_);
  if (!guard.acquired()) {
    r.aborted = true;
    r.message = "他の動作中";
    return r;
  }
  const double t = std::clamp(torque, -cfg_.torque_max, cfg_.torque_max);
  sec = std::clamp(sec, 0.1, 5.0);

  enter_mit();
  const auto t0 = Clock::now();
  while (seconds_since(t0) < sec) {
    if (cancel && cancel()) {
      r.aborted = true;
      r.message = "キャンセル";
      break;
    }
    const auto st = state();
    r.peak_effort = std::max(r.peak_effort, std::abs(static_cast<double>(st.actual_torque)));
    if (auto why = check_abort(st); !why.empty()) {
      r.aborted = true;
      r.message = why;
      break;
    }
    send_torque(t, kd);
    std::this_thread::sleep_for(std::chrono::duration<double>(kLoopDt));
  }
  if (!angle_jumped_) {release_torque(t, kd, std::abs(t) / 10.0);}
  leave_mit_hold_here();
  const auto st = state();
  r.final_angle = st.angle;
  r.temperature = st.temperature;
  return r;
}

TrackResult Rs00Controller::track_push(double target, double tau_max, double speed, double kp,
  double kd, double hold_sec, const CancelFn & cancel)
{
  TrackResult r;
  BusyGuard guard(busy_);
  if (!guard.acquired()) {
    r.aborted = true;
    r.message = "他の動作中";
    return r;
  }
  if (!std::isfinite(target) || !in_command_range(target)) {
    r.aborted = true;
    r.message = "目標が許可範囲の外なので動かしません";
    r.final_angle = state().angle;
    return r;
  }
  tau_max = std::clamp(std::abs(tau_max), 0.0, cfg_.torque_max);
  speed = std::max(std::abs(speed), 0.01);
  kp = std::max(kp, 0.1);
  const double max_lead = tau_max / kp;  // p_ref が実角度より先行できる最大量 [rad]

  enter_mit();
  const double start = state().angle;
  const double dir = (target >= start) ? 1.0 : -1.0;
  constexpr double kTolRad = 0.01;
  double p_ref = start;
  const double expected = std::abs(target - start) / speed;
  const double timeout = std::min(expected * 3.0 + hold_sec, 30.0);
  const auto t0 = Clock::now();
  auto last = t0;
  bool ref_done = false;
  Clock::time_point ref_done_time;
  double last_tau = 0.0;

  while (seconds_since(t0) < timeout) {
    if (cancel && cancel()) {
      r.aborted = true;
      r.message = "キャンセル";
      break;
    }
    const auto now = Clock::now();
    const double dt = std::clamp(std::chrono::duration<double>(now - last).count(), 0.0, 0.05);
    last = now;

    const auto st = state();
    const double p = st.angle;
    r.peak_effort = std::max(r.peak_effort, std::abs(static_cast<double>(st.actual_torque)));
    if (auto why = check_abort(st); !why.empty()) {
      r.aborted = true;
      r.message = why;
      break;
    }
    if (std::abs(target - p) < kTolRad) {
      r.reached = true;
      break;
    }

    // p_ref を目標へ進める。ただし実角度から max_lead より先には行かせない
    double v_ref = 0.0;
    if (dir * (target - p_ref) > 0.0) {
      p_ref += dir * speed * dt;
      if (dir * (p_ref - target) > 0.0) {p_ref = target;}
      v_ref = dir * speed;
    }
    if (dir * (p_ref - p) > max_lead) {p_ref = p + dir * max_lead;}
    if (p_ref == target && !ref_done) {
      ref_done = true;
      ref_done_time = now;
    }
    // 目標位置まで指令し終えてから hold_sec 押しても届かなければ終了
    if (ref_done && seconds_since(ref_done_time) > hold_sec) {break;}

    const double tau = std::clamp(kp * (p_ref - p) + kd * (v_ref - st.omega), -tau_max, tau_max);
    send_torque(tau);
    last_tau = tau;
    std::this_thread::sleep_for(std::chrono::duration<double>(kLoopDt));
  }
  if (!angle_jumped_) {release_torque(last_tau, kd, std::abs(last_tau) / 10.0);}
  leave_mit_hold_here();
  const auto st = state();
  r.final_angle = st.angle;
  r.temperature = st.temperature;
  return r;
}

CutResult Rs00Controller::cut(const CutParams & prm, const FeedbackFn & feedback,
  const CancelFn & cancel)
{
  CutResult r;
  r.contact_angle = std::numeric_limits<double>::quiet_NaN();
  BusyGuard guard(busy_);
  if (!guard.acquired()) {
    r.outcome = CutOutcome::BUSY;
    r.message = "他の動作中";
    return r;
  }

  const double open_angle = clamp_pos(prm.open_angle);
  const double closed_angle = clamp_pos(prm.closed_angle);
  const double dir = (closed_angle >= open_angle) ? 1.0 : -1.0;
  const double kp = std::max(prm.kp, 0.1);
  const double speed = std::max(std::abs(prm.close_speed), 0.01);
  const double tau_free = std::clamp(std::abs(prm.tau_free), 0.0, cfg_.torque_max);
  const double tau_cut = std::clamp(std::abs(prm.tau_cut), tau_free, cfg_.torque_max);

  auto report = [&](CutPhase ph, double tau_cap) {
      if (!feedback) {return;}
      const auto st = state();
      feedback(CutFeedback{ph, st.angle, st.actual_torque, tau_cap});
    };

  // ---- OPEN: CSPで全開へ ----
  report(CutPhase::OPEN, 0.0);
  if (!move_to(open_angle, 3.0, cancel)) {
    const bool canceled = cancel && cancel();
    r.outcome = canceled ? CutOutcome::CANCELED : CutOutcome::OPEN_FAILED;
    r.message = canceled ? "開動作中にキャンセル" : "open_angle に到達できませんでした";
    const auto st = state();
    r.final_angle = st.angle;
    r.temperature = st.temperature;
    r.faults = motor_->get_faults();
    target_ = st.angle;  // その場で保持
    return r;
  }

  // ---- CLOSE_FREE: 軽いトルク (tau_free) で p_ref に追従して閉じる ----
  // ---- CUT: 機構が止まったら (= 当たった)、上限を tau_cut まで上げて押す ----
  //   tau = clamp(cut_kp * (p_ref - p) + kd*(v_ref - omega), ±tau_cap)、p_ref は p より最大 tau_cap/cut_kp 先行
  //   切れている途中は止められて tau ≒ tau_cap。切れた瞬間に刃が p_ref に追いつき tau が急に下がる。
  //   「直近 cut_window 秒の最大から cut_drop_torque 以上下がり、そこから cut_jump 以上進んだ」= 切れた。
  //   機構のたわみで全閉より奥に入れても、トルクが下がらなければ切れたとはみなさない。
  //   p_ref は全閉 + overdrive (壁) より先へ進めない。
  // ---- FINISH: 切れたら tau_free で finish_sec 押して閉じきってから成功 ----
  enter_mit();
  CutPhase phase = CutPhase::CLOSE_FREE;
  double tau_cap = tau_free;
  double p_ref = state().angle;
  double stall_sec = 0.0;         // CLOSE_FREE で止まっている時間
  // 進んでいない判定は角速度ではなく「一定時間での前進量」で見る (高ゲインの細かい振動で途切れないように)
  bool stuck_armed = false;
  double stuck_anchor = 0.0;
  Clock::time_point stuck_since;
  double tau_f = 0.0;             // 指令トルクのローパス (閉方向を正)
  double tau_peak = 0.0;          // CUT 中の指令トルクの最大 (結果表示用)
  struct WinSample {Clock::time_point t; double tau; double p;};
  std::deque<WinSample> window;   // 直近 cut_window 秒の (時刻, 指令トルク, 角度)
  double cut_from = 0.0, cut_to = 0.0, cut_adv = 0.0;  // 切れた瞬間の記録
  std::string cut_by;
  double prev_tau_c = 0.0;        // 1周期前の指令トルク (跳ねる直前の押す力)
  Clock::time_point finish_start;
  bool contacted = false;
  const double wall = closed_angle + dir * std::abs(prm.overdrive);
  const double cut_kp = std::max(prm.cut_kp, kp);
  const double cut_speed = std::max(std::abs(prm.cut_speed), 0.002);
  const double deg = 180.0 / M_PI;
  // タイムアウトは「全開〜全閉を close_speed で閉じる時間 + timeout」(遅い速度でも途中で切れないように)
  const double timeout = std::abs(closed_angle - open_angle) / speed + std::abs(prm.timeout);
  const auto t0 = Clock::now();
  auto last = t0;
  int tick = 0;
  double last_tau = 0.0;

  while (true) {
    if (cancel && cancel()) {
      r.outcome = CutOutcome::CANCELED;
      r.message = "キャンセル";
      break;
    }
    const double elapsed = seconds_since(t0);
    if (elapsed > timeout) {
      r.outcome = CutOutcome::TIMEOUT;
      r.message = "タイムアウト (" + std::to_string(timeout) + " s)";
      break;
    }
    const auto now = Clock::now();
    const double dt = std::clamp(std::chrono::duration<double>(now - last).count(), 0.0, 0.05);
    last = now;

    const auto st = state();
    const double p = st.angle;
    r.peak_effort = std::max(r.peak_effort, std::abs(static_cast<double>(st.actual_torque)));
    if (auto why = check_abort(st); !why.empty()) {
      r.outcome = (st.angle < cfg_.position_min || st.angle > cfg_.position_max) ?
        CutOutcome::OUT_OF_RANGE : CutOutcome::FAULT;
      r.message = why;
      break;
    }
    // 切断中は全開〜全閉 ± range_margin の外へ出たら中断 (想定外の位置までトルクで押さない)
    if (std::min(open_angle, closed_angle) - std::abs(prm.range_margin) > p ||
      std::max(open_angle, closed_angle) + std::abs(prm.range_margin) < p)
    {
      r.outcome = CutOutcome::OUT_OF_RANGE;
      r.message = "全開〜全閉の範囲を外れました (" + std::to_string(p * deg) + " deg)";
      break;
    }

    if (phase == CutPhase::FINISH && seconds_since(finish_start) >= prm.finish_sec) {
      r.outcome = CutOutcome::SUCCESS;
      r.message = "切断完了 (" + cut_by + "で判定。" + std::to_string(r.contact_angle * deg) +
        " deg で接触、" + std::to_string(cut_from) + " → " + std::to_string(cut_to) + " Nm、" +
        std::to_string(cut_adv * deg) + " deg 前進)";
      break;
    }

    if (phase == CutPhase::CUT) {
      tau_cap = tau_cut;
    } else if (phase == CutPhase::FINISH) {
      tau_cap = tau_free;  // 切れた後は軽く閉じきるだけ
    }
    const double gain = (phase == CutPhase::CLOSE_FREE) ? kp : cut_kp;
    const double max_lead = tau_cap / gain;
    // CUT では p_ref を cut_speed でゆっくり進め、トルクは cut_kp*(p_ref - p) で決まる。
    // p_ref は p に引きずられないので、切れて刃が急に進むと p_ref との差が縮みトルクが下がる。
    // (p_ref を p + 上限 に張り付かせると指令トルクが常に上限になり、切れても下がらない)
    const double ref_speed = (phase == CutPhase::CUT) ? cut_speed : speed;
    double v_ref = 0.0;
    if (dir * (wall - p_ref) > 0.0) {
      p_ref += dir * ref_speed * dt;
      if (dir * (p_ref - wall) > 0.0) {p_ref = wall;}
      if (phase != CutPhase::CUT) {v_ref = dir * ref_speed;}
    }
    if (dir * (p_ref - p) > max_lead) {p_ref = p + dir * max_lead;}

    const double tau = std::clamp(gain * (p_ref - p) + prm.kd * (v_ref - st.omega),
        -tau_cap, tau_cap);
    const double a = std::clamp(dt / std::max(prm.cut_filter_sec, 1e-3), 0.0, 1.0);
    tau_f += a * (dir * tau - tau_f);

    if (phase == CutPhase::CLOSE_FREE) {
      // 停止判定: 閉方向にほぼ動かず、p_ref が上限近くまで先行している (押し負けている)
      const bool stalled = dir * st.omega < prm.stall_speed &&
        dir * (p_ref - p) >= prm.stall_lead_ratio * max_lead;
      stall_sec = stalled ? stall_sec + dt : 0.0;
      if (elapsed > prm.start_grace && stall_sec >= prm.contact_time) {
        phase = CutPhase::CUT;
        contacted = true;
        r.contact_angle = p;
        p_ref = p + dir * tau_free / cut_kp;  // 今のトルクから連続に始める
      } else if (dir * (p - closed_angle) >= 0.0) {
        // 軽いトルクのまま止まらずに全閉へ届いた = 何にも当たっていない
        r.outcome = prm.require_contact ? CutOutcome::NOT_CUT : CutOutcome::SUCCESS;
        r.message = "接触を検出しないまま全閉に届きました (空振り / 茎が刃から逃げた可能性)";
        break;
      }
    } else if (phase == CutPhase::CUT) {
      // 切れた: 直近 cut_window 秒の最大トルクから cut_drop_torque 以上急に下がり、
      // そのときから刃が cut_jump 以上進んだ。
      // 茎がつぶれる・滑る・機構の引っかかりでも小さな「止まる→進む」は起きるので、
      // 割合ではなく下がった量と進んだ量で見る (2026-11-23 実測: 切断 1.65 Nm/1.54 deg、
      // 切れない茎・空振りの最大 1.07 Nm/0.95 deg)
      const double tau_c = dir * tau;
      window.push_back({now, tau_c, p});
      while (!window.empty() && std::chrono::duration<double>(now - window.front().t).count() >
        prm.cut_window)
      {
        window.pop_front();
      }
      const auto pk = std::max_element(window.begin(), window.end(),
          [](const WinSample & a, const WinSample & b) {return a.tau < b.tau;});
      tau_peak = std::max(tau_peak, tau_c);
      // もう一つの条件: 刃が一瞬で跳ねた (閉方向の速度が cut_spike_speed 以上)。
      // 7 Nm で押し切ったときは進む量が小さくトルクもあまり下がらないが、速度は鋭く跳ねる
      // 押す力が大きいほど「止まる→進む」の速度は小さいので、しきい値を力で分ける
      // (2026-11-23 実測 12本: 5 Nm 未満 切断 62〜119 / 切れない 最大 32 deg/s、
      //                        5 Nm 以上 切断 36〜52 / 切れない 最大 21 deg/s)
      const bool dropped = pk->tau - tau_c >= prm.cut_drop_torque &&
        dir * (p - pk->p) >= std::abs(prm.cut_jump);
      const double spike_thr = (prev_tau_c >= prm.cut_spike_high_torque) ?
        std::abs(prm.cut_spike_speed_high) : std::abs(prm.cut_spike_speed);
      const bool spiked = dir * st.omega >= spike_thr;
      prev_tau_c = tau_c;
      if (dropped || spiked) {
        cut_from = pk->tau;
        cut_to = tau_c;
        cut_adv = dir * (p - pk->p);
        cut_by = dropped ? "トルク急低下" : "速度 " + std::to_string(dir * st.omega * deg) + " deg/s";
        phase = CutPhase::FINISH;
        finish_start = now;
      }
      // tau_cut まで上げてから cut_hold_sec の間 cut_jump/2 も進まず、トルクも下がらない → 切れない
      // (空振りなら機構のたわみで止まっている)
      // 上限トルクに達した (または p_ref が壁に着いた) ら、進んでいるかの監視を始める
      if (tau_f >= 0.95 * tau_cut || std::abs(p_ref - wall) < 1e-6) {
        if (!stuck_armed || dir * (p - stuck_anchor) > 0.5 * std::abs(prm.cut_jump)) {
          stuck_armed = true;
          stuck_anchor = p;
          stuck_since = now;
        }
      }
      if (phase == CutPhase::CUT && stuck_armed && seconds_since(stuck_since) >= prm.cut_hold_sec) {
        const double depth = dir * (p - closed_angle);
        r.outcome = CutOutcome::NOT_CUT;
        r.message = "最大トルク " + std::to_string(tau_cut) + " Nm で押してもトルクが下がりませんでした (" +
          (depth < 0.0 ? "全閉の手前 " + std::to_string(-depth * deg) :
                         "全閉の奥 " + std::to_string(depth * deg)) +
          " deg で停止)。切れない / 何も挟んでいない可能性";
        break;
      }
    }

    send_torque(tau);
    last_tau = tau;
    if (r.trace.size() < 20000) {
      r.trace.push_back(CutSample{elapsed, static_cast<uint8_t>(phase), p, st.omega, tau,
          static_cast<double>(st.actual_torque), tau_f, tau_cap, p_ref});
    }
    if (++tick % 5 == 0) {report(phase, tau_cap);}
    std::this_thread::sleep_for(std::chrono::duration<double>(kLoopDt));
  }

  // ---- トルクをゆっくり抜いてから CSP に戻り、その場で保持 ----
  // 機構のたわみに溜まった力を一気に放すと (停止フレームで脱力すると) 刃が跳ね返るので、
  // MIT のまま |tau|/10 秒 (7 Nm なら 0.7 s) かけて 0 にしてからモードを切り替える
  auto record = [&](CutPhase ph, double tau_cmd) {
      if (r.trace.size() >= 20000) {return;}
      const auto st = state();
      r.trace.push_back(CutSample{seconds_since(t0), static_cast<uint8_t>(ph), st.angle, st.omega,
          tau_cmd, static_cast<double>(st.actual_torque), 0.0, 0.0, std::nan("")});
    };
  if (!angle_jumped_) {
    release_torque(last_tau, prm.kd, std::abs(last_tau) / 10.0,
      [&](double tau) {record(CutPhase::RELEASE, tau);});
  }
  leave_mit_hold_here();
  if (angle_jumped_ && r.outcome != CutOutcome::FAULT) {
    r.outcome = CutOutcome::FAULT;
    r.message = check_abort(state());
  }
  {
    const auto st = state();
    r.final_angle = st.angle;
    r.temperature = st.temperature;
    r.faults = motor_->get_faults();
  }

  // ---- RELEASE: 失敗時は必ず開く (キャンセル・故障時はその場保持) ----
  const bool hold_here = r.outcome == CutOutcome::CANCELED || r.outcome == CutOutcome::FAULT;
  const bool do_open = !hold_here && (r.outcome != CutOutcome::SUCCESS || prm.open_after_cut);
  if (do_open) {
    report(CutPhase::RELEASE, 0.0);
    if (!move_to(open_angle, 3.0, [&] {record(CutPhase::RELEASE, std::nan("")); return false;})) {
      r.message += " / 開動作が時間内に完了しませんでした";
    }
  }
  report(CutPhase::DONE, 0.0);
  return r;
}

}  // namespace rs00_motor_control
