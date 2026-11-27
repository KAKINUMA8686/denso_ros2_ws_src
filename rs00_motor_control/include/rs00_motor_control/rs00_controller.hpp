// RS00 1台分の制御をまとめたクラス (ROS非依存)。
//
// - CSP位置モード (run_mode=5): 何も触れない区間の移動・保持用
// - 運動制御(MIT)モード (run_mode=0, Kp=Kd=0): このクラスがPDを計算してトルクだけ指令する
//
// rs00_angle_cli と rs00_scissors_node の両方から使う。
//
// スレッド:
//   poll() は周期タイマーから、move_to()/track_push()/torque_push()/cut() は
//   別スレッドから呼んでよい。CAN送信は内部mutexで排他する。
//   ブロッキング動作 (move_to 以外) は同時に1つだけ (busy() で確認できる)。
#pragma once

#include "candevice/RS00.hpp"
#include "canstack/canstack.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace rs00_motor_control
{

struct Rs00Config
{
  std::string ifname{"canrs00"};
  int motor_can_id{10};
  double limit_speed{1.0};      // [rad/s] CSP速度上限
  double limit_current{3.0};    // [A]     CSP電流上限
  // 角度の範囲 [rad]。外への指令は打ち間違いとみなして拒否する (切り詰めて動かすこともしない)。
  // 実角度がこの外に出たらトルク動作も中断する
  double position_min{-M_PI};
  double position_max{M_PI};
  // RS00 は電源投入時に「何回転目か」を忘れ、角度が 360 deg ずれて読めることがある。
  // initialize() で 2π の倍数のオフセットを決め、このクラスの角度は常に
  // [angle_window_center - π, angle_window_center + π) の範囲で扱う。
  // キャリブレーション済みなら全開・全閉の中央、未設定なら 0 (= -180〜180 deg)。
  double angle_window_center{0.0};
  double torque_max{7.0};       // [Nm] MIT指令の絶対上限 (どのコマンドもこれを超えない)
  double temperature_max{70.0}; // [℃] これを超えたらトルク動作を中断
};

// 切断シーケンスのパラメータ (rs00_scissors.yaml の scissors.* に対応)
struct CutParams
{
  double open_angle{0.0};       // [rad] 全開角度
  double closed_angle{0.0};     // [rad] 全閉角度 (ここに届けば切断成功)
  double close_speed{0.5};      // [rad/s] 閉じる速度 (p_ref の進む速さ)
  double kp{20.0};              // [Nm/rad]
  double kd{0.5};               // [Nm/(rad/s)]
  double tau_free{0.8};         // [Nm] 接触前のトルク上限
  double tau_cut{7.0};          // [Nm] 切断時のトルク上限
  double cut_speed{8.0 * M_PI / 180.0};  // [rad/s] CUT 中に目標を進める速さ (トルクの上がる速さを決める)
  double stall_speed{0.05};     // [rad/s] これ未満の閉方向速度を「止まっている」とみなす
  double stall_lead_ratio{0.8}; // p_refの先行量が上限のこの割合以上なら「押し負けている」
  double contact_time{0.1};     // [s] 停止がこの時間続いたら接触と判定
  double start_grace{0.2};      // [s] 動き出し直後は接触判定しない
  double cut_hold_sec{1.0};     // [s] tau_cut で押しても進まないままこの時間経ったら失敗
  // [rad] 目標 p_ref は全閉のこれだけ奥 (壁) より先へ進めない。機構のたわみで tau_cut 時に
  // モータは全閉の奥まで行く (5 Nm で約 10 deg、7 Nm で約 14 deg)。それより大きくしないと壁でトルクが削られる
  double overdrive{17.0 * M_PI / 180.0};
  double cut_kp{100.0};         // [Nm/rad] CUT 中の位置ゲイン (大きいほど切れた瞬間にトルクが鋭く落ちる)
  double cut_drop_torque{1.35}; // [Nm] 直近 cut_window の最大からこれ以上下がったら「切れた」
  double cut_jump{1.25 * M_PI / 180.0};  // [rad] かつ最大トルク時からこれ以上進んだら「切れた」
  double cut_window{0.08};      // [s] 急低下を見る時間幅
  double cut_spike_speed{38.0 * M_PI / 180.0};  // [rad/s] CUT 中に閉方向速度がこれ以上跳ねたら「切れた」
  double cut_spike_speed_high{28.0 * M_PI / 180.0};  // [rad/s] 押す力が cut_spike_high_torque 以上のときのしきい値
  double cut_spike_high_torque{5.0};  // [Nm]
  double cut_filter_sec{0.02};  // [s] 上限到達判定用トルクのローパス時定数
  double finish_sec{0.3};       // [s] 切れた後 tau_free で閉じきる時間
  bool require_contact{true};   // 接触 (刃が止められる) を検出しないまま全閉に届いたら失敗にする
  double range_margin{20.0 * M_PI / 180.0};  // [rad] 切断中に全開〜全閉 ± これの外へ出たら中断
  double timeout{8.0};          // [s] 閉じる区間のタイムアウト = 全開〜全閉の移動時間 + これ
  bool open_after_cut{true};    // 成功後に open_angle へ戻すか (失敗時は必ず開く)
};

enum class CutPhase : uint8_t { OPEN, CLOSE_FREE, CUT, FINISH, RELEASE, DONE };
enum class CutOutcome : uint8_t {
  SUCCESS,       // closed_angle に到達
  NOT_CUT,       // tau_cut で押し続けても止まったまま
  TIMEOUT,
  OUT_OF_RANGE,
  FAULT,         // モータの故障ビット / 温度超過
  CANCELED,
  OPEN_FAILED,   // 最初の開動作がタイムアウト
  BUSY,          // 他の動作中
};
const char * to_string(CutPhase p);
const char * to_string(CutOutcome o);

struct CutFeedback
{
  CutPhase phase{CutPhase::OPEN};
  double angle{0.0};
  double effort{0.0};
  double tau_cap{0.0};
};

// 切断中の1周期分の記録 (判定の調整用。CLI が CSV に書き出す)
struct CutSample
{
  double t;          // [s] 閉じ始めからの時間
  uint8_t phase;     // CutPhase
  double angle;      // [rad]
  double omega;      // [rad/s]
  double tau_cmd;    // [Nm] 指令トルク
  double tau_meas;   // [Nm] モータが返すトルク
  double tau_f;      // [Nm] 判定用ローパス (閉方向を正)
  double tau_cap;    // [Nm]
  double p_ref;      // [rad]
};

struct CutResult
{
  std::vector<CutSample> trace;
  CutOutcome outcome{CutOutcome::TIMEOUT};
  double peak_effort{0.0};   // [Nm]
  double contact_angle{0.0}; // [rad] 接触を検出した角度 (未接触なら NaN)
  double final_angle{0.0};   // [rad] MIT区間終了時の角度
  double temperature{0.0};   // [℃]
  uint8_t faults{0};
  std::string message;
};

// 汎用のトルク上限付き追従 (CLIの p コマンド)
struct TrackResult
{
  bool reached{false};
  bool aborted{false};
  double peak_effort{0.0};
  double final_angle{0.0};
  double temperature{0.0};
  std::string message;
};

class Rs00Controller
{
public:
  using CancelFn = std::function<bool()>;
  using FeedbackFn = std::function<void(const CutFeedback &)>;

  explicit Rs00Controller(Rs00Config cfg);
  ~Rs00Controller();  // stop を送る

  // CANを開き、応答確認後 CSP で現在角度保持にする。失敗時は std::runtime_error。
  void initialize();

  // 周期的に呼ぶ。CSP中は LOC_REF を書き込む (フィードバック取得のポーリングも兼ねる)。
  void poll();

  // 角度はオフセット補正済み (このクラスの座標)
  candevice::RS00::State state() const;
  // モータの生の角度 − このクラスの角度 (2π の倍数)
  double angle_offset() const {return angle_offset_;}
  uint8_t faults() const {return motor_->get_faults();}
  static std::string fault_string(uint8_t bits);
  bool busy() const {return busy_.load();}
  bool in_mit() const {return mit_mode_.load();}
  // 連続するフィードバックで角度が物理的にありえない量だけ飛んだ (エンコーダの読み違い)。
  // 一度立つと再起動まで消えず、モータは脱力したまま指令を受け付けない。
  bool angle_jumped() const {return angle_jumped_.load();}
  double angle_jump_deg() const {return angle_jump_deg_.load();}
  const Rs00Config & config() const {return cfg_;}

  // 角度指令の許可範囲 (= position_min〜max)
  double command_lo() const {return cfg_.position_min;}
  double command_hi() const {return cfg_.position_max;}
  // 端ちょうどの指令が丸め誤差で拒否されないよう、0.05 deg だけ許容する
  bool in_command_range(double rad) const
  {
    constexpr double kEps = 0.05 * M_PI / 180.0;
    return rad >= command_lo() - kEps && rad <= command_hi() + kEps;
  }
  // 実角度が安全停止の範囲の外にあるか (起動時の確認用)
  bool out_of_safety_range() const;

  // CSPの目標角度を設定する。許可範囲の外なら何もせず false。
  bool set_target(double rad);
  double target() const {return target_.load();}

  // CSPで移動して到達を待つ。到達で true。許可範囲の外なら動かさず false。
  bool move_to(double rad, double extra_timeout_sec = 3.0, const CancelFn & cancel = nullptr);

  // MITで一定トルクを sec 秒指令 (CLIの t コマンド)。終了後はその場でCSP保持。
  TrackResult torque_push(double torque, double sec, double kd, const CancelFn & cancel = nullptr);

  // MITで目標角度へ speed で進みつつ tau_max 以下で押す (CLIの p コマンド)。終了後はCSP保持。
  // target が許可範囲の外なら動かさず aborted。
  TrackResult track_push(double target, double tau_max, double speed, double kp, double kd,
    double hold_sec, const CancelFn & cancel = nullptr);

  // 開く→閉じる→接触検出→トルクを上げて切断→開く の一連のシーケンス
  CutResult cut(const CutParams & p, const FeedbackFn & feedback = nullptr,
    const CancelFn & cancel = nullptr);

private:
  void send(const canstack::Frame & f);           // can_mtx_ 保持で呼ぶ
  void send_with_gap(const canstack::Frame & f);  // can_mtx_ 保持で呼ぶ
  void enter_csp_locked(double hold_angle);
  void enter_mit();
  void leave_mit_hold_here();
  // MIT中に呼ぶ。トルクを from_tau から 0 へ sec かけて下げ、ダンピングをかけたまま少し待つ
  // (たわみに溜まった力を一気に放さない)。on_tick は記録用 (指令トルクを渡す)
  void release_torque(double from_tau, double kd, double sec,
    const std::function<void(double)> & on_tick = nullptr);
  void send_torque(double tau, double kd = 0.0);
  double clamp_pos(double rad) const;
  // トルク動作を中断すべき状態なら理由を返す (空文字なら継続)
  std::string check_abort(const candevice::RS00::State & st) const;

  Rs00Config cfg_;
  std::unique_ptr<candevice::RS00> motor_;
  std::unique_ptr<canstack::CanStack> can_;
  std::mutex can_mtx_;  // motor_->build_*() は内部状態を書き換えるので送信ごと排他する
  std::atomic<bool> mit_mode_{false};
  std::atomic<bool> busy_{false};
  std::atomic<double> target_{0.0};
  bool initialized_{false};
  double angle_offset_{0.0};
  std::atomic<int> feedback_count_{0};  // 受信したフィードバックフレームの数
  // 角度の飛び検出 (CAN受信スレッドで更新)
  std::atomic<bool> jump_armed_{false};
  std::atomic<bool> angle_jumped_{false};
  std::atomic<double> angle_jump_deg_{0.0};
  bool have_fb_{false};
  double last_fb_angle_{0.0};
  std::chrono::steady_clock::time_point last_fb_time_;
};

}  // namespace rs00_motor_control
