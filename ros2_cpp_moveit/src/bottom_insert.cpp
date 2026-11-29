#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "dynamixel_cpp_control/gripper.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>


// /fruit_center（果実中心）と /fruit_direction（+Z軸 = 中心→花落ち部）を受け取り、
// 花落ち部側から果実中心に向かって（ベクトルの逆方向に）差し込む。
// ツールは +Z 軸の向きを合わせ、ツール軸まわりの回転（≒ j6）は、
// ハンドの2枚の板が差し込み時に通る空間に入る枝葉の点が最も少ない角度を選ぶ
class BottomInsert : public rclcpp::Node
{
public:
  BottomInsert()
  : Node("bottom_insert")
  {
    center_topic_ = this->declare_parameter<std::string>("center_topic", "/fruit_center");
    direction_topic_ = this->declare_parameter<std::string>("direction_topic", "/fruit_direction");
    target_frame_ = this->declare_parameter<std::string>("target_frame", "base_link");
    insert_distance_ = this->declare_parameter<double>("insert_distance", 0.15);
    eef_step_ = this->declare_parameter<double>("eef_step", 0.01);
    // ツール軸まわりの回転の候補刻み。板は 180° 対称なので [0°, 180°) を評価する
    roll_step_deg_ = this->declare_parameter<double>("roll_step_deg", 5.0);
    ik_timeout_ = this->declare_parameter<double>("ik_timeout", 0.05);
    // 直線経路の1ステップで許す関節角変化の最大値 [rad]。
    // これを超えても、その間の手先のずれが下の許容値以内なら許す
    max_joint_step_ = this->declare_parameter<double>("max_joint_step", 0.5);
    path_position_tolerance_ = this->declare_parameter<double>("path_position_tolerance", 0.005);
    path_angle_tolerance_deg_ = this->declare_parameter<double>("path_angle_tolerance_deg", 5.0);
    // アプローチ点の IK を現在姿勢以外からも解くためのランダムな初期値の数
    approach_random_seeds_ = this->declare_parameter<int>("approach_random_seeds", 5);
    planning_time_ = this->declare_parameter<double>("planning_time", 10.0);
    planning_attempts_ = this->declare_parameter<int>("planning_attempts", 10);
    velocity_scaling_ = this->declare_parameter<double>("velocity_scaling", 0.1);
    acceleration_scaling_ = this->declare_parameter<double>("acceleration_scaling", 0.1);

    // ---- 枝葉との接触回避 ----
    env_points_topic_ = this->declare_parameter<std::string>("env_points_topic", "/env_points");
    use_contact_avoidance_ = this->declare_parameter<bool>("use_contact_avoidance", true);
    // ハンドの板（IK 先端リンク J7 の座標系）。2枚とも xy 平面に平行な薄い板で、
    // |x| ≤ plate_half_width、plate_y_inner ≤ |y| ≤ plate_y_outer に並ぶ。
    // z 方向の厚みは考えず、前面 (J6 から plate_z_from_j6) だけを見る
    plate_half_width_ = this->declare_parameter<double>("plate_half_width", 0.061);
    plate_y_inner_ = this->declare_parameter<double>("plate_y_inner", 0.0576);
    plate_y_outer_ = this->declare_parameter<double>("plate_y_outer", 0.07787);
    plate_z_from_j6_ = this->declare_parameter<double>("plate_z_from_j6", 0.255);
    contact_margin_ = this->declare_parameter<double>("contact_margin", 0.01);
    // 果実中心からこの距離以内の点は把持対象の果実とみなし、障害物に数えない
    fruit_exclude_radius_ = this->declare_parameter<double>("fruit_exclude_radius", 0.05);
    // 他の果実の点（点群の other_fruit フィールドが 1）は、枝葉の点の何点分として数えるか。
    // 付近に他の果実があればそれを優先して避ける。なければ枝葉の点だけで今まで通り選ぶ
    other_fruit_weight_ = this->declare_parameter<double>("other_fruit_weight", 10.0);
    // 点群のノイズ対策として、この幅で隣り合う角度のコストを平均する
    cost_smoothing_deg_ = this->declare_parameter<double>("cost_smoothing_deg", 15.0);
    // 最小コストでもこの点数を超えるなら実行しない。負なら無効
    max_contact_points_ = this->declare_parameter<int>("max_contact_points", -1);
    // true なら角度の選択と経路の確認だけ行い、アームは動かさない
    dry_run_ = this->declare_parameter<bool>("dry_run", false);
    // 板の位置 (plate_z_from_j6) の基準にするフランジのリンク。
    // 手先 (IK 先端) までの距離 hand_length はロボットモデル (xacro の joint_7) から読む
    flange_link_ = this->declare_parameter<std::string>("flange_link", "J6");
    marker_topic_ = this->declare_parameter<std::string>(
      "marker_topic", "/bottom_insert/contact_markers");

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 動作処理はこのグループで実行し、joint_states など MoveIt 側の受信を止めないようにする
    target_callback_group_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = target_callback_group_;

    // 動作中に溜まった古い目標を順に実行しないよう、キュー深さは 1
    center_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      center_topic_, 1,
      std::bind(&BottomInsert::centerCallback, this, std::placeholders::_1),
      sub_options);
    direction_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      direction_topic_, 1,
      std::bind(&BottomInsert::directionCallback, this, std::placeholders::_1),
      sub_options);
    env_points_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      env_points_topic_, 5,
      std::bind(&BottomInsert::envPointsCallback, this, std::placeholders::_1),
      sub_options);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic_, 1);

    // シミュレーションでは false にして、実機のグリッパーに触らないようにする
    use_dynamixel_ = this->declare_parameter<bool>("use_dynamixel", true);
    // グリッパのキャリブレーション (dynamixel_angle_cli の co / cc / cal で作る)。空なら ~/.ros/gripper_calibration.yaml
    gripper_calibration_file_ = this->declare_parameter<std::string>("gripper_calibration_file", "");
    // 把持できなかったとき、ハンドを開いてアプローチ位置まで戻るか (false ならその場で止まる)
    retract_on_grasp_fail_ = this->declare_parameter<bool>("retract_on_grasp_fail", true);
    if (use_dynamixel_) {
      initGripper();
    }

    RCLCPP_INFO(this->get_logger(), "bottom_insert node created.");
  }

  ~BottomInsert() = default;  // gripper_ の破棄でポートを閉じる (トルクはONのまま)

  void initMoveGroup()
  {
    // ノード側で IK を解くため、MoveGroupInterface 生成前に kinematics.yaml の設定を読み込む
    loadKinematicsFromMoveGroup();
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), "arm");
    move_group_->startStateMonitor();
    tip_frame_ = move_group_->getRobotModel()->getJointModelGroup("arm")
      ->getSolverInstance()->getTipFrame();
    RCLCPP_INFO(this->get_logger(), "Plate geometry is defined in the IK tip frame: %s",
                tip_frame_.c_str());
    loadHandLength();

    // ハンドの板を手先に追従するマーカーとして常に出す
    hand_marker_timer_ = this->create_wall_timer(
      std::chrono::seconds(1), [this]() {marker_pub_->publish(handPlateMarkers());});
  }

  // move_group ノードが持つ robot_description_kinematics.* をこのノードにコピーする
  void loadKinematicsFromMoveGroup()
  {
    auto client = std::make_shared<rclcpp::SyncParametersClient>(shared_from_this(), "move_group");
    if (!client->wait_for_service(std::chrono::seconds(10))) {
      RCLCPP_ERROR(this->get_logger(), "move_group parameter service not available.");
      return;
    }

    const auto names = client->list_parameters({"robot_description_kinematics"}, 10).names;
    for (const auto & param : client->get_parameters(names)) {
      // 未設定の項目（kinematics_solver_ik_links など）は宣言できないので飛ばす
      if (param.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
        continue;
      }
      if (!this->has_parameter(param.get_name())) {
        this->declare_parameter(param.get_name(), param.get_parameter_value());
      }
    }
    RCLCPP_INFO(this->get_logger(), "Loaded %zu kinematics parameters from move_group.", names.size());
  }

  const std::string & centerTopic() const {return center_topic_;}
  const std::string & directionTopic() const {return direction_topic_;}
  double insertDistance() const {return insert_distance_;}

  void centerCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    latest_center_ = msg;
    tryProcess();
  }

  void directionCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    latest_direction_ = msg;
    tryProcess();
  }

  void envPointsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    env_clouds_.push_back(msg);
    while (env_clouds_.size() > 10) {
      env_clouds_.pop_front();
    }
    tryProcess();
  }

  // fruit_depth_direction は同じ header.stamp で center と direction を出すので、
  // stamp が揃った組だけを1回実行する。接触回避が有効なら、同じ stamp の点群も揃うまで待つ
  void tryProcess()
  {
    if (!latest_center_ || !latest_direction_) {
      return;
    }
    const rclcpp::Time stamp(latest_center_->header.stamp);
    if (stamp != rclcpp::Time(latest_direction_->header.stamp)) {
      return;
    }

    sensor_msgs::msg::PointCloud2::SharedPtr cloud_msg;
    if (use_contact_avoidance_) {
      // 同じ stamp で出し直された点群（env_points の publish_on_mask）があれば新しい方を使う
      const auto it = std::find_if(
        env_clouds_.rbegin(), env_clouds_.rend(),
        [&](const auto & c) {return rclcpp::Time(c->header.stamp) == stamp;});
      if (it == env_clouds_.rend()) {
        return;
      }
      cloud_msg = *it;
    }

    const auto center_msg = latest_center_;
    const auto direction_msg = latest_direction_;
    latest_center_.reset();
    latest_direction_.reset();

    geometry_msgs::msg::Point center;
    tf2::Vector3 bottom_dir;
    if (!toTargetFrame(*center_msg, *direction_msg, center, bottom_dir)) {
      return;
    }

    std::vector<tf2::Vector3> obstacles;
    std::vector<tf2::Vector3> fruit_obstacles;
    if (cloud_msg && !cloudToTargetFrame(*cloud_msg, obstacles, fruit_obstacles)) {
      return;
    }

    RCLCPP_INFO(this->get_logger(),
                "受信 (%s) -> center: (%.3f, %.3f, %.3f), bottom dir: (%.3f, %.3f, %.3f)",
                target_frame_.c_str(),
                center.x, center.y, center.z,
                bottom_dir.x(), bottom_dir.y(), bottom_dir.z());

    planAndExecute(center, bottom_dir, obstacles, fruit_obstacles);
  }

  void planAndExecute(
    const geometry_msgs::msg::Point & center, const tf2::Vector3 & bottom_dir,
    const std::vector<tf2::Vector3> & obstacles,
    const std::vector<tf2::Vector3> & fruit_obstacles)
  {
    // 進行方向は花落ち部ベクトルの逆向き。ツール +Z をこの向きに合わせる（ツール軸まわりは自由）
    const tf2::Vector3 insert_dir = -bottom_dir;

    // アプローチ位置 = 果実中心から花落ち部方向に insert_distance 離れた点
    const tf2::Vector3 target(center.x, center.y, center.z);
    const tf2::Vector3 approach = target + bottom_dir * insert_distance_;

    auto current_state = move_group_->getCurrentState(2.0);
    if (!current_state) {
      RCLCPP_WARN(this->get_logger(), "Failed to get current robot state.");
      return;
    }

    // ツール軸まわりの各角度について、板が通る空間に入る枝葉の点を数える
    const auto roll_costs = evaluateRollCosts(target, insert_dir, obstacles, fruit_obstacles);

    // アプローチ点の IK 解を現在姿勢とランダムな初期値から集める
    std::vector<moveit::core::RobotState> seeds{*current_state};
    const auto * jmg = current_state->getJointModelGroup("arm");
    for (int i = 0; i < approach_random_seeds_; ++i) {
      moveit::core::RobotState seed(*current_state);
      seed.setToRandomPositions(jmg);
      seeds.push_back(seed);
    }

    // コストの小さい角度から順に、差し込み経路が最後まで通るものを探す。
    // コストが同じ角度どうしは、IK 解が現在姿勢に近い順に試す
    std::optional<ToolAxisCandidate> chosen;
    const RollCost * chosen_cost = nullptr;
    robot_trajectory::RobotTrajectory precheck(move_group_->getRobotModel(), "arm");
    for (size_t begin = 0; begin < roll_costs.size() && !chosen; ) {
      size_t end = begin;
      std::vector<double> rolls;
      while (end < roll_costs.size() &&
        std::abs(roll_costs[end].smoothed - roll_costs[begin].smoothed) < 1e-9)
      {
        // 板は 180° 対称なので、roll と roll + π は同じ配置になる
        rolls.push_back(roll_costs[end].roll);
        rolls.push_back(roll_costs[end].roll + M_PI);
        ++end;
      }

      const auto candidates = solveToolAxisIKCandidates(
        approach, insert_dir, rolls, seeds, *current_state);
      RCLCPP_DEBUG(this->get_logger(), "roll %.1f deg (cost %.1f): %zu approach IK candidates",
                   roll_costs[begin].roll * 180.0 / M_PI, roll_costs[begin].smoothed,
                   candidates.size());
      for (const auto & candidate : candidates) {
        if (computeToolAxisPath(*candidate.state, approach, target, insert_dir, candidate.roll,
                                precheck, false))
        {
          chosen = candidate;
          break;
        }
      }
      if (chosen) {
        const double roll_mod = std::fmod(chosen->roll, M_PI);
        chosen_cost = &*std::min_element(
          roll_costs.begin() + begin, roll_costs.begin() + end,
          [&](const RollCost & a, const RollCost & b) {
            return std::abs(a.roll - roll_mod) < std::abs(b.roll - roll_mod);
          });
      }
      begin = end;
    }
    if (!chosen) {
      RCLCPP_WARN(this->get_logger(), "Insert path is not feasible for any roll. Abort.");
      return;
    }
    const auto approach_state = chosen->state;
    const double roll = chosen->roll;

    RCLCPP_INFO(this->get_logger(),
                "Selected roll %.1f deg: contact points %d (other fruit %d, weighted smoothed %.1f), "
                "j6 = %.1f deg",
                roll * 180.0 / M_PI, chosen_cost->raw, chosen_cost->fruit, chosen_cost->smoothed,
                approach_state->getVariablePosition(jmg->getVariableNames().back()) * 180.0 / M_PI);
    publishContactMarkers(target, insert_dir, roll, *chosen_cost, obstacles, fruit_obstacles);

    if (max_contact_points_ >= 0 && chosen_cost->raw > max_contact_points_) {
      RCLCPP_WARN(this->get_logger(),
                  "Contact points %d exceed max_contact_points %d. Abort.",
                  chosen_cost->raw, max_contact_points_);
      return;
    }
    if (dry_run_) {
      RCLCPP_INFO(this->get_logger(), "dry_run: skip execution.");
      return;
    }

    // 差し込む前にハンドを全開にする。グリッパがつながっていなければ警告だけ出して、
    // 開閉と把持判定をとばしてアームだけ動かす
    if (use_dynamixel_ && !gripper_) {
      initGripper();  // 起動後につないだ場合のために再接続を試す
    }
    const bool have_gripper = use_dynamixel_ && gripper_;
    if (use_dynamixel_ && !have_gripper) {
      RCLCPP_WARN(this->get_logger(),
        "Gripper is not connected. Move the arm without opening / grasping.");
    }
    if (have_gripper) {
      std::string msg;
      if (!gripper_->open(&msg)) {
        RCLCPP_ERROR(this->get_logger(), "Gripper open failed (%s). Abort.", msg.c_str());
        return;
      }
      RCLCPP_INFO(this->get_logger(), "Gripper opened (%s)", msg.c_str());
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Stage 1: approach to (%.3f, %.3f, %.3f)",
      approach.x(), approach.y(), approach.z());
    if (!moveToState(*approach_state, "approach position")) {
      return;
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Stage 2: insert from (%.3f, %.3f, %.3f) to (%.3f, %.3f, %.3f)",
      approach.x(), approach.y(), approach.z(),
      target.x(), target.y(), target.z());
    if (!executeToolAxisPath(approach, target, insert_dir, roll, "insert to target")) {
      return;
    }

    // 把持して判定する。成功したらその場で止まる (引き抜きはしない)
    if (!have_gripper) {
      RCLCPP_WARN(this->get_logger(), "No gripper: skip grasping. Stay at the target.");
      return;
    }
    if (!graspFruit()) {
      if (!retract_on_grasp_fail_) {
        RCLCPP_WARN(this->get_logger(), "Grasp failed. Stop here (retract_on_grasp_fail = false).");
        return;
      }
      std::string msg;
      if (!gripper_->open(&msg)) {
        // 開けないまま引くと果実や枝を引っ張るので、その場で止まる
        RCLCPP_ERROR(this->get_logger(), "Gripper open failed (%s). Stop here.", msg.c_str());
        return;
      }
      RCLCPP_WARN(this->get_logger(), "Grasp failed. Gripper opened, retracting without the fruit.");
      executeToolAxisPath(target, approach, insert_dir, roll, "retract after grasp failure");
      return;
    }

    // 把持したあとの引き抜き (Stage 3) は行わない。ハンドを閉じた位置で止まる
    RCLCPP_INFO(this->get_logger(), "Grasp done. Stay at the target (no retract).");
  }

  // 把持して判定する。GRASPED なら true
  bool graspFruit()
  {
    const auto r = gripper_->grip();
    const auto & c = gripper_->config();
    const char * outcome = dynamixel_cpp_control::to_string(r.outcome);
    if (r.grasped()) {
      RCLCPP_INFO(this->get_logger(),
        "Grasp: %s (stop %d, %d ticks before closed %d, current %d / goal %d)",
        outcome, r.position, r.to_closed, c.closed_position, r.current, r.goal_current);
      return true;
    }
    const std::string detail = r.message.empty() ? "" : "[" + r.message + "] ";
    const std::string hw = dynamixel_cpp_control::hw_error_string(r.hw_error);
    RCLCPP_WARN(this->get_logger(),
      "Grasp: %s %s(stop %d, %d ticks before closed %d, current %d / goal %d, hw_error %s)",
      outcome, detail.c_str(), r.position, r.to_closed, c.closed_position, r.current,
      r.goal_current, hw.c_str());
    return false;
  }

  bool moveToState(const moveit::core::RobotState & goal_state, const std::string & action)
  {
    move_group_->setStartStateToCurrentState();
    move_group_->clearPoseTargets();
    move_group_->setJointValueTarget(goal_state);
    move_group_->setPlanningTime(planning_time_);
    move_group_->setNumPlanningAttempts(planning_attempts_);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
      if (move_group_->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(this->get_logger(), "%s succeeded.", action.c_str());
        return true;
      }
      RCLCPP_WARN(this->get_logger(), "%s execution failed.", action.c_str());
      return false;
    }
    RCLCPP_WARN(this->get_logger(), "%s planning failed.", action.c_str());
    return false;
  }

  bool executeToolAxisPath(
    const tf2::Vector3 & from, const tf2::Vector3 & to,
    const tf2::Vector3 & tool_axis, const double roll, const std::string & action)
  {
    auto current_state = move_group_->getCurrentState(2.0);
    if (!current_state) {
      RCLCPP_WARN(this->get_logger(), "%s: failed to get current robot state.", action.c_str());
      return false;
    }

    robot_trajectory::RobotTrajectory trajectory(move_group_->getRobotModel(), "arm");
    if (!computeToolAxisPath(*current_state, from, to, tool_axis, roll, trajectory)) {
      RCLCPP_WARN(this->get_logger(), "%s path computation failed.", action.c_str());
      return false;
    }

    moveit_msgs::msg::RobotTrajectory trajectory_msg;
    trajectory.getRobotTrajectoryMsg(trajectory_msg);
    if (move_group_->execute(trajectory_msg) == moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_INFO(this->get_logger(), "%s execution succeeded.", action.c_str());
      return true;
    }
    RCLCPP_WARN(this->get_logger(), "%s execution failed.", action.c_str());
    return false;
  }

private:
  struct RollCost
  {
    double roll;      // [0, π)
    int raw;          // 板が通る空間に入る点の数（枝葉 + 他の果実）
    int fruit;        // そのうち他の果実の点の数
    double smoothed;  // 他の果実の点に other_fruit_weight をかけ、隣り合う角度で平均したもの
  };

  struct ToolAxisCandidate
  {
    double roll;
    moveit::core::RobotStatePtr state;
  };

  // 点群を target_frame_ の点の列に変換する。other_fruit フィールドが 0.5 を超える点は
  // 他の果実として fruit_points_out に分ける（フィールドがなければ全て points_out）
  bool cloudToTargetFrame(
    const sensor_msgs::msg::PointCloud2 & cloud, std::vector<tf2::Vector3> & points_out,
    std::vector<tf2::Vector3> & fruit_points_out)
  {
    tf2::Transform transform;
    try {
      tf2::fromMsg(
        tf_buffer_->lookupTransform(
          target_frame_, cloud.header.frame_id, tf2::TimePointZero).transform,
        transform);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF failed for env points: %s", ex.what());
      return false;
    }

    points_out.clear();
    fruit_points_out.clear();
    points_out.reserve(static_cast<size_t>(cloud.width) * cloud.height);
    const bool has_label = std::any_of(
      cloud.fields.begin(), cloud.fields.end(),
      [](const sensor_msgs::msg::PointField & f) {
        return f.name == "other_fruit" && f.datatype == sensor_msgs::msg::PointField::FLOAT32;
      });
    std::optional<sensor_msgs::PointCloud2ConstIterator<float>> it_label;
    if (has_label) {
      it_label.emplace(cloud, "other_fruit");
    }
    sensor_msgs::PointCloud2ConstIterator<float> it_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(cloud, "z");
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      const bool other_fruit = it_label && **it_label > 0.5f;
      if (it_label) {
        ++*it_label;
      }
      if (std::isfinite(*it_x) && std::isfinite(*it_y) && std::isfinite(*it_z)) {
        (other_fruit ? fruit_points_out : points_out).push_back(
          transform * tf2::Vector3(*it_x, *it_y, *it_z));
      }
    }
    if (!fruit_points_out.empty()) {
      RCLCPP_INFO(this->get_logger(), "Env points: %zu branch/leaf, %zu other fruit",
                  points_out.size(), fruit_points_out.size());
    }
    return true;
  }

  // target に置いたツール座標系での点 local が、approach → target の差し込み中に
  // どちらかの板の前面が通る空間（＋余裕）に入るか。
  // 前面は z = plateZ() の xy 平面上の長方形なので、通る空間は z 方向に insert_distance 伸ばした直方体
  bool inSweptPlates(const tf2::Vector3 & local) const
  {
    const double m = contact_margin_;
    const double ay = std::abs(local.y());
    return local.z() >= plateZ() - insert_distance_ - m &&
           local.z() <= plateZ() + m &&
           std::abs(local.x()) <= plate_half_width_ + m &&
           ay >= plate_y_inner_ - m && ay <= plate_y_outer_ + m;
  }

  // [0, π) の各角度で板が通る空間に入る点を数え、コストの小さい順に返す。
  // コストは 枝葉の点数 + other_fruit_weight × 他の果実の点数。
  // 他の果実の点が板の通る空間に入らなければ、枝葉の点数だけで決まる（今まで通り）
  std::vector<RollCost> evaluateRollCosts(
    const tf2::Vector3 & target, const tf2::Vector3 & insert_dir,
    const std::vector<tf2::Vector3> & obstacles,
    const std::vector<tf2::Vector3> & fruit_obstacles) const
  {
    const auto near_target = [&](const std::vector<tf2::Vector3> & points) {
        std::vector<tf2::Vector3> out;
        for (const auto & p : points) {
          if (p.distance(target) > fruit_exclude_radius_) {
            out.push_back(p - target);
          }
        }
        return out;
      };
    const std::vector<tf2::Vector3> relevant = near_target(obstacles);
    const std::vector<tf2::Vector3> relevant_fruit = near_target(fruit_obstacles);

    const tf2::Quaternion q_axis = toolAxisOrientation(insert_dir);
    const int num_rolls = std::max(1, static_cast<int>(std::round(180.0 / roll_step_deg_)));
    std::vector<RollCost> costs(num_rolls);
    for (int i = 0; i < num_rolls; ++i) {
      tf2::Quaternion q_roll;
      q_roll.setRPY(0, 0, M_PI * i / num_rolls);
      const tf2::Matrix3x3 rot_inv = tf2::Matrix3x3((q_axis * q_roll).normalized()).transpose();
      const auto hits = [&](const std::vector<tf2::Vector3> & points) {
          return static_cast<int>(std::count_if(
            points.begin(), points.end(),
            [&](const tf2::Vector3 & p) {return inSweptPlates(rot_inv * p);}));
        };
      costs[i].roll = M_PI * i / num_rolls;
      costs[i].fruit = hits(relevant_fruit);
      costs[i].raw = hits(relevant) + costs[i].fruit;
    }
    const bool fruit_nearby = std::any_of(
      costs.begin(), costs.end(), [](const RollCost & c) {return c.fruit > 0;});
    const auto weighted = [&](const RollCost & c) {
        return (c.raw - c.fruit) + other_fruit_weight_ * c.fruit;
      };

    // 角度は π 周期なので円環として平均する
    const int half = std::min(
      num_rolls / 2,
      static_cast<int>(std::round(cost_smoothing_deg_ / roll_step_deg_ / 2.0)));
    std::string log;
    for (int i = 0; i < num_rolls; ++i) {
      double sum = 0.0;
      for (int k = -half; k <= half; ++k) {
        sum += weighted(costs[((i + k) % num_rolls + num_rolls) % num_rolls]);
      }
      costs[i].smoothed = sum / (2 * half + 1);
      log += std::to_string(static_cast<int>(std::round(costs[i].roll * 180.0 / M_PI))) + ":" +
        std::to_string(costs[i].raw);
      if (fruit_nearby) {
        log += "/" + std::to_string(costs[i].fruit);
      }
      log += " ";
    }
    if (fruit_nearby) {
      RCLCPP_INFO(this->get_logger(),
                  "Other fruit near the insert path: avoiding it first (weight %.1f). "
                  "Contact points per roll [deg:points/fruit points] "
                  "(%zu obstacle points, %zu fruit points): %s",
                  other_fruit_weight_, relevant.size(), relevant_fruit.size(), log.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(),
                  "Contact points per roll [deg:points] (%zu obstacle points): %s",
                  relevant.size(), log.c_str());
    }

    std::stable_sort(costs.begin(), costs.end(), [](const RollCost & a, const RollCost & b) {
        return a.smoothed != b.smoothed ? a.smoothed < b.smoothed : a.raw < b.raw;
      });
    return costs;
  }

  // 選んだ角度で板が通る空間と、そこに入る点を RViz に出す
  static constexpr double kPlateDisplayThickness = 0.003;  // [m] 表示用の板の厚み

  // 板の前面の z（IK 先端 J7 の座標系）。J7 は J6 から hand_length 先
  double plateZ() const {return plate_z_from_j6_ - hand_length_;}

  // フランジ (J6) から IK 先端 (J7) までの距離をロボットモデルから読む。
  // 板は J6 の z 軸上にある前提なので、J7 の z 軸が J6 と平行でなければ警告する
  void loadHandLength()
  {
    moveit::core::RobotState state(move_group_->getRobotModel());
    state.setToDefaultValues();
    state.update();
    if (!state.getRobotModel()->hasLinkModel(flange_link_)) {
      RCLCPP_ERROR(this->get_logger(), "flange_link %s is not in the robot model. hand_length = %.3f",
                   flange_link_.c_str(), hand_length_);
      return;
    }
    const Eigen::Isometry3d flange_to_tip =
      state.getGlobalLinkTransform(flange_link_).inverse() * state.getGlobalLinkTransform(tip_frame_);
    const Eigen::Vector3d t = flange_to_tip.translation();
    hand_length_ = t.z();
    if (std::hypot(t.x(), t.y()) > 1e-4 ||
      !flange_to_tip.rotation().isApprox(Eigen::Matrix3d::Identity(), 1e-6))
    {
      RCLCPP_WARN(this->get_logger(),
                  "%s -> %s is not a pure z offset (xyz %.4f %.4f %.4f). Only z is used for plates.",
                  flange_link_.c_str(), tip_frame_.c_str(), t.x(), t.y(), t.z());
    }
    RCLCPP_INFO(this->get_logger(),
                "hand_length (%s -> %s) = %.4f m from the robot model. Plate front: %.4f m from %s, "
                "%.4f m in %s",
                flange_link_.c_str(), tip_frame_.c_str(), hand_length_, plate_z_from_j6_,
                flange_link_.c_str(), plateZ(), tip_frame_.c_str());
  }
  double plateYCenter() const {return (plate_y_inner_ + plate_y_outer_) / 2.0;}

  // 手先（IK 先端）座標系に固定したハンドの板
  visualization_msgs::msg::MarkerArray handPlateMarkers() const
  {
    visualization_msgs::msg::MarkerArray markers;
    for (int side = 0; side < 2; ++side) {
      visualization_msgs::msg::Marker plate;
      plate.header.frame_id = tip_frame_;
      plate.ns = "hand_plates";
      plate.id = side;
      plate.type = visualization_msgs::msg::Marker::CUBE;
      plate.action = visualization_msgs::msg::Marker::ADD;
      plate.frame_locked = true;
      // 厚みは判定に使わない。表示だけ前面から kPlateDisplayThickness 奥に描く
      plate.pose.position.y = (side == 0 ? 1.0 : -1.0) * plateYCenter();
      plate.pose.position.z = plateZ() - kPlateDisplayThickness / 2.0;
      plate.pose.orientation.w = 1.0;
      plate.scale.x = 2.0 * plate_half_width_;
      plate.scale.y = plate_y_outer_ - plate_y_inner_;
      plate.scale.z = kPlateDisplayThickness;
      plate.color.r = 0.0f;
      plate.color.g = 0.9f;
      plate.color.b = 0.9f;
      plate.color.a = 1.0f;
      markers.markers.push_back(plate);
    }

    // URDF に無いハンド本体（フランジから板の裏まで。表示のみ）。手先から hand_length 手前がフランジ
    visualization_msgs::msg::Marker body;
    body.header.frame_id = tip_frame_;
    body.ns = "hand_body";
    body.id = 0;
    body.type = visualization_msgs::msg::Marker::CUBE;
    body.action = visualization_msgs::msg::Marker::ADD;
    body.frame_locked = true;
    const double body_end = plateZ() - kPlateDisplayThickness;
    body.pose.position.z = (body_end - hand_length_) / 2.0;
    body.pose.orientation.w = 1.0;
    body.scale.x = 2.0 * plate_half_width_;
    body.scale.y = 2.0 * plate_y_outer_;
    body.scale.z = std::max(0.001, body_end + hand_length_);
    body.color.r = 0.0f;
    body.color.g = 0.6f;
    body.color.b = 0.6f;
    body.color.a = 0.5f;
    markers.markers.push_back(body);
    return markers;
  }

  void publishContactMarkers(
    const tf2::Vector3 & target, const tf2::Vector3 & insert_dir, const double roll,
    const RollCost & cost, const std::vector<tf2::Vector3> & obstacles,
    const std::vector<tf2::Vector3> & fruit_obstacles) const
  {
    tf2::Quaternion q_roll;
    q_roll.setRPY(0, 0, roll);
    const tf2::Quaternion q = (toolAxisOrientation(insert_dir) * q_roll).normalized();
    const tf2::Matrix3x3 rot(q);
    const auto stamp = this->now();

    visualization_msgs::msg::MarkerArray markers;
    const double z_lo = plateZ() - insert_distance_;
    const double z_hi = plateZ();
    for (int side = 0; side < 2; ++side) {
      const double y = (side == 0 ? 1.0 : -1.0) * plateYCenter();
      const tf2::Vector3 c = target + rot * tf2::Vector3(0.0, y, (z_lo + z_hi) / 2.0);

      visualization_msgs::msg::Marker box;
      box.header.frame_id = target_frame_;
      box.header.stamp = stamp;
      box.ns = "swept_plates";
      box.id = side;
      box.type = visualization_msgs::msg::Marker::CUBE;
      box.action = visualization_msgs::msg::Marker::ADD;
      box.pose.position.x = c.x();
      box.pose.position.y = c.y();
      box.pose.position.z = c.z();
      box.pose.orientation = tf2::toMsg(q);
      box.scale.x = 2.0 * plate_half_width_;
      box.scale.y = plate_y_outer_ - plate_y_inner_;
      box.scale.z = z_hi - z_lo;
      box.color.r = 0.2f;
      box.color.g = 0.6f;
      box.color.b = 1.0f;
      box.color.a = 0.4f;
      markers.markers.push_back(box);
    }

    visualization_msgs::msg::Marker hits;
    hits.header.frame_id = target_frame_;
    hits.header.stamp = stamp;
    hits.ns = "contact_points";
    hits.id = 0;
    hits.type = visualization_msgs::msg::Marker::POINTS;
    hits.action = visualization_msgs::msg::Marker::ADD;
    hits.pose.orientation.w = 1.0;
    hits.scale.x = 0.005;
    hits.scale.y = 0.005;
    hits.color.r = 1.0f;
    hits.color.a = 1.0f;
    // 他の果実の点はオレンジで出す
    visualization_msgs::msg::Marker fruit_hits = hits;
    fruit_hits.ns = "fruit_contact_points";
    fruit_hits.color.g = 0.6f;
    const tf2::Matrix3x3 rot_inv = rot.transpose();
    const auto add_hits = [&](const std::vector<tf2::Vector3> & points,
        visualization_msgs::msg::Marker & marker) {
        for (const auto & p : points) {
          if (p.distance(target) > fruit_exclude_radius_ && inSweptPlates(rot_inv * (p - target))) {
            geometry_msgs::msg::Point pt;
            pt.x = p.x();
            pt.y = p.y();
            pt.z = p.z();
            marker.points.push_back(pt);
          }
        }
      };
    add_hits(obstacles, hits);
    add_hits(fruit_obstacles, fruit_hits);
    markers.markers.push_back(hits);
    markers.markers.push_back(fruit_hits);

    visualization_msgs::msg::Marker info;
    info.header.frame_id = target_frame_;
    info.header.stamp = stamp;
    info.ns = "info";
    info.id = 0;
    info.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    info.action = visualization_msgs::msg::Marker::ADD;
    info.pose.position.x = target.x();
    info.pose.position.y = target.y();
    info.pose.position.z = target.z() + 0.25;
    info.pose.orientation.w = 1.0;
    info.scale.z = 0.04;
    info.color.r = 1.0f;
    info.color.g = 1.0f;
    info.color.b = 1.0f;
    info.color.a = 1.0f;
    char text[128];
    std::snprintf(text, sizeof(text), "roll=%.0fdeg\ncontact=%dpts\nfruit=%dpts",
                  roll * 180.0 / M_PI, cost.raw, cost.fruit);
    info.text = text;
    markers.markers.push_back(info);

    marker_pub_->publish(markers);
  }

  // center と「中心→花落ち部」の単位ベクトルを target_frame_ に変換する
  bool toTargetFrame(
    const geometry_msgs::msg::PointStamped & center_msg,
    const geometry_msgs::msg::PoseStamped & direction_msg,
    geometry_msgs::msg::Point & center_out,
    tf2::Vector3 & bottom_dir_out)
  {
    // /fruit_direction の姿勢の +Z 軸が「中心→花落ち部」
    tf2::Quaternion q_dir;
    tf2::fromMsg(direction_msg.pose.orientation, q_dir);
    const tf2::Vector3 dir_src = tf2::Matrix3x3(q_dir).getColumn(2);

    geometry_msgs::msg::Vector3Stamped dir_msg;
    dir_msg.header = direction_msg.header;
    dir_msg.vector.x = dir_src.x();
    dir_msg.vector.y = dir_src.y();
    dir_msg.vector.z = dir_src.z();

    geometry_msgs::msg::PointStamped center_tf;
    geometry_msgs::msg::Vector3Stamped dir_tf;
    try {
      // pose_transform と同様に最新の TF を使う
      const auto transform = tf_buffer_->lookupTransform(
        target_frame_, center_msg.header.frame_id, tf2::TimePointZero);
      tf2::doTransform(center_msg, center_tf, transform);
      const auto dir_transform = tf_buffer_->lookupTransform(
        target_frame_, direction_msg.header.frame_id, tf2::TimePointZero);
      tf2::doTransform(dir_msg, dir_tf, dir_transform);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF failed: %s", ex.what());
      return false;
    }

    tf2::Vector3 dir(dir_tf.vector.x, dir_tf.vector.y, dir_tf.vector.z);
    if (dir.length() < 1e-9) {
      RCLCPP_WARN(this->get_logger(), "Degenerate direction vector");
      return false;
    }

    center_out = center_tf.point;
    bottom_dir_out = dir.normalized();
    return true;
  }

  // sub_and_execute の固定姿勢 RPY(0, π/2, 0) はツール +Z が base の +X を向く。
  // それを +X → tool_axis に最小回転させた姿勢を、ツール軸まわり回転の基準にする
  tf2::Quaternion toolAxisOrientation(const tf2::Vector3 & tool_axis) const
  {
    tf2::Quaternion q_fixed;
    q_fixed.setRPY(0, M_PI / 2, 0);

    tf2::Vector3 from(1.0, 0.0, 0.0);
    tf2::Vector3 to = tool_axis.normalized();
    const tf2::Quaternion q_align = tf2::shortestArcQuatNormalize2(from, to);
    return (q_align * q_fixed).normalized();
  }

  // ツール +Z を tool_axis に向け、ツール軸まわりを rolls の各角度にした姿勢で各 seed から IK を解き、
  // 得られた解を reference に関節空間で近い順に返す（ほぼ同じ解は1つにまとめる）
  std::vector<ToolAxisCandidate> solveToolAxisIKCandidates(
    const tf2::Vector3 & position, const tf2::Vector3 & tool_axis,
    const std::vector<double> & rolls,
    const std::vector<moveit::core::RobotState> & seeds,
    const moveit::core::RobotState & reference) const
  {
    const auto * jmg = reference.getJointModelGroup("arm");
    const tf2::Quaternion q_axis = toolAxisOrientation(tool_axis);

    std::vector<std::pair<double, ToolAxisCandidate>> found;
    for (const auto & seed : seeds) {
      for (const double roll : rolls) {
        tf2::Quaternion q_roll;
        q_roll.setRPY(0, 0, roll);  // ツール自身の Z 軸まわり

        geometry_msgs::msg::Pose pose;
        pose.position.x = position.x();
        pose.position.y = position.y();
        pose.position.z = position.z();
        pose.orientation = tf2::toMsg((q_axis * q_roll).normalized());

        auto candidate = std::make_shared<moveit::core::RobotState>(seed);
        if (!candidate->setFromIK(jmg, pose, ik_timeout_)) {
          continue;
        }
        const bool duplicate = std::any_of(
          found.begin(), found.end(),
          [&](const auto & f) {return f.second.state->distance(*candidate, jmg) < 0.05;});
        if (!duplicate) {
          found.emplace_back(candidate->distance(reference, jmg), ToolAxisCandidate{roll, candidate});
        }
      }
    }

    std::sort(found.begin(), found.end(),
              [](const auto & a, const auto & b) {return a.first < b.first;});
    std::vector<ToolAxisCandidate> result;
    for (const auto & f : found) {
      result.push_back(f.second);
    }
    return result;
  }

  // seed に関節空間で最も近い解を返す。解けなければ nullptr
  moveit::core::RobotStatePtr solveToolAxisIK(
    const tf2::Vector3 & position, const tf2::Vector3 & tool_axis, const double roll,
    const moveit::core::RobotState & seed) const
  {
    const auto candidates = solveToolAxisIKCandidates(position, tool_axis, {roll}, {seed}, seed);
    return candidates.empty() ? nullptr : candidates.front().state;
  }

  // a → b を関節空間で補間したとき、IK 先端が from → to の直線上に留まり、
  // 姿勢も tool_axis と roll から外れないか
  bool toolStaysOnPath(
    const moveit::core::RobotState & a, const moveit::core::RobotState & b,
    const tf2::Vector3 & from, const tf2::Vector3 & to,
    const tf2::Vector3 & tool_axis, const double roll) const
  {
    const auto * jmg = a.getJointModelGroup("arm");
    const std::string & tip = jmg->getSolverInstance()->getTipFrame();
    tf2::Quaternion q_roll;
    q_roll.setRPY(0, 0, roll);
    const tf2::Quaternion q = (toolAxisOrientation(tool_axis) * q_roll).normalized();
    const Eigen::Quaterniond expected(q.w(), q.x(), q.y(), q.z());
    const Eigen::Vector3d p0(from.x(), from.y(), from.z());
    const Eigen::Vector3d dir = Eigen::Vector3d(to.x(), to.y(), to.z()) - p0;

    constexpr int samples = 10;
    moveit::core::RobotState mid(a);
    for (int k = 1; k < samples; ++k) {
      a.interpolate(b, static_cast<double>(k) / samples, mid);
      mid.update();
      const Eigen::Isometry3d & tf = mid.getGlobalLinkTransform(tip);
      const Eigen::Vector3d rel = tf.translation() - p0;
      const double t = std::clamp(rel.dot(dir) / dir.squaredNorm(), 0.0, 1.0);
      if ((rel - t * dir).norm() > path_position_tolerance_ ||
        Eigen::Quaterniond(tf.rotation()).angularDistance(expected) >
        path_angle_tolerance_deg_ * M_PI / 180.0)
      {
        return false;
      }
    }
    return true;
  }

  // from → to の直線を eef_step 刻みで分割し、各点でツール軸とツール軸まわりの回転 roll を
  // 合わせた IK を解いて関節軌道を作る。板の向きが変わらないよう roll は経路上で固定する
  bool computeToolAxisPath(
    const moveit::core::RobotState & start_state,
    const tf2::Vector3 & from, const tf2::Vector3 & to,
    const tf2::Vector3 & tool_axis, const double roll,
    robot_trajectory::RobotTrajectory & trajectory,
    bool log_failure = true) const
  {
    const auto * jmg = start_state.getJointModelGroup("arm");
    trajectory.clear();
    trajectory.addSuffixWayPoint(start_state, 0.0);

    const int steps = std::max(1, static_cast<int>(std::ceil((to - from).length() / eef_step_)));
    moveit::core::RobotState prev = start_state;
    for (int i = 1; i <= steps; ++i) {
      const tf2::Vector3 point = from.lerp(to, static_cast<double>(i) / steps);
      auto state = solveToolAxisIK(point, tool_axis, roll, prev);
      if (!state) {
        if (log_failure) {
          RCLCPP_WARN(this->get_logger(), "No IK solution at path step %d/%d", i, steps);
        }
        return false;
      }

      std::vector<double> prev_values, values;
      prev.copyJointGroupPositions(jmg, prev_values);
      state->copyJointGroupPositions(jmg, values);
      double max_step = 0.0;
      size_t max_joint = 0;
      for (size_t j = 0; j < values.size(); ++j) {
        const double step = std::abs(values[j] - prev_values[j]);
        if (step > max_step) {
          max_step = step;
          max_joint = j;
        }
      }
      // 手首が伸びた特異姿勢（j5 ≈ 0）の近くでは、j4 と j6 が逆向きに大きく回る解が出る。
      // 手先がほとんど動かないならこの跳びは許し、手先が経路から外れる跳びだけを弾く
      if (max_step > max_joint_step_ &&
        !toolStaysOnPath(prev, *state, from, to, tool_axis, roll))
      {
        if (log_failure) {
          RCLCPP_WARN(this->get_logger(), "Joint jump %.3f rad (%s) at path step %d/%d",
                      max_step, jmg->getVariableNames()[max_joint].c_str(), i, steps);
        }
        return false;
      }

      trajectory.addSuffixWayPoint(*state, 0.0);
      prev = *state;
    }

    trajectory_processing::TimeOptimalTrajectoryGeneration totg;
    if (!totg.computeTimeStamps(trajectory, velocity_scaling_, acceleration_scaling_)) {
      RCLCPP_WARN(this->get_logger(), "Time parameterization failed.");
      return false;
    }
    return true;
  }

  void initGripper()
  {
    const std::string path = gripper_calibration_file_.empty() ?
      dynamixel_cpp_control::default_gripper_calibration_path() : gripper_calibration_file_;
    std::string err;
    auto cfg = dynamixel_cpp_control::load_gripper_config(path, &err);
    if (!err.empty() || !cfg.calibrated()) {
      const std::string why = err.empty() ? path + " に全開・全閉がありません" : err;
      RCLCPP_WARN(this->get_logger(), "Gripper calibration is not available: %s", why.c_str());
      return;
    }
    auto gripper = std::make_unique<dynamixel_cpp_control::Gripper>(cfg);
    if (!gripper->connect(&err)) {
      RCLCPP_WARN(this->get_logger(), "Gripper is not connected: %s", err.c_str());
      return;
    }
    RCLCPP_INFO(this->get_logger(),
      "Gripper (ID %d) on %s: open %d, closed %d, grip_current %d (calibrated %s)",
      cfg.id, gripper->port_name().c_str(), cfg.open_position, cfg.closed_position,
      cfg.grip_current, cfg.calibrated_at.c_str());
    gripper_ = std::move(gripper);
  }

  rclcpp::CallbackGroup::SharedPtr target_callback_group_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr center_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr direction_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr env_points_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  std::deque<sensor_msgs::msg::PointCloud2::SharedPtr> env_clouds_;
  rclcpp::TimerBase::SharedPtr hand_marker_timer_;
  std::string tip_frame_;
  geometry_msgs::msg::PointStamped::SharedPtr latest_center_;
  geometry_msgs::msg::PoseStamped::SharedPtr latest_direction_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::unique_ptr<dynamixel_cpp_control::Gripper> gripper_;
  bool use_dynamixel_{true};
  std::string gripper_calibration_file_;
  bool retract_on_grasp_fail_{true};
  std::string center_topic_;
  std::string direction_topic_;
  std::string target_frame_;
  double insert_distance_;
  double eef_step_;
  double roll_step_deg_;
  double ik_timeout_;
  double max_joint_step_;
  double path_position_tolerance_;
  double path_angle_tolerance_deg_;
  int approach_random_seeds_;
  double planning_time_;
  int planning_attempts_;
  double velocity_scaling_;
  double acceleration_scaling_;
  std::string env_points_topic_;
  bool use_contact_avoidance_;
  double plate_half_width_;
  double plate_y_inner_;
  double plate_y_outer_;
  double plate_z_from_j6_;
  double contact_margin_;
  double fruit_exclude_radius_;
  double other_fruit_weight_;
  double cost_smoothing_deg_;
  int max_contact_points_;
  bool dry_run_;
  std::string marker_topic_;
  std::string flange_link_;
  double hand_length_{0.205};  // loadHandLength() でロボットモデルの値に置き換える
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<BottomInsert>();
  node->initMoveGroup();

  RCLCPP_INFO(node->get_logger(), "Insert distance: %.3f m", node->insertDistance());
  RCLCPP_INFO(node->get_logger(), "Waiting for %s and %s ...",
              node->centerTopic().c_str(), node->directionTopic().c_str());

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
