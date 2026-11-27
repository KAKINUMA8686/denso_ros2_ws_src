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
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "ros2_cpp_moveit/harvest_tool.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// 経路生成 (直線差し込み) は bottom_insert と同じ。
// /fruit_center（果実中心）を受け取り、ハンドを真上に向けて果実の真下から鉛直上向きに差し込む
// (/fruit_direction は使わない)。
// ツール +Z を base の +Z に合わせ、ツール軸まわりの回転（≒ j6）は、
// 差し込み経路が通る角度のうち IK 解が現在姿勢に近いものを選ぶ（枝葉との接触回避は未実装）。
// 差し込み → グリッパで把持 → はさみで切断 (rs00_angle_cli の c と同じ)。アームの引き抜きは行わない。
// ハンドの動作は HarvestTool (bottom_insert_harvest と共通)。違いは差し込み方向と角度の選び方だけ
class HarvestNode : public rclcpp::Node
{
public:
  HarvestNode()
  : Node("sub_and_execute_harvest")
  {
    center_topic_ = this->declare_parameter<std::string>("center_topic", "/fruit_center");
    target_frame_ = this->declare_parameter<std::string>("target_frame", "base_link");
    insert_distance_ = this->declare_parameter<double>("insert_distance", 0.10);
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

    // ---- 表示用のハンドの板 ----
    // ハンドの板（IK 先端リンク J7 の座標系）。2枚とも xy 平面に平行な薄い板で、
    // |x| ≤ plate_half_width、plate_y_inner ≤ |y| ≤ plate_y_outer に並ぶ。
    // z 方向の厚みは考えず、前面 (J6 から plate_z_from_j6) だけを見る
    plate_half_width_ = this->declare_parameter<double>("plate_half_width", 0.061);
    plate_y_inner_ = this->declare_parameter<double>("plate_y_inner", 0.0576);
    plate_y_outer_ = this->declare_parameter<double>("plate_y_outer", 0.07787);
    plate_z_from_j6_ = this->declare_parameter<double>("plate_z_from_j6", 0.255);
    // true なら角度の選択と経路の確認だけ行い、アームは動かさない
    dry_run_ = this->declare_parameter<bool>("dry_run", false);
    // 板の位置 (plate_z_from_j6) の基準にするフランジのリンク。
    // 手先 (IK 先端) までの距離 hand_length はロボットモデル (xacro の joint_7) から読む
    flange_link_ = this->declare_parameter<std::string>("flange_link", "J6");
    marker_topic_ = this->declare_parameter<std::string>(
      "marker_topic", "/sub_and_execute_harvest/hand_markers");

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
      std::bind(&HarvestNode::centerCallback, this, std::placeholders::_1),
      sub_options);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic_, 1);

    // グリッパとはさみ (use_dynamixel / use_scissors などのパラメータもここで宣言する)
    tool_ = std::make_unique<ros2_cpp_moveit::HarvestTool>(*this);

    RCLCPP_INFO(this->get_logger(), "sub_and_execute_harvest node created.");
  }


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
  double insertDistance() const {return insert_distance_;}

  void centerCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    geometry_msgs::msg::Point center;
    if (!toTargetFrame(*msg, center)) {
      return;
    }

    RCLCPP_INFO(this->get_logger(),
                "受信 (%s) -> center: (%.3f, %.3f, %.3f)",
                target_frame_.c_str(), center.x, center.y, center.z);

    planAndExecute(center);
  }

  void planAndExecute(
    const geometry_msgs::msg::Point & center)
  {
    // ハンドは真上向き。ツール +Z を base の +Z に合わせ、鉛直上向きに差し込む（ツール軸まわりは自由）
    const tf2::Vector3 insert_dir(0.0, 0.0, 1.0);

    // アプローチ位置 = 果実中心の真下 insert_distance の点
    const tf2::Vector3 target(center.x, center.y, center.z);
    const tf2::Vector3 approach = target - insert_dir * insert_distance_;

    auto current_state = move_group_->getCurrentState(2.0);
    if (!current_state) {
      RCLCPP_WARN(this->get_logger(), "Failed to get current robot state.");
      return;
    }

    // アプローチ点の IK 解を現在姿勢とランダムな初期値から集める
    std::vector<moveit::core::RobotState> seeds{*current_state};
    const auto * jmg = current_state->getJointModelGroup("arm");
    for (int i = 0; i < approach_random_seeds_; ++i) {
      moveit::core::RobotState seed(*current_state);
      seed.setToRandomPositions(jmg);
      seeds.push_back(seed);
    }

    // ツール軸まわりの角度の候補。板は 180° 対称なので、roll と roll + π は同じ配置になる
    std::vector<double> rolls;
    const int num_rolls = std::max(1, static_cast<int>(std::round(180.0 / roll_step_deg_)));
    for (int i = 0; i < num_rolls; ++i) {
      rolls.push_back(M_PI * i / num_rolls);
      rolls.push_back(M_PI * i / num_rolls + M_PI);
    }

    // IK 解が現在姿勢に近い順に、差し込み経路が最後まで通るものを探す
    const auto candidates = solveToolAxisIKCandidates(
      approach, insert_dir, rolls, seeds, *current_state);
    RCLCPP_DEBUG(this->get_logger(), "%zu approach IK candidates", candidates.size());
    std::optional<ToolAxisCandidate> chosen;
    robot_trajectory::RobotTrajectory precheck(move_group_->getRobotModel(), "arm");
    for (const auto & candidate : candidates) {
      if (computeToolAxisPath(*candidate.state, approach, target, insert_dir, candidate.roll,
                              precheck, false))
      {
        chosen = candidate;
        break;
      }
    }
    if (!chosen) {
      RCLCPP_WARN(this->get_logger(), "Insert path is not feasible for any roll. Abort.");
      return;
    }
    const auto approach_state = chosen->state;
    const double roll = chosen->roll;

    RCLCPP_INFO(this->get_logger(),
                "Selected roll %.1f deg, j6 = %.1f deg",
                roll * 180.0 / M_PI,
                approach_state->getVariablePosition(jmg->getVariableNames().back()) * 180.0 / M_PI);

    if (dry_run_) {
      RCLCPP_INFO(this->get_logger(), "dry_run: skip execution.");
      return;
    }

    // 差し込む前にグリッパとはさみを開く。使えなければ動かない
    if (!tool_->prepare()) {
      return;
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

    // 把持 → 切断。引き抜きはしない
    tool_->graspAndCut();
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
  struct ToolAxisCandidate
  {
    double roll;
    moveit::core::RobotStatePtr state;
  };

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

  // center を target_frame_ に変換する
  bool toTargetFrame(
    const geometry_msgs::msg::PointStamped & center_msg, geometry_msgs::msg::Point & center_out)
  {
    geometry_msgs::msg::PointStamped center_tf;
    try {
      // pose_transform と同様に最新の TF を使う
      const auto transform = tf_buffer_->lookupTransform(
        target_frame_, center_msg.header.frame_id, tf2::TimePointZero);
      tf2::doTransform(center_msg, center_tf, transform);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF failed: %s", ex.what());
      return false;
    }
    center_out = center_tf.point;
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

  rclcpp::CallbackGroup::SharedPtr target_callback_group_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr center_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr hand_marker_timer_;
  std::string tip_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::unique_ptr<ros2_cpp_moveit::HarvestTool> tool_;
  std::string center_topic_;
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
  double plate_half_width_;
  double plate_y_inner_;
  double plate_y_outer_;
  double plate_z_from_j6_;
  bool dry_run_;
  std::string marker_topic_;
  std::string flange_link_;
  double hand_length_{0.205};  // loadHandLength() でロボットモデルの値に置き換える
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<HarvestNode>();
  node->initMoveGroup();

  RCLCPP_INFO(node->get_logger(), "Insert distance: %.3f m", node->insertDistance());
  RCLCPP_INFO(node->get_logger(), "Waiting for %s ...", node->centerTopic().c_str());

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
