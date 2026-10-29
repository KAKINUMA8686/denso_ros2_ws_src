#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <thread>
#include <std_msgs/msg/int32.hpp>

class MoveItWithSubscriber
{
public:
  MoveItWithSubscriber(rclcpp::Node::SharedPtr node)
  : node_(node)
  {
    target_x_ = target_y_ = target_z_ = 0.0;
    pose_received_ = false;

    subscription_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/target_pose_base", 10,
      std::bind(&MoveItWithSubscriber::pointCallback, this, std::placeholders::_1));

    publisher_ = node_->create_publisher<std_msgs::msg::Int32>(
      "/dynamixel/goal_position", 10);

    RCLCPP_INFO(node_->get_logger(), "MoveIt logic object created.");
  }

  void initMoveGroup()
  {
    move_group_ =
      std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, "arm");
  }

  void publishAngle(double deg)
  {
    std_msgs::msg::Int32 msg;
    msg.data = (deg / 360.0) * 4095;
    publisher_->publish(msg);
    rclcpp::sleep_for(std::chrono::milliseconds(500));
  }

  void pointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (!pose_received_)
    {
      target_x_ = msg->pose.position.x;
      target_y_ = msg->pose.position.y;
      target_z_ = msg->pose.position.z;

      pose_received_ = true;

      RCLCPP_INFO(node_->get_logger(),
        "Pose received: %.3f %.3f %.3f",
        target_x_, target_y_, target_z_);

      subscription_.reset();
    }
  }

  void runOnceIfPoseReceived()
  {
    if (!pose_received_) return;
    pose_received_ = false;

    planAndExecute();
  }

  void planAndExecute()
  {
    // 最初のDynamixel角度
    publishAngle(55);

    // ===== 1. アプローチ（捻る前の位置へ）=====
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = target_x_;
    target_pose.position.y = target_y_;
    target_pose.position.z = target_z_ - 0.15;

    tf2::Quaternion q;
    q.setRPY(0, M_PI / 2, 0);
    target_pose.orientation = tf2::toMsg(q);

    move_group_->setPoseTarget(target_pose);
    moveit::planning_interface::MoveGroupInterface::Plan plan;

    if (move_group_->plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
    {
      RCLCPP_ERROR(node_->get_logger(), "Planning failed.");
      return;
    }
    move_group_->execute(plan);

    
    // ===== 2. 持ち上げ =====
    geometry_msgs::msg::Pose lift_pose = target_pose;
    lift_pose.position.z += 0.21;

    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(lift_pose);

    moveit_msgs::msg::RobotTrajectory traj;
    move_group_->computeCartesianPath(waypoints, 0.01, 0.0, traj);

    robot_trajectory::RobotTrajectory rt(
      move_group_->getCurrentState()->getRobotModel(), "arm");

    rt.setRobotTrajectoryMsg(*move_group_->getCurrentState(), traj);

    trajectory_processing::IterativeParabolicTimeParameterization iptp;
    iptp.computeTimeStamps(rt, 0.1, 0.1);

    moveit_msgs::msg::RobotTrajectory timed;
    rt.getRobotTrajectoryMsg(timed);

    moveit::planning_interface::MoveGroupInterface::Plan p2;
    p2.trajectory_ = timed;
    move_group_->execute(p2);

    // 最後のDynamixel角度
    publishAngle(120);

    // ===== 3. ひねり動作（追加部分）=====
    {
      std::vector<geometry_msgs::msg::Pose> twist_waypoints;
      geometry_msgs::msg::Pose twist_pose = lift_pose;

      tf2::Quaternion q_target;
      q_target.setRPY(0, M_PI / 4, 0);  // ←45度ひねる
      twist_pose.orientation = tf2::toMsg(q_target);

      twist_waypoints.push_back(twist_pose);

      moveit_msgs::msg::RobotTrajectory twist_traj;
      const double twist_fraction = move_group_->computeCartesianPath(
        twist_waypoints, 0.01, 0.0, twist_traj);
      RCLCPP_INFO(
        node_->get_logger(),
        "Twist Cartesian path computed: %.2f%%",
        twist_fraction * 100.0);

      if (twist_fraction < 0.85) {
        RCLCPP_WARN(
          node_->get_logger(),
          "Twist Cartesian path was only computed to %.2f%%. Aborting twist.",
          twist_fraction * 100.0);
        return;
      }

      robot_trajectory::RobotTrajectory rt_twist(
        move_group_->getCurrentState()->getRobotModel(), "arm");

      rt_twist.setRobotTrajectoryMsg(*move_group_->getCurrentState(), twist_traj);

      trajectory_processing::IterativeParabolicTimeParameterization iptp_twist;
      iptp_twist.computeTimeStamps(rt_twist, 0.10, 0.10);

      moveit_msgs::msg::RobotTrajectory timed_twist_traj;
      rt_twist.getRobotTrajectoryMsg(timed_twist_traj);

      moveit::planning_interface::MoveGroupInterface::Plan twist_plan;
      twist_plan.trajectory_ = timed_twist_traj;

      move_group_->execute(twist_plan);
    }

  }

private:
  rclcpp::Node::SharedPtr node_;

  double target_x_, target_y_, target_z_;
  bool pose_received_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr publisher_;

  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
};


// =============================================================

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("higher_node");
  MoveItWithSubscriber controller(node);

  controller.initMoveGroup();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);

  std::thread spinner([&executor]() { executor.spin(); });

  while (rclcpp::ok())
  {
    controller.runOnceIfPoseReceived();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  spinner.join();
  rclcpp::shutdown();
  return 0;
}
