#!/bin/bash
# シミュレーション上で bottom_insert をもう一度動かす。
# 前提: bringup(sim:=true), rviz2(config/bottom_insert_sim.rviz), bottom_insert(use_dynamixel:=false) が起動済み
# 例: ./run_sim_demo.sh -p fruit_x:=0.5 -p fruit_y:=0.1 -p seed:=3
set -e
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)

# 全関節 0（真上を向いた姿勢）に戻す
ros2 topic pub --once /denso_joint_trajectory_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
    points: [{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 5}}]}" > /dev/null
sleep 6

timeout 15 python3 "$SCRIPT_DIR/fake_fruit_scene.py" --ros-args "$@" || true
