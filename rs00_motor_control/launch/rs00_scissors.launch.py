import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# 例: ros2 launch rs00_motor_control rs00_scissors.launch.py torque_max:=10.0 tau_cut:=10.0
# torque_max / tau_cut を省略すると params_file (rs00_scissors.yaml) の値を使う
def launch_setup(context):
    parameters = [LaunchConfiguration('params_file').perform(context)]
    overrides = {}
    torque_max = LaunchConfiguration('torque_max').perform(context)
    tau_cut = LaunchConfiguration('tau_cut').perform(context)
    if torque_max:
        overrides['torque_max'] = float(torque_max)
    if tau_cut:
        overrides['scissors.tau_cut'] = float(tau_cut)
    if overrides:
        parameters.append(overrides)
    return [
        Node(
            package='rs00_motor_control',
            executable='rs00_scissors_node',
            name='rs00_scissors_node',
            output='screen',
            parameters=parameters,
        ),
    ]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('rs00_motor_control'), 'config', 'rs00_scissors.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('torque_max', default_value='',
                              description='[Nm] MIT指令の絶対上限 (空なら yaml の値)'),
        DeclareLaunchArgument('tau_cut', default_value='',
                              description='[Nm] 切断時のトルク上限 (空なら yaml の値。torque_max 以下)'),
        OpaqueFunction(function=launch_setup),
    ])
