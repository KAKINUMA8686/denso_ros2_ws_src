import launch
import launch_ros.actions

def generate_launch_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='denso_arm_position_control',
            executable='arm_position_control_node',
            name='arm_position_control_node',
            output='screen',
        ),
    ])